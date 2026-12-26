// ============================================================================
// link_shift.sv -- shift one finished transfer out to the ESP.
// ----------------------------------------------------------------------------
// The bus protocol is exactly that of fpga/rtl/rx/qspi_master.sv, which runs
// against the ESP's SPI slave in half-duplex segment mode:
//
//   WRDMA    cs_n low -> CMD 0x23 on dq[0] -> ADDR 0x00 on dq[0] -> 8 dummy
//            SCLKs -> data on dq[3:0] -> cs_n high
//   WR_DONE  cs_n low -> CMD 0x27 -> ADDR 0x00 -> 8 dummy SCLKs -> cs_n high
//
// then cs_n stays high for SEG_GAP clocks while the slave re-arms. SPI mode 0:
// dq changes only when sclk falls, or while it is low before the first rising
// edge. High nibble first, dq[3] carrying the top bit. What differs from
// qspi_master: the data length is the transfer's own (or MAX_XFER, padded with
// zeros, with xfer_fixed), and the clock divider is a setting, sampled when a
// transfer starts so that a write to it can never disturb one.
//
// DRIVING THE DATA LINES. dq[1] reaches a boot-strap pin of the module, and a
// low ready line is how a module in reset looks, so the lines are released
// while ready is low and nothing is going out. A transfer raises dq_oe first,
// holds the lines low for one full bus-clock period, and only then lowers chip
// select. It keeps driving until the second chip-select pulse has ended,
// through the gap between the two. A transfer that has begun is always
// completed: ready, link_en and enable are looked at only before it starts.
//
// THE t_tx PATCH. Bytes 12-15 of EVERY record are replaced by the tick. The
// first byte of each record carries a mark, so the shifter just counts from it.
// The full tick is latched at byte 12 and bytes 13-15 come from that copy.
//
// Each byte lasts at least 8 clocks (DIV_MIN 2), so the next one is read from
// the slot memory and patched into `nxt` well ahead: RAM output, one 2:1 mux,
// flop; then `nxt` to the nibble register.
// ============================================================================

`default_nettype none

module link_shift #(
    parameter int MAX_XFER  = 1420,
    parameter int SW        = 2,
    parameter int XW        = $clog2(MAX_XFER),
    parameter int CS_GAP    = 8,
    parameter int SEG_GAP   = 960,
    parameter int DUMMY_CYC = 8,
    parameter int DIV_MIN   = 2,
    parameter logic [7:0] CMD_BYTE  = 8'h23,
    parameter logic [7:0] DONE_BYTE = 8'h27,
    parameter logic [7:0] ADDR_BYTE = 8'h00
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [31:0]      tick,

    input  wire             esp_ready,      // asynchronous, from the ESP
    input  wire             link_en,
    input  wire             enable,
    input  wire [7:0]       qspi_div,
    input  wire             xfer_fixed,

    input  wire             sh_avail,
    input  wire [SW-1:0]    sh_slot,
    input  wire [10:0]      sh_len,
    output reg              sh_release,
    output wire [SW+XW-1:0] sh_addr,
    input  wire [8:0]       sh_q,

    output reg              qspi_sclk,
    output reg              qspi_cs_n,
    output reg  [3:0]       qspi_dq_out,
    output reg              qspi_dq_oe,

    output reg              active          // a transfer is on the bus
);

    localparam [7:0] DMIN = 8'(DIV_MIN);
    localparam int   GMAX = (SEG_GAP > 512) ? SEG_GAP : 512;
    localparam int   GW   = $clog2(GMAX + 1);
    localparam [4:0] PRE_LAST = 5'd15;
    localparam [4:0] DUM_LAST = 5'(DUMMY_CYC - 1);
    localparam [GW-1:0] CS_GAP_LAST  = GW'(CS_GAP - 1);
    localparam [GW-1:0] SEG_GAP_LAST = GW'(SEG_GAP - 1);

    localparam [2:0] S_IDLE  = 3'd0,
                     S_LEAD  = 3'd1,        // lines driven low, chip select high
                     S_PRE   = 3'd2,        // command + address, one line
                     S_DUMMY = 3'd3,
                     S_DATA  = 3'd4,
                     S_TAIL  = 3'd5,        // cs hold after the last falling edge
                     S_GAP   = 3'd6,        // cs high between WRDMA and WR_DONE
                     S_SEG   = 3'd7;        // cs high after WR_DONE

    (* ASYNC_REG = "TRUE" *) reg esp_ready_meta;
    (* ASYNC_REG = "TRUE" *) reg esp_ready_sync;

    reg [2:0]    state;
    reg          done_txn;                  // 0: WRDMA, 1: WR_DONE
    reg [7:0]    div_set;                   // the setting, clamped
    reg [7:0]    dlast;                     // this transfer's divider, less one
    reg [8:0]    lead_last;                 // one bus-clock period, less one
    reg [7:0]    dcnt;
    reg [4:0]    bcnt;
    reg [15:0]   pre;
    reg [GW-1:0] gcnt;

    reg [XW-1:0] fidx;                      // byte the read port is presenting
    reg [1:0]    req;                       // stage it two clocks after fidx moves
    reg [10:0]   dleft;                     // record bytes still to stage
    reg [10:0]   tleft;                     // bytes still to put on the wire
    reg [7:0]    nxt, cur;
    reg          low_next;                  // the low nibble of cur is due
    reg [4:0]    pos;                       // position in the record, stops at 16
    reg [3:0]    pat;                       // the next byte is byte 12+i
    reg [23:0]   t_hi;                      // tick[31:8] as of byte 12

    wire tock = (dcnt == dlast);
    wire fall = tock && qspi_sclk;
    wire mark = sh_q[8];

    wire go = sh_avail && !sh_release && esp_ready_sync && link_en && enable;

    // the first byte loads when the dummy cycles end, later ones every 2 nibbles
    wire first_load = (state == S_DUMMY) && fall && (bcnt == DUM_LAST) && !done_txn;
    wire next_load  = (state == S_DATA) && fall && !low_next && (tleft != 11'd0);
    wire load       = first_load || next_load;

    assign sh_addr = {sh_slot, fidx};

    always @(posedge clk) begin
        if (!rst_n) begin
            esp_ready_meta <= 1'b0;
            esp_ready_sync <= 1'b0;
        end else begin
            esp_ready_meta <= esp_ready;
            esp_ready_sync <= esp_ready_meta;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            done_txn    <= 1'b0;
            div_set     <= DMIN;
            dlast       <= DMIN - 8'd1;
            lead_last   <= 9'd0;
            dcnt        <= 8'd0;
            bcnt        <= 5'd0;
            pre         <= 16'd0;
            gcnt        <= '0;
            fidx        <= '0;
            req         <= 2'b00;
            dleft       <= 11'd0;
            tleft       <= 11'd0;
            nxt         <= 8'h00;
            cur         <= 8'h00;
            low_next    <= 1'b0;
            pos         <= 5'd16;
            pat         <= 4'b0000;
            t_hi        <= 24'd0;
            sh_release  <= 1'b0;
            qspi_sclk   <= 1'b0;
            qspi_cs_n   <= 1'b1;
            qspi_dq_out <= 4'h0;
            qspi_dq_oe  <= 1'b0;
            active      <= 1'b0;
        end else begin
            sh_release <= 1'b0;
            div_set    <= (qspi_div < DMIN) ? DMIN : qspi_div;
            req        <= {req[0], 1'b0};

            if (state == S_PRE || state == S_DUMMY || state == S_DATA) begin
                dcnt <= tock ? 8'd0 : dcnt + 1'b1;
                if (tock) qspi_sclk <= ~qspi_sclk;
            end

            // stage the next byte
            if (req[1]) begin
                if (dleft == 11'd0) begin
                    nxt <= 8'h00;                       // xfer_fixed padding
                end else begin
                    dleft <= dleft - 1'b1;
                    if      (!mark && pat[0]) nxt <= tick[7:0];
                    else if (!mark && pat[1]) nxt <= t_hi[7:0];
                    else if (!mark && pat[2]) nxt <= t_hi[15:8];
                    else if (!mark && pat[3]) nxt <= t_hi[23:16];
                    else                      nxt <= sh_q[7:0];
                    if (!mark && pat[0]) t_hi <= tick[31:8];
                    if (mark)              pos <= 5'd0;
                    else if (pos != 5'd16) pos <= pos + 1'b1;
                    pat <= {!mark && (pos == 5'd13), !mark && (pos == 5'd12),
                            !mark && (pos == 5'd11), !mark && (pos == 5'd10)};
                end
            end

            case (state)
                S_IDLE: begin
                    qspi_dq_oe <= esp_ready_sync;
                    if (go) begin
                        state      <= S_LEAD;
                        active     <= 1'b1;
                        qspi_dq_oe <= 1'b1;
                        dlast      <= div_set - 8'd1;
                        lead_last  <= {div_set, 1'b0} - 9'd1;
                        gcnt       <= '0;
                        done_txn   <= 1'b0;
                        fidx       <= '0;
                        req        <= 2'b01;
                        dleft      <= sh_len;
                        tleft      <= xfer_fixed ? 11'(MAX_XFER) : sh_len;
                        low_next   <= 1'b0;
                        pos        <= 5'd16;
                        pat        <= 4'b0000;
                    end
                end

                S_LEAD: begin
                    if (gcnt != GW'(lead_last)) begin
                        gcnt <= gcnt + 1'b1;
                    end else begin
                        state       <= S_PRE;
                        qspi_cs_n   <= 1'b0;
                        dcnt        <= 8'd0;
                        bcnt        <= 5'd0;
                        pre         <= {CMD_BYTE, ADDR_BYTE};
                        qspi_dq_out <= {3'b000, CMD_BYTE[7]};
                    end
                end

                S_PRE: if (fall) begin
                    pre         <= {pre[14:0], 1'b0};
                    qspi_dq_out <= {3'b000, pre[14]};
                    if (bcnt == PRE_LAST) begin
                        state       <= S_DUMMY;
                        bcnt        <= 5'd0;
                        qspi_dq_out <= 4'h0;
                    end else begin
                        bcnt <= bcnt + 1'b1;
                    end
                end

                S_DUMMY: if (fall) begin
                    if (bcnt != DUM_LAST) bcnt  <= bcnt + 1'b1;
                    else if (done_txn)    state <= S_TAIL;
                    else                  state <= S_DATA;
                end

                S_DATA: if (fall) begin
                    if (low_next) begin
                        qspi_dq_out <= cur[3:0];
                        low_next    <= 1'b0;
                    end else if (tleft == 11'd0) begin
                        state <= S_TAIL;
                    end
                end

                S_TAIL: begin
                    qspi_sclk <= 1'b0;
                    if (!tock) begin
                        dcnt <= dcnt + 1'b1;
                    end else begin
                        dcnt        <= 8'd0;
                        qspi_cs_n   <= 1'b1;
                        qspi_dq_out <= 4'h0;
                        gcnt        <= '0;
                        if (done_txn) begin
                            state      <= S_SEG;
                            sh_release <= 1'b1;
                            active     <= 1'b0;
                        end else begin
                            state <= S_GAP;
                        end
                    end
                end

                S_GAP: begin
                    if (gcnt != CS_GAP_LAST) begin
                        gcnt <= gcnt + 1'b1;
                    end else begin
                        state       <= S_PRE;
                        done_txn    <= 1'b1;
                        qspi_cs_n   <= 1'b0;
                        dcnt        <= 8'd0;
                        bcnt        <= 5'd0;
                        pre         <= {DONE_BYTE, ADDR_BYTE};
                        qspi_dq_out <= {3'b000, DONE_BYTE[7]};
                    end
                end

                default: begin                      // S_SEG
                    // the clock in which chip select rises still drives
                    if (!sh_release) qspi_dq_oe <= esp_ready_sync;
                    if (gcnt != SEG_GAP_LAST) gcnt  <= gcnt + 1'b1;
                    else                      state <= S_IDLE;
                end
            endcase

            if (load) begin
                cur         <= nxt;
                qspi_dq_out <= nxt[7:4];
                low_next    <= 1'b1;
                tleft       <= tleft - 1'b1;
                fidx        <= fidx + 1'b1;
                req         <= 2'b01;
            end
        end
    end

endmodule

`default_nettype wire
