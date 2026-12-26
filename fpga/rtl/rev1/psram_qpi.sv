// ============================================================================
// psram_qpi.sv -- the bus engine for the two PSRAM chips on one four-line bus.
// ----------------------------------------------------------------------------
// It starts each chip (one line, then quad mode), then turns one request at a
// time into one read or write burst. The transfers are drawn clock by clock in
// docs/rev1/datasheets/psram.md.
//
// ONE SHIFTER FOR EVERYTHING
//   Start-up commands, the ID read and both bursts differ only in a few
//   numbers: one line or four, how many clocks the lines are driven, how many
//   clocks in all, and where the data starts. One shifter takes those numbers,
//   so the chip-select and clock timing exists once and is tested once.
//
// THE SAMPLE POINT IS A DELAY LINE
//   Read data comes back late: two pad flip-flops plus the round trip on the
//   board. rd_phase counts 96 MHz ticks from the edge that raises sclk to the
//   edge that samples dq_in. That can be longer than a bus clock, so each
//   rising edge of a data clock is put into a delay line and tapped at
//   rd_phase. The samples are counted; the clock count does not say when the
//   last one is in.
//
// CHIP SELECT WAITS FOR THE LAST SAMPLE
//   The part may switch its outputs off as soon as chip select rises, with no
//   minimum time. So chip select stays low until the last nibble is in.
//
// ONLY TWO SPEEDS
//   sclk is 24 MHz, or 48 MHz with `fast`. At 16 MHz and below a 32-byte burst
//   would hold chip select low longer than the part allows (4 us). Start-up is
//   always at 24 MHz: the ID read must be short enough, and the substitute
//   part allows 33 MHz at most for it.
//
// Chip select is high for CSH_CLKS = 4 ticks after every transfer. That is one
// period at 24 MHz and two at 48 MHz, so a change of speed is safe.
//
// The requester keeps the page rule (a burst never crosses 1024 bytes) and
// names only chips whose chip_ok is high. The engine only clamps len.
// ============================================================================

`default_nettype none

module psram_qpi #(
    parameter int NCHIP         = 2,
    parameter int CHIP_AW       = 24,      // address bits per chip, 11..24
    parameter int BURST_MAX     = 32,      // longest burst, bytes
    parameter int TCEM_CLKS     = 336,     // chip select low limit, clk ticks (3.5 us)
    parameter int WAIT_PU_CLKS  = 19200,   // 200 us after reset
    parameter int WAIT_RST_CLKS = 19200,   // 200 us after the software reset
    parameter int TRIES         = 4,       // start-up tries per chip, 1..15
    parameter int CSH_CLKS      = 4,       // chip select high before done, clk ticks, >= 4
    parameter logic [7:0] ID0_A    = 8'h9D,   // ISSI
    parameter logic [7:0] ID0_B    = 8'h0D,   // AP Memory substitute
    parameter logic [7:0] ID1      = 8'h5D,   // passed factory test
    parameter logic [7:0] OP_EXIT  = 8'hF5,
    parameter logic [7:0] OP_RSTEN = 8'h66,
    parameter logic [7:0] OP_RST   = 8'h99,
    parameter logic [7:0] OP_ID    = 8'h9F,
    parameter logic [7:0] OP_QPI   = 8'h35,
    parameter logic [7:0] OP_WRITE = 8'h38,
    parameter logic [7:0] OP_READ  = 8'hEB,
    parameter int CW            = (NCHIP > 1) ? $clog2(NCHIP) : 1   // do not override
) (
    input  wire                 clk,         // 96 MHz
    input  wire                 rst_n,       // synchronous, active low

    input  wire                 fast,        // 0: 24 MHz bursts, 1: 48 MHz. Taken at gnt
    input  wire [3:0]           rd_phase,    // sample delay, clk ticks (3 on the board). Taken at each chip-select fall

    output reg                  init_done,   // every chip has been tried
    output reg  [NCHIP-1:0]     chip_ok,     // identity check passed; stable once init_done is high
    output reg  [24*NCHIP-1:0]  chip_id,     // chip k at [24*k +: 24] = {byte2, byte1, byte0}, from its last try

    input  wire                 req,         // held until gnt, low again before done
    input  wire                 we,          // 1 write, 0 read
    input  wire [CW-1:0]        chip,
    input  wire [CHIP_AW-1:0]   addr,        // byte address inside the chip
    input  wire [6:0]           len,         // 1..BURST_MAX
    output reg                  gnt,         // one clock: burst accepted
    input  wire [7:0]           wdata,       // taken in the clock where wpop is high
    output reg                  wpop,        // one clock per written byte
    output reg  [7:0]           rdata,
    output reg                  rvalid,      // one clock per read byte, in order
    output reg                  done,        // one clock: the next burst may be granted

    output reg                  sclk,
    output reg  [NCHIP-1:0]     cs_n,
    output reg  [3:0]           dq_out,
    output reg                  dq_oe,       // 1: drive all four lines
    input  wire [3:0]           dq_in        // from the pad input flip-flops
);

    // The longest read at 24 MHz with rd_phase 15 must fit the chip-select limit.
    generate
        if ((14 + 2*BURST_MAX)*4 + 16 > TCEM_CLKS) begin : g_chk_tcem
            $error("psram_qpi: BURST_MAX is too long for TCEM_CLKS");
        end
        if (CSH_CLKS < 4) begin : g_chk_csh
            $error("psram_qpi: CSH_CLKS must be at least 4");
        end
    endgenerate

    localparam int WAIT_MAX = (WAIT_PU_CLKS > WAIT_RST_CLKS) ? WAIT_PU_CLKS : WAIT_RST_CLKS;
    localparam int WW       = $clog2(WAIT_MAX + 1);
    localparam int GW       = $clog2(CSH_CLKS + 1);

    localparam [2:0] S_WAIT  = 3'd0,   // after reset, and after the reset command
                     S_PULSE = 3'd1,   // one clock with every chip select high
                     S_SEQ   = 3'd2,   // next start-up step
                     S_SHIFT = 3'd3,   // clocks running
                     S_TAIL  = 3'd4,   // hold time, and the last samples
                     S_GAP   = 3'd5,   // chip select high
                     S_IDLE  = 3'd6;

    localparam [2:0] T_EXIT  = 3'd0,
                     T_RSTEN = 3'd1,
                     T_RST   = 3'd2,
                     T_ID    = 3'd3,
                     T_CHECK = 3'd4,
                     T_QPI   = 3'd5,
                     T_NEXT  = 3'd6;

    reg [2:0]      state;
    reg [2:0]      step;
    reg [CW-1:0]   kc;             // chip being started
    reg [3:0]      tries;
    reg [WW-1:0]   wcnt;
    reg            after_rst;      // S_WAIT follows a reset command
    reg [1:0]      pcnt;           // ticks of the lone clock pulse
    reg [GW-1:0]   gcnt;

    // the transfer in progress
    reg            boot;           // a start-up transfer, not a burst
    reg            quad;
    reg            fast_q;
    reg            is_wr;
    reg            is_rd;          // samples dq_in
    reg            is_id;
    reg [3:0]      phase_q;
    reg [7:0]      n;              // bus clock number
    reg [7:0]      n_last;
    reg [7:0]      drv_last;       // last clock on which the lines are driven
    reg [7:0]      dfirst;         // first data clock of a read
    reg [7:0]      nsamp;          // samples expected
    reg [7:0]      scnt;           // samples taken
    reg            hcnt;           // tick within half a bus clock
    reg            tail_half;
    reg [31:0]     sr;             // opcode and address, sent from the top
    reg [7:0]      hold;           // write byte
    reg [3:0]      nib_hi;         // first nibble of a read byte
    reg [23:0]     id_sr;          // byte 0 ends up on top
    reg [14:0]     pipe;

    // ---- what to launch ----------------------------------------------------
    wire go_burst = (state == S_IDLE) && req;
    wire go_boot  = (state == S_SEQ) && (step == T_EXIT || step == T_RSTEN || step == T_RST ||
                                         step == T_ID   || step == T_QPI);
    wire launch   = go_burst || go_boot;

    wire [6:0] len_c = (len == 7'd0)            ? 7'd1 :
                       (32'(len) > BURST_MAX)   ? 7'(BURST_MAX) : len;

    reg        l_quad, l_wr, l_rd, l_id;
    reg [7:0]  l_op;
    reg [23:0] l_addr;
    reg [7:0]  l_nlast, l_drv, l_dfirst, l_nsamp;

    always @* begin
        l_quad   = 1'b0;
        l_wr     = 1'b0;
        l_rd     = 1'b0;
        l_id     = 1'b0;
        l_op     = OP_QPI;
        l_addr   = 24'd0;
        l_nlast  = 8'd7;
        l_drv    = 8'd7;
        l_dfirst = 8'd0;
        l_nsamp  = 8'd0;
        if (go_burst) begin
            l_quad = 1'b1;
            l_addr = 24'(addr);
            if (we) begin
                l_wr    = 1'b1;
                l_op    = OP_WRITE;
                l_nlast = 8'd7 + {len_c, 1'b0};
                l_drv   = 8'd7 + {len_c, 1'b0};
            end else begin
                l_rd     = 1'b1;
                l_op     = OP_READ;
                l_nlast  = 8'd13 + {len_c, 1'b0};
                l_drv    = 8'd7;
                l_dfirst = 8'd14;
                l_nsamp  = {len_c, 1'b0};
            end
        end else begin
            case (step)
                T_EXIT: begin
                    l_quad  = 1'b1;
                    l_op    = OP_EXIT;
                    l_nlast = 8'd1;
                    l_drv   = 8'd1;
                end
                T_RSTEN: l_op = OP_RSTEN;
                T_RST:   l_op = OP_RST;
                T_ID: begin
                    // 8 command, 24 address, 24 data. The last address clock is
                    // left undriven so both ends can never drive line 1.
                    l_rd     = 1'b1;
                    l_id     = 1'b1;
                    l_op     = OP_ID;
                    l_nlast  = 8'd55;
                    l_drv    = 8'd30;
                    l_dfirst = 8'd32;
                    l_nsamp  = 8'd24;
                end
                default: l_op = OP_QPI;
            endcase
        end
    end

    // ---- clock and sample strobes ------------------------------------------
    wire        tock     = fast_q || hcnt;                      // last tick of a half period
    wire        rise_now = (state == S_SHIFT) && tock && !sclk && is_rd && (n >= dfirst);
    wire        fall_now = (state == S_SHIFT) && tock && sclk;
    wire [15:0] pv       = {pipe, rise_now};
    wire        take     = pv[phase_q];
    wire [7:0]  m        = n + 8'd1;                            // the clock that begins at a fall

    wire [7:0] id0 = id_sr[23:16];
    wire [7:0] id1 = id_sr[15:8];
    wire [7:0] id2 = id_sr[7:0];

    wire last_try  = (32'(tries) >= TRIES);
    wire last_chip = (32'(kc) == NCHIP - 1);

    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= S_WAIT;
            step      <= T_EXIT;
            kc        <= '0;
            tries     <= 4'd1;
            wcnt      <= '0;
            after_rst <= 1'b0;
            pcnt      <= 2'd0;
            gcnt      <= '0;
            boot      <= 1'b1;
            quad      <= 1'b0;
            fast_q    <= 1'b0;
            is_wr     <= 1'b0;
            is_rd     <= 1'b0;
            is_id     <= 1'b0;
            phase_q   <= 4'd0;
            n         <= 8'd0;
            n_last    <= 8'd0;
            drv_last  <= 8'd0;
            dfirst    <= 8'd0;
            nsamp     <= 8'd0;
            scnt      <= 8'd0;
            hcnt      <= 1'b0;
            tail_half <= 1'b0;
            sr        <= 32'd0;
            hold      <= 8'd0;
            nib_hi    <= 4'd0;
            id_sr     <= 24'd0;
            pipe      <= 15'd0;
            init_done <= 1'b0;
            chip_ok   <= '0;
            chip_id   <= '0;
            gnt       <= 1'b0;
            wpop      <= 1'b0;
            rdata     <= 8'd0;
            rvalid    <= 1'b0;
            done      <= 1'b0;
            sclk      <= 1'b0;
            cs_n      <= '1;
            dq_out    <= 4'h0;
            dq_oe     <= 1'b0;
        end else begin
            gnt    <= 1'b0;
            wpop   <= 1'b0;
            rvalid <= 1'b0;
            done   <= 1'b0;
            pipe   <= pv[14:0];

            if (wpop) hold <= wdata;

            if (take) begin
                scnt <= scnt + 8'd1;
                if (is_id) begin
                    id_sr <= {id_sr[22:0], dq_in[1]};
                end else if (!scnt[0]) begin
                    nib_hi <= dq_in;
                end else begin
                    rdata  <= {nib_hi, dq_in};
                    rvalid <= 1'b1;
                end
            end

            case (state)
                S_WAIT: begin
                    if (32'(wcnt) >= (after_rst ? WAIT_RST_CLKS : WAIT_PU_CLKS) - 1) begin
                        wcnt <= '0;
                        if (after_rst) begin
                            state <= S_SEQ;
                        end else begin
                            state <= S_PULSE;
                            sclk  <= 1'b1;
                            pcnt  <= 2'd0;
                        end
                    end else begin
                        wcnt <= wcnt + 1'b1;
                    end
                end

                S_PULSE: begin                  // 2 ticks high, 2 low
                    pcnt <= pcnt + 2'd1;
                    if (pcnt == 2'd1) sclk  <= 1'b0;
                    if (pcnt == 2'd3) state <= S_SEQ;
                end

                S_SEQ: begin
                    if (step == T_CHECK) begin
                        chip_id[24*kc +: 24] <= {id2, id1, id0};
                        // A plain `if`, so an unknown value counts as bad.
                        if ((id0 == ID0_A || id0 == ID0_B) && id1 == ID1) begin
                            chip_ok[kc] <= 1'b1;
                            step        <= T_QPI;
                        end else if (!last_try) begin
                            tries <= tries + 4'd1;
                            step  <= T_EXIT;
                        end else begin
                            step <= T_NEXT;
                        end
                    end else if (step == T_NEXT) begin
                        if (last_chip) begin
                            init_done <= 1'b1;
                            state     <= S_IDLE;
                        end else begin
                            kc    <= kc + 1'b1;
                            tries <= 4'd1;
                            step  <= T_EXIT;
                        end
                    end
                    // every other step is a transfer: see `launch` below
                end

                S_SHIFT: begin
                    hcnt <= tock ? 1'b0 : 1'b1;
                    if (tock) sclk <= ~sclk;
                    if (fall_now) begin
                        if (n == n_last) begin
                            state     <= S_TAIL;
                            tail_half <= 1'b0;
                        end else begin
                            n <= m;
                            // wpop one byte ahead: at the start of clock 7 + 2k
                            if (is_wr && n >= 8'd6 && !n[0] && n + 8'd3 <= n_last)
                                wpop <= 1'b1;
                            if (n >= drv_last) begin
                                dq_oe  <= 1'b0;
                                dq_out <= 4'h0;
                            end else if (is_wr && m >= 8'd8) begin
                                dq_out <= m[0] ? hold[3:0] : hold[7:4];
                            end else if (quad) begin
                                dq_out <= sr[27:24];
                                sr     <= {sr[27:0], 4'h0};
                            end else begin
                                dq_out <= {3'b000, sr[30]};
                                sr     <= {sr[30:0], 1'b0};
                            end
                        end
                    end
                end

                S_TAIL: begin
                    tail_half <= 1'b1;
                    if ((fast_q || tail_half) && scnt == nsamp) begin
                        cs_n   <= '1;
                        dq_oe  <= 1'b0;
                        dq_out <= 4'h0;
                        gcnt   <= '0;
                        state  <= S_GAP;
                    end
                end

                S_GAP: begin
                    if (32'(gcnt) != CSH_CLKS - 1) begin
                        gcnt <= gcnt + 1'b1;
                    end else if (!boot) begin
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else if (step == T_RST) begin
                        step      <= T_ID;
                        after_rst <= 1'b1;
                        wcnt      <= '0;
                        state     <= S_WAIT;
                    end else begin
                        step  <= step + 3'd1;
                        state <= S_SEQ;
                    end
                end

                default: ;                      // S_IDLE: see `launch` below
            endcase

            if (launch) begin
                state    <= S_SHIFT;
                boot     <= go_boot;
                quad     <= l_quad;
                fast_q   <= go_burst && fast;
                is_wr    <= l_wr;
                is_rd    <= l_rd;
                is_id    <= l_id;
                phase_q  <= rd_phase;
                n        <= 8'd0;
                n_last   <= l_nlast;
                drv_last <= l_drv;
                dfirst   <= l_dfirst;
                nsamp    <= l_nsamp;
                scnt     <= 8'd0;
                pipe     <= 15'd0;       // old strobes must not reach a later tap
                hcnt     <= 1'b0;
                sr       <= {l_op, l_addr};
                sclk     <= 1'b0;
                cs_n     <= ~(NCHIP'(1) << (go_burst ? chip : kc));
                dq_oe    <= 1'b1;
                dq_out   <= l_quad ? l_op[7:4] : {3'b000, l_op[7]};
                gnt      <= go_burst;
            end
        end
    end

endmodule

`default_nettype wire
