// ============================================================================
// link_asm.sv -- build ESP transfers out of whole records.
// ----------------------------------------------------------------------------
// NSLOT transfer slots are used as a ring in one block RAM, 9 bits wide (the
// byte and the first-byte mark of link_fifo). One slot is being filled; the
// finished ones wait for the shifter and leave in the order they were closed.
//
// WHO GOES IN NEXT. A complete live record always goes first. A backfill record
// (the pull stream of DESIGN.md 4.3) is taken only when no live record is
// waiting, and only while at most ONE finished transfer is waiting or being
// sent. Without that second rule the backfill source, which is never short of
// data, would fill every slot and a new live record would queue behind four
// transfers. With it at most two transfers holding backfill are ahead of a live
// record (a transfer of earlier live records, closed by its timeout, can be
// ahead of it as well). Once a record has been started it is finished, however
// long its source pauses.
//
// WHEN A TRANSFER CLOSES. The next record does not fit; or it holds xfer_recs
// live records; or xfer_timeout ticks have passed since its first record went
// in. Nothing else closes it: with xfer_timeout 0 a part-filled transfer waits
// for more records.
//
// TIMING. The room left in the open slot is kept in a register so the fit test
// is a single comparison, and the age of the slot is a subtraction followed by
// a registered comparison.
// ============================================================================

`default_nettype none

module link_asm #(
    parameter int MAX_XFER = 1420,
    parameter int NSLOT    = 4,             // at least 2
    parameter int SW       = $clog2(NSLOT),
    parameter int XW       = $clog2(MAX_XFER)
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [31:0]      tick,
    input  wire             link_en,
    input  wire             enable,
    input  wire [3:0]       xfer_recs,
    input  wire [31:0]      xfer_timeout,

    // live records, from link_fifo
    input  wire             have_rec,
    input  wire [10:0]      head_len,
    output wire             pop,
    output wire             fifo_rd,
    input  wire [8:0]       fifo_q,

    // backfill records
    input  wire             bf_valid,
    output reg              bf_ready,
    input  wire [7:0]       bf_data,
    input  wire             bf_sop,
    input  wire             bf_eop,
    input  wire [10:0]      bf_len,

    // to the shifter: the oldest finished slot
    output wire             sh_avail,
    output wire [SW-1:0]    sh_slot,
    output wire [10:0]      sh_len,
    output wire [5:0]       sh_nlive,
    output wire [5:0]       sh_nbf,
    input  wire             sh_release,     // one clock: that slot is free again
    input  wire [SW+XW-1:0] sh_addr,
    output reg  [8:0]       sh_q,

    output reg              holding
);

    localparam [10:0]   MAXL      = 11'(MAX_XFER);
    localparam [SW-1:0] SLOT_LAST = SW'(NSLOT - 1);
    localparam [SW:0]   ALL_FULL  = (SW+1)'(NSLOT);

    localparam [1:0] A_IDLE  = 2'd0,
                     A_LIVE  = 2'd1,        // copying out of the live FIFO
                     A_LLAST = 2'd2,        // its last byte is being written
                     A_BF    = 2'd3;

    reg [8:0]  smem [0:(NSLOT << XW)-1];
    reg [10:0] len_tab   [0:NSLOT-1];
    reg [5:0]  nlive_tab [0:NSLOT-1];
    reg [5:0]  nbf_tab   [0:NSLOT-1];

    reg [1:0]    state;
    reg [SW-1:0] wslot, rslot;
    reg [SW:0]   nfull;                     // finished, not yet released
    reg [XW-1:0] waddr;                     // next free byte of the open slot
    reg [10:0]   room;
    reg          open_has;                  // the open slot holds a record
    reg [5:0]    n_live, n_bf;
    reg [10:0]   left;                      // live bytes still to read
    reg          rd_d;                      // fifo_q is a byte to store
    reg [31:0]   t_first, age;
    reg [1:0]    age_ok;                    // age belongs to this slot
    reg          expired;
    reg [3:0]    recs_eff;

    wire slot_open = (nfull != ALL_FULL);
    wire full_up   = open_has && ((n_live >= 6'(recs_eff)) || expired);
    wire live_go   = slot_open && !full_up && have_rec;
    wire bf_want   = slot_open && !full_up && !have_rec && bf_valid && bf_sop &&
                     link_en && enable && (nfull <= (SW+1)'(1));
    wire live_fits = (head_len <= room);
    wire bf_fits   = (bf_len <= room);

    wire start_live = (state == A_IDLE) && live_go && live_fits;
    wire start_bf   = (state == A_IDLE) && bf_want && bf_fits;
    wire close      = (state == A_IDLE) && slot_open &&
                      (full_up || (live_go && !live_fits) || (bf_want && !bf_fits));

    wire bf_take = (state == A_BF) && bf_valid && bf_ready;

    assign pop     = start_live;
    assign fifo_rd = (state == A_LIVE);

    assign sh_avail = (nfull != '0);
    assign sh_slot  = rslot;
    assign sh_len   = len_tab[rslot];
    assign sh_nlive = nlive_tab[rslot];
    assign sh_nbf   = nbf_tab[rslot];

    // block RAM: one write port, one registered read port
    wire       swe = rd_d || bf_take;
    wire [8:0] sd  = bf_take ? {bf_sop, bf_data} : fifo_q;
    always @(posedge clk) begin
        if (swe) smem[{wslot, waddr}] <= sd;
    end
    always @(posedge clk) begin
        sh_q <= smem[sh_addr];
    end

    always @(posedge clk) begin
        if (close) begin
            len_tab[wslot]   <= MAXL - room;
            nlive_tab[wslot] <= n_live;
            nbf_tab[wslot]   <= n_bf;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= A_IDLE;
            wslot    <= '0;
            rslot    <= '0;
            nfull    <= '0;
            waddr    <= '0;
            room     <= MAXL;
            open_has <= 1'b0;
            n_live   <= 6'd0;
            n_bf     <= 6'd0;
            left     <= 11'd0;
            rd_d     <= 1'b0;
            bf_ready <= 1'b0;
            t_first  <= 32'd0;
            age      <= 32'd0;
            age_ok   <= 2'b00;
            expired  <= 1'b0;
            recs_eff <= 4'd1;
            holding  <= 1'b0;
        end else begin
            recs_eff <= (xfer_recs == 4'd0) ? 4'd1 : xfer_recs;
            rd_d     <= fifo_rd;
            if (swe) waddr <= waddr + 1'b1;

            age     <= tick - t_first;
            age_ok  <= {age_ok[0], open_has};
            expired <= age_ok[1] && open_has && (xfer_timeout != 32'd0) &&
                       (age >= xfer_timeout);

            case (state)
                A_IDLE: begin
                    if (start_live || start_bf) begin
                        open_has <= 1'b1;
                        if (!open_has) t_first <= tick;
                    end
                    if (start_live) begin
                        state  <= A_LIVE;
                        room   <= room - head_len;
                        left   <= head_len;
                        n_live <= n_live + 1'b1;
                    end
                    if (start_bf) begin
                        state    <= A_BF;
                        room     <= room - bf_len;
                        bf_ready <= 1'b1;
                        n_bf     <= n_bf + 1'b1;
                    end
                end
                A_LIVE: begin
                    left <= left - 1'b1;
                    if (left == 11'd1) state <= A_LLAST;
                end
                A_LLAST: state <= A_IDLE;
                default: begin
                    if (bf_take && bf_eop) begin
                        bf_ready <= 1'b0;
                        state    <= A_IDLE;
                    end
                end
            endcase

            if (close) begin
                wslot    <= (wslot == SLOT_LAST) ? '0 : wslot + 1'b1;
                waddr    <= '0;
                room     <= MAXL;
                open_has <= 1'b0;
                n_live   <= 6'd0;
                n_bf     <= 6'd0;
                age_ok   <= 2'b00;
                expired  <= 1'b0;
            end
            if (sh_release) rslot <= (rslot == SLOT_LAST) ? '0 : rslot + 1'b1;
            nfull <= nfull + (SW+1)'(close) - (SW+1)'(sh_release);

            holding <= (state != A_IDLE) || open_has || (nfull != '0);
        end
    end

endmodule

`default_nettype wire
