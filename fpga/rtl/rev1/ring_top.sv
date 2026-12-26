// ============================================================================
// ring_top.sv -- the PSRAM ring: writer, two readers, arbiter and start-up.
// ----------------------------------------------------------------------------
// Every record that is pushed is written into the PSRAM at the address its
// stream offset gives, so that data the radio or the card could not take can
// be read again.
//
// Once the engine has started the chips, each good chip gets an 8-byte line
// test (the ID read used one data line only). Then the chips in use and the
// ring's size are fixed. A chip that answered with the substitute part's ID is
// half the size, and then every chip in use is used as half the size. Until
// this is done the writer drops and counts records.
//
// The chips in use can be overridden while sampling is stopped and both
// readers are idle. That moves every offset to another place, so the ring is
// emptied.
//
// oldest_off is the oldest record a reader can be started at and not have to
// jump at once. It is kept with a search of its own in the boundary index.
// ============================================================================

`default_nettype none

module ring_top #(
    parameter int CHIP_AW    = 24,       // address bits per chip, 11..24; same value as psram_qpi
    parameter int BURST_MAX  = 32,       // same value as psram_qpi; a multiple of 4, 28 or more
    parameter int FIFO_BYTES = 2048,     // write FIFO, a power of two
    parameter int IDX_SHIFT  = 16,       // one boundary index entry per 2^IDX_SHIFT bytes
    parameter int GUARD      = 8192,     // a reader keeps this far from being overwritten
    parameter logic [7:0] ID0_B = 8'h0D  // first ID byte of the half-size part
) (
    input  wire               clk,             // 96 MHz
    input  wire               rst_n,           // synchronous, active low

    // settings
    input  wire               stopped,         // 1: sampling is stopped; an override may be taken
    input  wire               chips_ovr_en,    // use chips_ovr instead of the start-up result
    input  wire [1:0]         chips_ovr,       // chips to use; a chip with chip_ok low is never used
    input  wire               clear,           // strobe: zero ring_drops and both lost counters

    // push record stream, DESIGN 4.1
    input  wire               prs_valid,
    input  wire [7:0]         prs_data,
    input  wire               prs_sop,
    input  wire               prs_eop,
    input  wire [10:0]        prs_len,
    input  wire [31:0]        prs_off,
    output wire               ring_drop,       // one clock: a record was not taken
    output wire [31:0]        ring_drop_off,   // its offset, valid with ring_drop
    output wire [10:0]        ring_drop_len,   // its length, valid with ring_drop

    // reader A
    input  wire               rda_start,       // strobe, only while rda_busy is low
    input  wire [31:0]        rda_from,        // taken at start
    input  wire [31:0]        rda_to,          // taken at start; not used with rda_follow
    input  wire               rda_follow,      // taken at start: never finish, wait for new data
    input  wire               rda_stop,        // strobe: finish the record being sent, then stop
    output wire               rda_busy,
    output wire               rda_done,        // one clock, when rda_busy falls
    output wire [31:0]        rda_cur,         // everything before this was sent or counted as lost
    output wire               rda_skip,        // one clock: bytes were skipped
    output wire [31:0]        rda_skip_from,   // first byte skipped, valid with rda_skip
    output wire [31:0]        rda_skip_to,     // one past the last, valid with rda_skip
    output wire [31:0]        rda_lost,        // bytes skipped since reset or clear
    output wire               rda_valid,       // pull record stream, DESIGN 4.3
    input  wire               rda_ready,
    output wire [7:0]         rda_data,
    output wire               rda_sop,
    output wire               rda_eop,
    output wire [10:0]        rda_len,

    // reader B: the same
    input  wire               rdb_start,
    input  wire [31:0]        rdb_from,
    input  wire [31:0]        rdb_to,
    input  wire               rdb_follow,
    input  wire               rdb_stop,
    output wire               rdb_busy,
    output wire               rdb_done,
    output wire [31:0]        rdb_cur,
    output wire               rdb_skip,
    output wire [31:0]        rdb_skip_from,
    output wire [31:0]        rdb_skip_to,
    output wire [31:0]        rdb_lost,
    output wire               rdb_valid,
    input  wire               rdb_ready,
    output wire [7:0]         rdb_data,
    output wire               rdb_sop,
    output wire               rdb_eop,
    output wire [10:0]        rdb_len,

    // status
    output reg                ring_tested,     // the line test has finished on every chip
    output reg                ring_ready,      // records are being taken
    output reg  [1:0]         ring_chips,      // chips in use
    output reg                ring_half,       // each chip is used as 2^(CHIP_AW-1) bytes
    output reg  [1:0]         ring_test_fail,  // chip_ok was high but the line test failed
    output reg  [4:0]         ring_bytes_log2, // log2(R); 0 when no chip is in use
    output wire [31:0]        wr_done_off,     // end of the last record completely written
    output wire [31:0]        oldest_off,      // oldest offset worth starting a reader at
    output wire [31:0]        ring_drops,      // records not taken since reset or clear

    // from psram_qpi
    input  wire               init_done,
    input  wire [1:0]         chip_ok,
    input  wire [47:0]        chip_id,         // chip k: byte 0 at [24*k +: 8]

    // bus port to psram_qpi, DESIGN 4.4
    output wire               b_req,
    output wire               b_we,
    output wire               b_chip,
    output wire [CHIP_AW-1:0] b_addr,
    output wire [6:0]         b_len,
    input  wire               b_gnt,
    output wire [7:0]         b_wdata,
    input  wire               b_wpop,
    input  wire [7:0]         b_rdata,
    input  wire               b_rvalid,
    input  wire               b_done
);

    // index address bits: one entry per block of the largest ring
    localparam int IXW = CHIP_AW + 1 - IDX_SHIFT;

    generate
        if (2*GUARD + (1 << (IDX_SHIFT+1)) > (1 << (CHIP_AW-1))) begin : g_chk_room
            $error("ring_top: GUARD and IDX_SHIFT do not fit the smallest ring");
        end
        if (GUARD < 2*BURST_MAX) begin : g_chk_guard
            $error("ring_top: GUARD must be at least two bursts");
        end
        if (IDX_SHIFT < 8 || IDX_SHIFT > CHIP_AW) begin : g_chk_shift
            $error("ring_top: IDX_SHIFT must be 8 to CHIP_AW");
        end
        if (BURST_MAX < 28 || (BURST_MAX % 4) != 0) begin : g_chk_burst
            $error("ring_top: BURST_MAX must be a multiple of 4, 28 or more");
        end
        if (FIFO_BYTES < 512 || (FIFO_BYTES & (FIFO_BYTES - 1)) != 0) begin : g_chk_fifo
            $error("ring_top: FIFO_BYTES must be a power of two, 512 or more");
        end
    endgenerate

    localparam [3:0] T_WAIT  = 4'd0,
                     T_PICK  = 4'd1,
                     T_WREQ  = 4'd2,
                     T_WDONE = 4'd3,
                     T_RREQ  = 4'd4,
                     T_RDONE = 4'd5,
                     T_CFG   = 4'd6,
                     T_CLR   = 4'd7,
                     T_RUN   = 4'd8,
                     T_DRAIN = 4'd9;

    function [7:0] pattern(input [2:0] i);
        case (i)
            3'd0:    pattern = 8'hA5;
            3'd1:    pattern = 8'h5A;
            3'd2:    pattern = 8'h3C;
            3'd3:    pattern = 8'hC3;
            3'd4:    pattern = 8'h0F;
            3'd5:    pattern = 8'hF0;
            3'd6:    pattern = 8'h96;
            default: pattern = 8'h69;
        endcase
    endfunction

    reg [3:0]  state;
    reg        k;                    // chip under test
    reg        testing;              // the bus port belongs to the line test
    reg        t_req, t_we;
    reg [2:0]  pat_i, chk_i;
    reg [3:0]  good;
    reg        flush;
    reg [3:0]  quiet;
    reg        from_ovr;             // T_CFG was reached from an override
    reg [1:0]  pick_q;               // the chips asked for then

    reg [31:0] lim_all, lim_jump, lim_keep;

    // ---- writer, readers, arbiter ------------------------------------------
    wire        clr_busy, wr_any, first_vld, wr_empty;
    wire [31:0] wr_head, first_off;
    wire [3*IXW-1:0] ix_addr;
    wire [92:0] ix_data;

    wire [2:0]  c_req, c_gnt, c_done, c_rvalid;
    wire [95:0] c_off;
    wire [20:0] c_len;
    wire [7:0]  c_rdata, c_wdata;
    wire        c_wpop, arb_idle;

    wire               a_req, a_we, a_chip;
    wire [CHIP_AW-1:0] a_addr;
    wire [6:0]         a_len;
    wire [7:0]         a_wdata;

    wire at_rest_a, at_rest_b;

    ring_wr #(.FIFO_BYTES(FIFO_BYTES), .BURST_MAX(BURST_MAX), .IDX_SHIFT(IDX_SHIFT),
              .IXW(IXW)) u_wr (
        .clk(clk), .rst_n(rst_n), .en(ring_ready), .flush(flush), .clr_busy(clr_busy),
        .clear(clear), .lim_jump(lim_jump),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off),
        .ring_drop(ring_drop), .ring_drop_off(ring_drop_off),
        .ring_drop_len(ring_drop_len), .ring_drops(ring_drops),
        .c_req(c_req[0]), .c_off(c_off[0 +: 32]), .c_len(c_len[0 +: 7]),
        .c_gnt(c_gnt[0]), .c_done(c_done[0]), .c_wdata(c_wdata), .c_wpop(c_wpop),
        .wr_done_off(wr_done_off), .wr_head(wr_head), .wr_any(wr_any),
        .first_off(first_off), .first_vld(first_vld), .wr_empty(wr_empty),
        .ix_addr(ix_addr), .ix_data(ix_data));

    ring_rd #(.BURST_MAX(BURST_MAX), .IDX_SHIFT(IDX_SHIFT), .IXW(IXW)) u_rda (
        .clk(clk), .rst_n(rst_n),
        .start(rda_start), .from_off(rda_from), .to_off(rda_to), .follow(rda_follow),
        .stop(rda_stop), .clear(clear), .busy(rda_busy), .done(rda_done),
        .cur_off(rda_cur), .skip(rda_skip), .skip_from(rda_skip_from),
        .skip_to(rda_skip_to), .lost_bytes(rda_lost), .at_rest(at_rest_a),
        .ring_ready(ring_ready), .wr_any(wr_any), .wr_done_off(wr_done_off),
        .wr_head(wr_head), .first_off(first_off), .first_vld(first_vld),
        .lim_all(lim_all), .lim_jump(lim_jump), .lim_keep(lim_keep),
        .ix_addr(ix_addr[0 +: IXW]), .ix_data(ix_data[0 +: 31]),
        .c_req(c_req[1]), .c_off(c_off[32 +: 32]), .c_len(c_len[7 +: 7]),
        .c_gnt(c_gnt[1]), .c_done(c_done[1]), .c_rdata(c_rdata), .c_rvalid(c_rvalid[1]),
        .o_valid(rda_valid), .o_ready(rda_ready), .o_data(rda_data), .o_sop(rda_sop),
        .o_eop(rda_eop), .o_len(rda_len));

    ring_rd #(.BURST_MAX(BURST_MAX), .IDX_SHIFT(IDX_SHIFT), .IXW(IXW)) u_rdb (
        .clk(clk), .rst_n(rst_n),
        .start(rdb_start), .from_off(rdb_from), .to_off(rdb_to), .follow(rdb_follow),
        .stop(rdb_stop), .clear(clear), .busy(rdb_busy), .done(rdb_done),
        .cur_off(rdb_cur), .skip(rdb_skip), .skip_from(rdb_skip_from),
        .skip_to(rdb_skip_to), .lost_bytes(rdb_lost), .at_rest(at_rest_b),
        .ring_ready(ring_ready), .wr_any(wr_any), .wr_done_off(wr_done_off),
        .wr_head(wr_head), .first_off(first_off), .first_vld(first_vld),
        .lim_all(lim_all), .lim_jump(lim_jump), .lim_keep(lim_keep),
        .ix_addr(ix_addr[IXW +: IXW]), .ix_data(ix_data[31 +: 31]),
        .c_req(c_req[2]), .c_off(c_off[64 +: 32]), .c_len(c_len[14 +: 7]),
        .c_gnt(c_gnt[2]), .c_done(c_done[2]), .c_rdata(c_rdata), .c_rvalid(c_rvalid[2]),
        .o_valid(rdb_valid), .o_ready(rdb_ready), .o_data(rdb_data), .o_sop(rdb_sop),
        .o_eop(rdb_eop), .o_len(rdb_len));

    // The engine's answers to the line test must not reach the clients.
    ring_arb #(.CHIP_AW(CHIP_AW)) u_arb (
        .clk(clk), .rst_n(rst_n), .ring_chips(ring_chips), .ring_half(ring_half),
        .c_req(c_req), .c_off(c_off), .c_len(c_len), .c_gnt(c_gnt), .c_done(c_done),
        .c_rvalid(c_rvalid), .c_rdata(c_rdata), .c_wpop(c_wpop), .c_wdata(c_wdata),
        .idle(arb_idle),
        .b_req(a_req), .b_we(a_we), .b_chip(a_chip), .b_addr(a_addr), .b_len(a_len),
        .b_gnt(b_gnt && !testing), .b_wdata(a_wdata), .b_wpop(b_wpop && !testing),
        .b_rdata(b_rdata), .b_rvalid(b_rvalid && !testing), .b_done(b_done && !testing));

    assign b_req   = testing ? t_req : a_req;
    assign b_we    = testing ? t_we : a_we;
    assign b_chip  = testing ? k : a_chip;
    assign b_addr  = testing ? {CHIP_AW{1'b0}} : a_addr;
    assign b_len   = testing ? 7'd8 : a_len;
    assign b_wdata = testing ? pattern(pat_i) : a_wdata;

    // ---- the choice of chips -----------------------------------------------
    wire [1:0] want = (chips_ovr_en && stopped) ? (chips_ovr & chip_ok)
                                                : (chip_ok & ~ring_test_fail);
    wire [1:0] sel  = from_ovr ? pick_q : want;
    wire       half = (sel[0] && chip_id[0 +: 8] == ID0_B) ||
                      (sel[1] && chip_id[24 +: 8] == ID0_B);

    // one clock behind ring_bytes_log2
    wire [31:0] ring_size = 32'd1 << ring_bytes_log2;

    always @(posedge clk) begin
        if (!rst_n) begin
            lim_all  <= 32'd0;
            lim_jump <= 32'd0;
            lim_keep <= 32'd0;
        end else begin
            lim_all  <= ring_size;
            lim_jump <= ring_size - GUARD;
            lim_keep <= ring_size - 2*GUARD;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= T_WAIT;
            k               <= 1'b0;
            testing         <= 1'b0;
            t_req           <= 1'b0;
            t_we            <= 1'b0;
            pat_i           <= 3'd0;
            chk_i           <= 3'd0;
            good            <= 4'd0;
            flush           <= 1'b0;
            quiet           <= 4'd0;
            from_ovr        <= 1'b0;
            pick_q          <= 2'b00;
            ring_tested     <= 1'b0;
            ring_ready      <= 1'b0;
            ring_chips      <= 2'b00;
            ring_half       <= 1'b0;
            ring_test_fail  <= 2'b00;
            ring_bytes_log2 <= 5'd0;
        end else begin
            flush <= 1'b0;
            if (testing && b_wpop) pat_i <= pat_i + 3'd1;

            case (state)
                T_WAIT: if (init_done) begin
                    k       <= 1'b0;
                    testing <= 1'b1;
                    state   <= T_PICK;
                end

                T_PICK: if (chip_ok[k]) begin
                    t_req <= 1'b1;
                    t_we  <= 1'b1;
                    pat_i <= 3'd0;
                    state <= T_WREQ;
                end else if (!k) begin
                    k <= 1'b1;
                end else begin
                    testing <= 1'b0;
                    state   <= T_CFG;
                end

                T_WREQ: if (b_gnt) begin
                    t_req <= 1'b0;
                    state <= T_WDONE;
                end

                T_WDONE: if (b_done) begin
                    t_req <= 1'b1;
                    t_we  <= 1'b0;
                    chk_i <= 3'd0;
                    good  <= 4'd0;
                    state <= T_RREQ;
                end

                T_RREQ: if (b_gnt) begin
                    t_req <= 1'b0;
                    state <= T_RDONE;
                end

                T_RDONE: begin
                    if (b_rvalid) begin
                        chk_i <= chk_i + 3'd1;
                        if (b_rdata == pattern(chk_i)) good <= good + 4'd1;
                    end
                    if (b_done) begin
                        if (good != 4'd8) ring_test_fail[k] <= 1'b1;
                        if (!k) begin
                            k     <= 1'b1;
                            state <= T_PICK;
                        end else begin
                            testing <= 1'b0;
                            state   <= T_CFG;
                        end
                    end
                end

                T_CFG: begin
                    ring_tested     <= 1'b1;
                    ring_chips      <= sel;
                    ring_half       <= half;
                    ring_bytes_log2 <= (sel == 2'b00) ? 5'd0
                                       : 5'(CHIP_AW) - 5'(half) + 5'(sel == 2'b11);
                    from_ovr        <= 1'b0;
                    flush           <= 1'b1;
                    state           <= T_CLR;
                end

                T_CLR: if (!flush && !clr_busy) begin
                    ring_ready <= (ring_chips != 2'b00);
                    state      <= T_RUN;
                end

                T_RUN: if (stopped && !rda_busy && !rdb_busy && want != ring_chips) begin
                    ring_ready <= 1'b0;
                    pick_q     <= want;
                    from_ovr   <= 1'b1;
                    quiet      <= 4'd0;
                    state      <= T_DRAIN;
                end

                T_DRAIN: if (wr_empty && at_rest_a && at_rest_b && arb_idle) begin
                    quiet <= quiet + 4'd1;
                    if (quiet == 4'd7) state <= T_CFG;
                end else begin
                    quiet <= 4'd0;
                end

                default: state <= T_WAIT;
            endcase
        end
    end

    // ---- oldest_off ----------------------------------------------------------
    reg        o_run;                // o_reg holds a value of this filling
    reg        o_busy;               // a search is running
    reg        o_go;
    reg [31:0] o_reg, o_lo;
    wire       o_found;
    wire [31:0] o_t;

    assign oldest_off = !wr_any ? wr_done_off : !o_run ? first_off : o_reg;

    ring_find #(.IDX_SHIFT(IDX_SHIFT), .IXW(IXW)) u_oldest (
        .clk(clk), .rst_n(rst_n), .go(o_go), .lo(o_lo), .hi(wr_done_off),
        .ix_addr(ix_addr[2*IXW +: IXW]), .ix_data(ix_data[62 +: 31]),
        .found(o_found), .t(o_t));

    always @(posedge clk) begin
        if (!rst_n) begin
            o_run  <= 1'b0;
            o_busy <= 1'b0;
            o_go   <= 1'b0;
            o_reg  <= 32'd0;
            o_lo   <= 32'd0;
        end else begin
            o_go <= 1'b0;
            if (!wr_any) begin
                o_run  <= 1'b0;
                o_busy <= 1'b0;
            end else if (!o_run) begin
                o_run <= 1'b1;
                o_reg <= first_off;
            end else if (!o_busy) begin
                if ((wr_head - o_reg) > lim_keep) begin
                    o_lo   <= wr_head - lim_keep;
                    o_go   <= 1'b1;
                    o_busy <= 1'b1;
                end
            end else if (o_found && !o_go) begin
                o_reg  <= o_t;
                o_busy <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
