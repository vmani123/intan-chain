// ============================================================================
// ring_wr.sv -- writes the push record stream into the PSRAM ring.
// ----------------------------------------------------------------------------
// The push stream has no ready, so a record is either taken whole or dropped
// whole. That is decided on its first byte: does the whole length fit in the
// FIFO? A taken record goes into the FIFO and, at its last byte, gets a
// descriptor. Only then can the drain side see it (store and forward).
//
// The drain side writes one record after another, in bursts that never cross
// a 1,024-byte page. wr_head moves when a burst is granted, before any byte
// reaches the chip. wr_done_off moves when the last burst of a record is done.
// The readers rely on both.
//
// HOLES
//   When records are dropped, the ring keeps what was at those addresses
//   before. After a reset of the FPGA that can be a good record of the last
//   session with the same offset. So four zero bytes are written at the start
//   of each hole, before wr_done_off passes it, and a reader's header check
//   fails there.
//
// BOUNDARY INDEX
//   For each 2^IDX_SHIFT bytes of stream, the offset of the first record that
//   starts in that block. It is kept three times, one block RAM each, so that
//   both readers and the oldest_off tracker have a read port of their own.
//
// An index entry holds the whole offset, so a reader can see that an entry is
// left from an earlier lap.
// ============================================================================

`default_nettype none

module ring_wr #(
    parameter int FIFO_BYTES = 2048,
    parameter int BURST_MAX  = 32,
    parameter int IDX_SHIFT  = 16,
    parameter int IXW        = 9          // index address bits: CHIP_AW + 1 - IDX_SHIFT
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,         // ring_ready; looked at only at sop
    input  wire               flush,      // strobe: forget the ring's contents, clear the index
    output reg                clr_busy,   // the index is being cleared
    input  wire               clear,      // strobe: zero ring_drops
    input  wire [31:0]        lim_jump,

    input  wire               prs_valid,  // push stream, DESIGN 4.1
    input  wire [7:0]         prs_data,
    input  wire               prs_sop,
    input  wire               prs_eop,
    input  wire [10:0]        prs_len,
    input  wire [31:0]        prs_off,
    output reg                ring_drop,
    output reg  [31:0]        ring_drop_off,
    output reg  [10:0]        ring_drop_len,
    output reg  [31:0]        ring_drops,

    output reg                c_req,      // client port of ring_arb
    output reg  [31:0]        c_off,
    output reg  [6:0]         c_len,
    input  wire               c_gnt,
    input  wire               c_done,
    output wire [7:0]         c_wdata,
    input  wire               c_wpop,

    output reg  [31:0]        wr_done_off,
    output reg  [31:0]        wr_head,    // one past the last offset granted the bus
    output reg                wr_any,     // at least one record written since reset or flush
    output reg  [31:0]        first_off,  // offset of the first of them
    output reg                first_vld,  // first_off still means something
    output wire               wr_empty,   // nothing held, nothing on the bus

    input  wire [3*IXW-1:0]   ix_addr,    // three index read ports: A, B, oldest_off
    output wire [3*31-1:0]    ix_data     // {valid, offset[31:2]}, one clock after ix_addr
);

    localparam int FAW = $clog2(FIFO_BYTES);
    localparam int BW  = 32 - IDX_SHIFT;

    localparam [2:0] D_IDLE  = 3'd0,
                     D_FETCH = 3'd1,
                     D_LOAD  = 3'd2,
                     D_CALC  = 3'd3,
                     D_REQ   = 3'd4;

    // ---- the FIFO ----------------------------------------------------------
    (* ram_style = "block" *) reg [7:0] mem [0:FIFO_BYTES-1];
    reg [FAW:0] wp, rp;
    reg [7:0]   q;

    // ---- descriptors: {hole, len[8:2], offset[31:2]} -------------------------
    (* ram_style = "distributed" *) reg [37:0] dmem [0:127];
    reg [6:0]  dwp, drp;
    reg [7:0]  dcnt;
    reg [37:0] dq;

    // ---- admission ---------------------------------------------------------
    reg        taking;                      // inside a record that was taken
    reg [31:0] exp_off;                     // end of the last record taken

    wire [FAW:0]  used = wp - rp;
    wire          fits = (32'(used) + 32'(prs_len)) <= FIFO_BYTES;
    wire          adm  = en && fits && (dcnt <= 8'd126);
    wire          sop  = prs_valid && prs_sop;
    wire          we   = prs_valid && (prs_sop ? adm : taking);

    wire          push_hole = sop && adm && (prs_off != exp_off);
    wire          push_rec  = prs_valid && !prs_sop && prs_eop && taking;
    wire          push      = push_hole || push_rec;
    wire [37:0]   push_word = push_hole ? {1'b1, 7'd1, exp_off[31:2]}
                                        : {1'b0, prs_len[8:2], prs_off[31:2]};

    // ---- drain -------------------------------------------------------------
    reg [2:0]  state;
    reg        d_hole;
    reg [31:0] d_off, d_start;
    reg [8:0]  d_rem;
    reg        hole_burst;                  // the burst on the bus writes zeros
    reg        pend;                        // a record's last burst is on the bus
    reg        p_hole;
    reg [31:0] p_start, p_end;

    wire        pop    = (state == D_REQ) && c_gnt && (d_rem == 9'(c_len));
    wire        commit = c_done && pend && !p_hole;

    wire [10:0] room = 11'd1024 - {1'b0, d_off[9:0]};
    wire [10:0] rem  = {2'b00, d_rem};
    wire [10:0] m1   = (rem < 11'(BURST_MAX)) ? rem : 11'(BURST_MAX);
    wire [10:0] m2   = (m1 < room) ? m1 : room;

    always @(posedge clk) begin
        if (we) mem[wp[FAW-1:0]] <= prs_data;
        q <= mem[rp[FAW-1:0]];
    end

    always @(posedge clk) begin
        if (push) dmem[dwp] <= push_word;
        dq <= dmem[drp];
    end

    assign c_wdata  = hole_burst ? 8'h00 : q;
    assign wr_empty = !taking && (dcnt == 8'd0) && (state == D_IDLE) && !pend;

    // ---- boundary index ----------------------------------------------------
    reg [BW-1:0]  last_blk;
    reg           last_vld;
    reg [IXW-1:0] clr_a;

    wire [BW-1:0]  p_blk = p_start[31:IDX_SHIFT];
    wire           ix_new = commit && (!last_vld || p_blk != last_blk);
    wire           ix_we  = clr_busy || ix_new;
    wire [IXW-1:0] ix_wa  = clr_busy ? clr_a : p_start[IDX_SHIFT +: IXW];
    wire [30:0]    ix_wd  = clr_busy ? 31'd0 : {1'b1, p_start[31:2]};

    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_ix
            ring_index #(.IXW(IXW)) u_ix (
                .clk(clk), .we(ix_we), .wa(ix_wa), .wd(ix_wd),
                .ra(ix_addr[g*IXW +: IXW]), .rd(ix_data[g*31 +: 31]));
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            wp            <= '0;
            rp            <= '0;
            dwp           <= 7'd0;
            drp           <= 7'd0;
            dcnt          <= 8'd0;
            taking        <= 1'b0;
            exp_off       <= 32'd0;
            ring_drop     <= 1'b0;
            ring_drop_off <= 32'd0;
            ring_drop_len <= 11'd0;
            ring_drops    <= 32'd0;
            state         <= D_IDLE;
            d_hole        <= 1'b0;
            d_off         <= 32'd0;
            d_start       <= 32'd0;
            d_rem         <= 9'd0;
            hole_burst    <= 1'b0;
            pend          <= 1'b0;
            p_hole        <= 1'b0;
            p_start       <= 32'd0;
            p_end         <= 32'd0;
            c_req         <= 1'b0;
            c_off         <= 32'd0;
            c_len         <= 7'd0;
            wr_done_off   <= 32'd0;
            wr_head       <= 32'd0;
            wr_any        <= 1'b0;
            first_off     <= 32'd0;
            first_vld     <= 1'b0;
            last_blk      <= '0;
            last_vld      <= 1'b0;
            clr_busy      <= 1'b1;
            clr_a         <= '0;
        end else begin
            // admission
            ring_drop <= 1'b0;
            if (we) wp <= wp + 1'b1;
            if (sop) begin
                taking <= adm;
                if (adm) begin
                    exp_off <= prs_off + 32'(prs_len);
                end else begin
                    ring_drop     <= 1'b1;
                    ring_drop_off <= prs_off;
                    ring_drop_len <= prs_len;
                    ring_drops    <= ring_drops + 32'd1;
                end
            end
            if (push_rec) taking <= 1'b0;
            if (clear) ring_drops <= 32'd0;

            if (push) dwp <= dwp + 7'd1;
            if (pop)  drp <= drp + 7'd1;
            dcnt <= dcnt + 8'(push) - 8'(pop);

            // drain
            if (c_wpop && !hole_burst) rp <= rp + 1'b1;

            case (state)
                D_IDLE:  if (dcnt != 8'd0) state <= D_FETCH;
                D_FETCH: state <= D_LOAD;
                D_LOAD: begin
                    d_hole  <= dq[37];
                    d_rem   <= {dq[36:30], 2'b00};
                    d_off   <= {dq[29:0], 2'b00};
                    d_start <= {dq[29:0], 2'b00};
                    state   <= D_CALC;
                end
                D_CALC: begin
                    c_off <= d_off;
                    c_len <= m2[6:0];
                    c_req <= 1'b1;
                    state <= D_REQ;
                end
                D_REQ: if (c_gnt) begin
                    c_req      <= 1'b0;
                    hole_burst <= d_hole;
                    wr_head    <= c_off + 32'(c_len);
                    d_off      <= d_off + 32'(c_len);
                    d_rem      <= d_rem - 9'(c_len);
                    if (pop) begin
                        pend    <= 1'b1;
                        p_hole  <= d_hole;
                        p_start <= d_start;
                        p_end   <= d_off + 32'(d_rem);
                        state   <= D_IDLE;
                    end else begin
                        state <= D_CALC;
                    end
                end
                default: state <= D_IDLE;
            endcase

            // commit
            if (wr_any && first_vld && (wr_head - first_off) > lim_jump) first_vld <= 1'b0;
            if (c_done && pend) begin
                pend <= 1'b0;
                if (!p_hole) begin
                    wr_done_off <= p_end;
                    wr_any      <= 1'b1;
                    if (!wr_any) begin
                        first_off <= p_start;
                        first_vld <= 1'b1;
                    end
                end
            end
            if (ix_new) begin
                last_blk <= p_blk;
                last_vld <= 1'b1;
            end

            // clearing the index
            if (clr_busy) begin
                clr_a <= clr_a + 1'b1;
                if (&clr_a) clr_busy <= 1'b0;
            end
            if (flush) begin
                wr_any    <= 1'b0;
                first_vld <= 1'b0;
                last_vld  <= 1'b0;
                clr_busy  <= 1'b1;
                clr_a     <= '0;
            end
        end
    end

    // synthesis translate_off
    // The push stream contract, checked in simulation only.
    reg        s_in  = 1'b0;
    integer    s_cnt = 0;
    always @(posedge clk) begin
        if (!rst_n) begin
            s_in = 1'b0;
        end else if (prs_valid) begin
            if (prs_sop) begin
                if (s_in) $fatal(1, "ring_wr: sop inside a record");
                if (prs_len[1:0] != 2'b00 || prs_off[1:0] != 2'b00)
                    $fatal(1, "ring_wr: length or offset is not a multiple of 4");
                s_in  = 1'b1;
                s_cnt = 0;
            end
            if (s_in) begin
                s_cnt = s_cnt + 1;
                if (prs_eop != (s_cnt == int'(prs_len)))
                    $fatal(1, "ring_wr: eop does not come at byte prs_len");
                if (prs_eop) s_in = 1'b0;
            end
        end
    end
    // synthesis translate_on

endmodule

// ----------------------------------------------------------------------------
// ring_index -- one copy of the boundary index: one write and one read port.
// ----------------------------------------------------------------------------
module ring_index #(
    parameter int IXW = 9
) (
    input  wire           clk,
    input  wire           we,
    input  wire [IXW-1:0] wa,
    input  wire [30:0]    wd,
    input  wire [IXW-1:0] ra,
    output reg  [30:0]    rd
);

    (* ram_style = "block" *) reg [30:0] mem [0:(1<<IXW)-1];

    always @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rd <= mem[ra];
    end

endmodule

`default_nettype wire
