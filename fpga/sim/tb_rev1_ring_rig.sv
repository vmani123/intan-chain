// ============================================================================
// tb_rev1_ring_rig.sv -- the PSRAM ring on the engine and two chip models.
// ----------------------------------------------------------------------------
// ring_rig is ring_top, psram_qpi, the board's pad flip-flops and two models,
// with a record generator, two consumers, a set of monitors that are always on
// and the files that tools/rev1/check_ring.py judges. The benches drive it
// through its tasks. There is no top module here.
//
//   hold      keeps the engine from seeing the ring's request: the ring only
//             sees a late grant, and the write FIFO fills.
//   STUCK1    while chip select 1 is low the core sees data line 2 as 0.
//
// Files, under +outdir, prefix <TB>_<NAME>:
//   .in every byte pushed, .a and .b every byte given out, .ev the events.
// The .ev lines are those of docs/rev1/briefs/M4.md 5.1, with two additions:
// CFG ends with the number of bytes in .in, and CLEAR marks a counter clear.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module ring_rig #(
    // No range on these two: Icarus 12 loses the text of a string given to a
    // parameter that has one, and the files then get no name.
    parameter            TB        = "tb_rev1_ring",
    parameter            NAME      = "two",
    parameter int        CHIP_AW   = 12,
    parameter int        IDX_SHIFT = 9,
    parameter int        GUARD     = 256,
    parameter bit        PRESENT0  = 1'b1,
    parameter bit        PRESENT1  = 1'b1,
    parameter [7:0]      ID0_0     = 8'h9D,
    parameter [7:0]      ID0_1     = 8'h9D,
    parameter int        MEM_AW_0  = 12,
    parameter int        MEM_AW_1  = 12,
    parameter bit        STUCK1    = 1'b0,
    parameter int        SEED      = 1
) (
    input wire clk_in
);

    // A rig that has finished is stopped, so that it costs no simulation time.
    reg  stopped_clock = 1'b0;
    wire clk = clk_in && !stopped_clock;

    localparam int NREC = 8192;

    // ---- the ring's inputs ---------------------------------------------------
    reg         rst_n = 1'b0;
    reg         stopped = 1'b0, chips_ovr_en = 1'b0, clear = 1'b0;
    reg  [1:0]  chips_ovr = 2'b00;
    reg         hold = 1'b0, fast = 1'b0;
    reg         prs_valid = 1'b0, prs_sop = 1'b0, prs_eop = 1'b0;
    reg  [7:0]  prs_data = 8'd0;
    reg  [10:0] prs_len = 11'd0;
    reg  [31:0] prs_off = 32'd0;
    reg         start_a = 1'b0, start_b = 1'b0, stop_a = 1'b0, stop_b = 1'b0;
    reg         follow_a = 1'b0, follow_b = 1'b0;
    reg  [31:0] from_a = 32'd0, from_b = 32'd0, to_a = 32'd0, to_b = 32'd0;
    reg         ready_a = 1'b0, ready_b = 1'b0;

    // ---- outputs -------------------------------------------------------------
    wire        ring_drop;
    wire [31:0] ring_drop_off;
    wire [10:0] ring_drop_len;
    wire        busy_a, done_a, skip_a, valid_a, sop_a, eop_a;
    wire        busy_b, done_b, skip_b, valid_b, sop_b, eop_b;
    wire [31:0] cur_a, sfrom_a, sto_a, lost_a, cur_b, sfrom_b, sto_b, lost_b;
    wire [7:0]  data_a, data_b;
    wire [10:0] len_a, len_b;
    wire        ring_tested, ring_ready, ring_half;
    wire [1:0]  ring_chips, ring_test_fail;
    wire [4:0]  ring_bytes_log2;
    wire [31:0] wr_done_off, oldest_off, ring_drops;

    wire               b_req, b_we, b_chip, b_gnt, b_wpop, b_rvalid, b_done;
    wire [CHIP_AW-1:0] b_addr;
    wire [6:0]         b_len;
    wire [7:0]         b_wdata, b_rdata;
    wire               init_done, sclk, dq_oe;
    wire [1:0]         chip_ok, cs_n;
    wire [47:0]        chip_id;
    wire [3:0]         dq_out;
    reg  [3:0]         dq_in;

    ring_top #(.CHIP_AW(CHIP_AW), .IDX_SHIFT(IDX_SHIFT), .GUARD(GUARD)) u_ring (
        .clk(clk), .rst_n(rst_n), .stopped(stopped), .chips_ovr_en(chips_ovr_en),
        .chips_ovr(chips_ovr), .clear(clear),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off), .ring_drop(ring_drop),
        .ring_drop_off(ring_drop_off), .ring_drop_len(ring_drop_len),
        .rda_start(start_a), .rda_from(from_a), .rda_to(to_a), .rda_follow(follow_a),
        .rda_stop(stop_a), .rda_busy(busy_a), .rda_done(done_a), .rda_cur(cur_a),
        .rda_skip(skip_a), .rda_skip_from(sfrom_a), .rda_skip_to(sto_a), .rda_lost(lost_a),
        .rda_valid(valid_a), .rda_ready(ready_a), .rda_data(data_a), .rda_sop(sop_a),
        .rda_eop(eop_a), .rda_len(len_a),
        .rdb_start(start_b), .rdb_from(from_b), .rdb_to(to_b), .rdb_follow(follow_b),
        .rdb_stop(stop_b), .rdb_busy(busy_b), .rdb_done(done_b), .rdb_cur(cur_b),
        .rdb_skip(skip_b), .rdb_skip_from(sfrom_b), .rdb_skip_to(sto_b), .rdb_lost(lost_b),
        .rdb_valid(valid_b), .rdb_ready(ready_b), .rdb_data(data_b), .rdb_sop(sop_b),
        .rdb_eop(eop_b), .rdb_len(len_b),
        .ring_tested(ring_tested), .ring_ready(ring_ready), .ring_chips(ring_chips),
        .ring_half(ring_half), .ring_test_fail(ring_test_fail),
        .ring_bytes_log2(ring_bytes_log2), .wr_done_off(wr_done_off),
        .oldest_off(oldest_off), .ring_drops(ring_drops),
        .init_done(init_done), .chip_ok(chip_ok), .chip_id(chip_id),
        .b_req(b_req), .b_we(b_we), .b_chip(b_chip), .b_addr(b_addr), .b_len(b_len),
        .b_gnt(b_gnt), .b_wdata(b_wdata), .b_wpop(b_wpop), .b_rdata(b_rdata),
        .b_rvalid(b_rvalid), .b_done(b_done));

    psram_qpi #(.CHIP_AW(CHIP_AW), .WAIT_PU_CLKS(2000), .WAIT_RST_CLKS(500)) u_qpi (
        .clk(clk), .rst_n(rst_n), .fast(fast), .rd_phase(4'd3),
        .init_done(init_done), .chip_ok(chip_ok), .chip_id(chip_id),
        .req(b_req && !hold), .we(b_we), .chip(b_chip), .addr(b_addr), .len(b_len),
        .gnt(b_gnt), .wdata(b_wdata), .wpop(b_wpop), .rdata(b_rdata), .rvalid(b_rvalid),
        .done(b_done),
        .sclk(sclk), .cs_n(cs_n), .dq_out(dq_out), .dq_oe(dq_oe), .dq_in(dq_in));

    // ---- pads and board ------------------------------------------------------
    reg       p_sclk, p_dq_oe;
    reg [1:0] p_cs_n;
    reg [3:0] p_dq_out;
    wire [3:0] dq;
    assign dq = p_dq_oe ? p_dq_out : 4'bz;
    pullup (dq[0]); pullup (dq[1]); pullup (dq[2]); pullup (dq[3]);

    reg [3:0] dq_d;
    always @(dq) dq_d <= dq;

    always @(posedge clk) begin
        if (!rst_n) begin
            p_sclk <= 1'b0; p_cs_n <= 2'b11; p_dq_out <= 4'h0; p_dq_oe <= 1'b0;
            dq_in  <= 4'h0;
        end else begin
            p_sclk <= sclk; p_cs_n <= cs_n; p_dq_out <= dq_out; p_dq_oe <= dq_oe;
            dq_in  <= (STUCK1 && !p_cs_n[1]) ? {dq_d[3], 1'b0, dq_d[1:0]} : dq_d;
        end
    end

    psram_model #(.MEM_AW(MEM_AW_0), .PRESENT(PRESENT0), .ID0(ID0_0),
                  .ID2(ID0_0 == 8'h0D ? 8'h40 : 8'h80), .T_PU_NS(15000.0))
        u_m0 (.ce_n(p_cs_n[0]), .clk(p_sclk), .sio(dq), .other_ce_n(p_cs_n[1]));
    psram_model #(.MEM_AW(MEM_AW_1), .PRESENT(PRESENT1), .ID0(ID0_1),
                  .ID2(ID0_1 == 8'h0D ? 8'h40 : 8'h80), .T_PU_NS(15000.0))
        u_m1 (.ce_n(p_cs_n[1]), .clk(p_sclk), .sio(dq), .other_ce_n(p_cs_n[0]));

    // ---- checks --------------------------------------------------------------
    integer checks = 0;
    integer errors = 0;

    task chk(input bit cond, input [8*32-1:0] name);
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL: %m: %0s (at %0.1f ns)", name, $realtime);
            end
        end
    endtask

    // ---- files ---------------------------------------------------------------
    integer fin, fa, fb, fe;
    reg [8*256-1:0] outdir, path;

    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        $sformat(path, "%0s/%0s_%0s.in", outdir, TB, NAME); fin = $fopen(path, "wb");
        $sformat(path, "%0s/%0s_%0s.a",  outdir, TB, NAME); fa  = $fopen(path, "wb");
        $sformat(path, "%0s/%0s_%0s.b",  outdir, TB, NAME); fb  = $fopen(path, "wb");
        $sformat(path, "%0s/%0s_%0s.ev", outdir, TB, NAME); fe  = $fopen(path, "w");
        if (fin == 0 || fa == 0 || fb == 0 || fe == 0) $fatal(1, "cannot open the files");
    end

    // ---- record generator ------------------------------------------------------
    integer seed_g = SEED + 11;        // types, gaps
    integer seed_p = SEED + 23;        // payload bytes
    integer seed_c = SEED + 37;        // consumers

    reg [31:0] off0 = 32'd0;
    reg [31:0] off_next = 32'd0;
    integer    seq [0:4];
    reg [7:0]  rec [0:299];

    reg [31:0] r_off [0:NREC-1];
    integer    r_len [0:NREC-1];
    reg        r_acc [0:NREC-1];
    integer    nrec = 0;               // records of this session

    function [31:0] crc_byte(input [31:0] c, input [7:0] d);
        reg [31:0] x;
        integer    i;
        begin
            x = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1)
                x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1);
            crc_byte = x;
        end
    endfunction

    task idle_stream;
        begin
            prs_valid = 1'b0;
            prs_sop   = 1'b0;
            prs_eop   = 1'b0;
            prs_data  = $random(seed_g);
            prs_len   = $random(seed_g);
            prs_off   = $random(seed_g);
        end
    endtask

    // One record. gap is the longest random pause between bytes, in clocks.
    task push(input [7:0] rtype, input integer plen, input integer gap);
        integer    i, L, cls, g;
        reg [31:0] c, sq, tcap;
        reg [15:0] nch;
        reg [7:0]  flags;
        begin
            L     = 28 + ((plen + 3) / 4) * 4;
            nch   = (rtype == 8'd3) ? ({$random(seed_g)} % 2) : 16'd128;
            flags = {$random(seed_g)} % 8;
            tcap  = $random(seed_g);
            cls   = (rtype == 8'd0 || rtype == 8'd2) ? 0 :
                    (rtype == 8'd3) ? (1 + nch[0]) : (rtype == 8'd4) ? 3 : 4;
            sq    = seq[cls];
            seq[cls] = seq[cls] + 1;
            rec[0] = 8'h5A; rec[1] = 8'hA5; rec[2] = rtype; rec[3] = flags;
            for (i = 0; i < 4; i = i + 1) begin
                rec[4 + i]  = sq   >> (8*i);
                rec[8 + i]  = tcap >> (8*i);
                rec[12 + i] = 8'h00;
                rec[20 + i] = off_next >> (8*i);
            end
            rec[16] = nch[7:0];  rec[17] = nch[15:8];
            rec[18] = plen[7:0]; rec[19] = plen[15:8];
            for (i = 24; i < L - 4; i = i + 1)
                rec[i] = (i < 24 + plen) ? $random(seed_p) : 8'h00;
            c = 32'hFFFF_FFFF;
            for (i = 0; i < L - 4; i = i + 1) c = crc_byte(c, rec[i]);
            c = ~c;
            for (i = 0; i < 4; i = i + 1) rec[L - 4 + i] = c >> (8*i);

            r_off[nrec % NREC] = off_next;
            r_len[nrec % NREC] = L;
            r_acc[nrec % NREC] = 1'b0;
            nrec = nrec + 1;

            @(negedge clk);
            for (i = 0; i < L; i = i + 1) begin
                if (gap > 0) begin
                    g = {$random(seed_g)} % (gap + 1);
                    while (g > 0) begin
                        prs_valid = 1'b0;
                        prs_data  = $random(seed_g);
                        if (i == 0) idle_stream;
                        @(negedge clk);
                        g = g - 1;
                    end
                end
                prs_valid = 1'b1;
                prs_data  = rec[i];
                prs_sop   = (i == 0);
                prs_eop   = (i == L - 1);
                prs_len   = L;
                prs_off   = off_next;
                @(negedge clk);
            end
            idle_stream;
            off_next = off_next + L;
        end
    endtask

    function [7:0] type_of(input integer n);
        case (n)
            0:       type_of = 8'd0;
            1:       type_of = 8'd2;
            2:       type_of = 8'd3;
            3:       type_of = 8'd4;
            default: type_of = 8'd5;
        endcase
    endfunction

    task push_rand(input integer pmax, input integer gap);
        integer t, p;
        begin
            t = {$random(seed_g)} % 5;
            p = {$random(seed_g)} % (pmax + 1);
            push(type_of(t), p, gap);
        end
    endtask

    // bytes the write FIFO holds, counted from outside
    integer held = 0;

    // wait until a record of L bytes is sure to be taken
    task wait_room(input integer L);
        begin
            while (held + L > 2048) @(negedge clk);
        end
    endtask

    // ---- consumers ---------------------------------------------------------------
    integer ready_pa = 8, ready_pb = 8;       // chance of ready, in eighths
    reg     low_a = 1'b0, low_b = 1'b0;       // hold ready low

    always @(negedge clk) begin
        ready_a <= !low_a && (({$random(seed_c)} % 8) < ready_pa);
        ready_b <= !low_b && (({$random(seed_c)} % 8) < ready_pb);
    end

    // ---- monitors and logging --------------------------------------------------------
    integer v_req = 0, v_page = 0, v_done = 0, v_prio = 0, v_stream = 0,
            v_drop = 0, v_head = 0, v_order = 0, v_commit = 0, v_oldest = 0;
    integer old_cnt = 0;               // clocks oldest_off has been in the guard

    integer n_in = 0, n_a = 0, n_b = 0;
    integer n_drop = 0, n_skip_a = 0, n_skip_b = 0, n_out_a = 0, n_out_b = 0;
    integer max_addr0 = 0;

    integer cov_drop = 0, cov_hole = 0, cov_age = 0, cov_torn = 0, cov_both = 0;
    integer cov_lim = 0;               // refused by the descriptor limit alone
    integer cov_stop [0:15];
    integer ci;
    initial for (ci = 0; ci < 16; ci = ci + 1) cov_stop[ci] = 0;

    reg         ready_q = 0, req_q = 0, gnt_q = 0, open_q = 0, bdone_q = 0;
    reg         b_we_q = 0, b_chip_q = 0, any_q = 0;
    reg [CHIP_AW-1:0] b_addr_q = 0;
    reg [6:0]   b_len_q = 0;
    reg [2:0]   creq_q = 0;
    reg         head_chk = 0;
    reg [31:0]  head_want = 0, done_off_q = 0, oldest_q = 0, acc_end = 0;
    integer     any_cnt = 0;
    reg         sop_q = 0, sop_en = 0, sop_full = 0;
    integer     sop_held = 0, sop_len = 0;
    reg [31:0]  sop_off = 0;
    integer     sop_idx = 0;
    reg         sv_a = 0, sr_a = 0, sv_b = 0, sr_b = 0;
    reg [20:0]  sd_a = 0, sd_b = 0;
    integer     ix_a = 0, ix_b = 0, il_a = 0, il_b = 0;
    reg [3:0]   st_a_q = 0, st_b_q = 0;

    task say(input [8*16-1:0] what, input integer count);
        begin
            if (count < 5) $display("MONITOR %m %0s (at %0.1f ns)", what, $realtime);
        end
    endtask

    task stream_byte(input bit sop, input bit eop, input [10:0] len,
                     inout integer ix, inout integer il);
        begin
            if (ix == 0) begin
                if (!sop) begin say("m_stream sop", v_stream); v_stream = v_stream + 1; end
                il = len;
            end else if (sop || len != il) begin
                say("m_stream sop/len", v_stream); v_stream = v_stream + 1;
            end
            if (eop !== (ix == il - 1)) begin
                say("m_stream eop", v_stream); v_stream = v_stream + 1;
            end
            ix = eop ? 0 : ix + 1;
        end
    endtask

    wire [2:0]  c_gnt = u_ring.u_arb.c_gnt;
    wire [95:0] c_off = u_ring.u_arb.c_off;
    wire [20:0] c_len = u_ring.u_arb.c_len;
    wire [3:0]  st_a  = u_ring.u_rda.state;
    wire [3:0]  st_b  = u_ring.u_rdb.state;
    wire        wr_pop = b_wpop && !u_ring.testing && !u_ring.u_wr.hole_burst;

    always @(posedge clk) begin : monitor
        reg [31:0] end_off;
        integer    k;
        if (!rst_n) begin
            ready_q = 0; req_q = 0; gnt_q = 0; open_q = 0; bdone_q = 0; any_q = 0;
            head_chk = 0; sop_q = 0; held = 0; any_cnt = 0; acc_end = 0;
            done_off_q = 0; sv_a = 0; sv_b = 0; ix_a = 0; ix_b = 0; creq_q = 0;
            st_a_q = 0; st_b_q = 0; old_cnt = 0;
        end else begin
            // a new filling
            if (ring_ready && !ready_q)
                $fwrite(fe, "CFG %0h %0h %0d %0h %0h\n", 32'd1 << ring_bytes_log2, GUARD,
                        IDX_SHIFT, off0, n_in);
            ready_q = ring_ready;

            // the admission decision of the last clock's sop
            if (sop_q) begin
                // A drop needs a reason: ring not ready, no FIFO space, or
                // the descriptor list at its limit. With none, it is taken.
                if (ring_drop) begin
                    if (sop_en && sop_held + sop_len <= 2048) begin
                        if (sop_full) cov_lim = cov_lim + 1;
                        else begin say("m_drop", v_drop); v_drop = v_drop + 1; end
                    end
                    if (ring_drop_off !== sop_off || ring_drop_len != sop_len) begin
                        say("m_drop fields", v_drop); v_drop = v_drop + 1;
                    end
                end else begin
                    if (!(sop_en && sop_held + sop_len <= 2048) || sop_full) begin
                        say("m_drop missing", v_drop); v_drop = v_drop + 1;
                    end
                    held    = held + sop_len;
                    acc_end = sop_off + sop_len;
                    r_acc[sop_idx] = 1'b1;
                end
            end else if (ring_drop) begin
                say("m_drop stray", v_drop); v_drop = v_drop + 1;
            end
            sop_q = 0;

            if (prs_valid) begin
                $fwrite(fin, "%c", prs_data);
                n_in = n_in + 1;
                if (prs_sop) begin
                    sop_q    = 1;
                    sop_en   = ring_ready;
                    sop_held = held;
                    sop_full = u_ring.u_wr.dcnt > 8'd126;
                    sop_len  = prs_len;
                    sop_off  = prs_off;
                    sop_idx  = (nrec - 1) % NREC;
                end
            end
            if (wr_pop) held = held - 1;

            if (ring_drop) begin
                $fwrite(fe, "DROP %0h %0h\n", ring_drop_off, ring_drop_len);
                n_drop = n_drop + 1;
                cov_drop = cov_drop + 1;
            end

            // readers. DONE comes first: a start may share its clock.
            if (done_a) $fwrite(fe, "DONE a %0h %0h %0h\n", cur_a, lost_a, n_a);
            if (done_b) $fwrite(fe, "DONE b %0h %0h %0h\n", cur_b, lost_b, n_b);
            if (start_a && !busy_a && !stop_a)
                $fwrite(fe, "START a %0h %0h %0h %0h\n", from_a, to_a, follow_a, n_a);
            if (start_b && !busy_b && !stop_b)
                $fwrite(fe, "START b %0h %0h %0h %0h\n", from_b, to_b, follow_b, n_b);
            if (skip_a) begin
                $fwrite(fe, "SKIP a %0h %0h %0h %0h\n", sfrom_a, sto_a,
                        u_ring.u_wr.wr_head, wr_done_off);
                n_skip_a = n_skip_a + 1;
                if (u_ring.u_wr.wr_head - sfrom_a > u_ring.lim_jump) cov_age = cov_age + 1;
            end
            if (skip_b) begin
                $fwrite(fe, "SKIP b %0h %0h %0h %0h\n", sfrom_b, sto_b,
                        u_ring.u_wr.wr_head, wr_done_off);
                n_skip_b = n_skip_b + 1;
                if (u_ring.u_wr.wr_head - sfrom_b > u_ring.lim_jump) cov_age = cov_age + 1;
            end

            // m_stream, and the bytes given out
            if (sv_a && !sr_a && (!valid_a || {data_a, sop_a, eop_a, len_a} !== sd_a)) begin
                say("m_stream held a", v_stream); v_stream = v_stream + 1;
            end
            if (sv_b && !sr_b && (!valid_b || {data_b, sop_b, eop_b, len_b} !== sd_b)) begin
                say("m_stream held b", v_stream); v_stream = v_stream + 1;
            end
            sv_a = valid_a; sr_a = ready_a; sd_a = {data_a, sop_a, eop_a, len_a};
            sv_b = valid_b; sr_b = ready_b; sd_b = {data_b, sop_b, eop_b, len_b};
            if (valid_a && ready_a) begin
                $fwrite(fa, "%c", data_a);
                n_a = n_a + 1;
                if (eop_a) n_out_a = n_out_a + 1;
                stream_byte(sop_a, eop_a, len_a, ix_a, il_a);
            end
            if (valid_b && ready_b) begin
                $fwrite(fb, "%c", data_b);
                n_b = n_b + 1;
                if (eop_b) n_out_b = n_out_b + 1;
                stream_byte(sop_b, eop_b, len_b, ix_b, il_b);
            end

            if (clear)  $fwrite(fe, "CLEAR\n");

            // coverage
            if (stop_a && busy_a) cov_stop[st_a] = cov_stop[st_a] + 1;
            if (stop_b && busy_b) cov_stop[st_b] = cov_stop[st_b] + 1;
            if (st_a_q == 4'd4 && st_a == 4'd6) cov_torn = cov_torn + 1;
            if (st_b_q == 4'd4 && st_b == 4'd6) cov_torn = cov_torn + 1;
            st_a_q = st_a; st_b_q = st_b;
            if (busy_a && busy_b) cov_both = cov_both + 1;
            if (c_gnt[0] && u_ring.u_wr.d_hole) cov_hole = cov_hole + 1;

            // m_req
            if (b_req && !init_done) begin say("m_req early", v_req); v_req = v_req + 1; end
            if (req_q && !gnt_q && (!b_req || b_we !== b_we_q || b_chip !== b_chip_q ||
                                    b_addr !== b_addr_q || b_len !== b_len_q)) begin
                say("m_req moved", v_req); v_req = v_req + 1;
            end
            if (open_q && b_req) begin say("m_req held", v_req); v_req = v_req + 1; end
            if (b_done) open_q = 0;
            if (b_gnt)  open_q = 1;

            // m_prio: the choice was made from the requests of the clock before
            if (b_req && !req_q && !u_ring.testing) begin
                if ((creq_q & ((3'b001 << u_ring.u_arb.own) - 3'b001)) != 3'b000) begin
                    say("m_prio", v_prio); v_prio = v_prio + 1;
                end
            end
            creq_q = u_ring.u_arb.c_req;
            req_q = b_req; gnt_q = b_gnt; b_we_q = b_we; b_chip_q = b_chip;
            b_addr_q = b_addr; b_len_q = b_len;

            // m_page
            if (b_gnt) begin
                if (32'(b_addr[9:0]) + 32'(b_len) > 1024 || b_len < 1 || b_len > 32 ||
                    !chip_ok[b_chip] || (ring_half && !u_ring.testing && b_addr[CHIP_AW-1])) begin
                    say("m_page", v_page); v_page = v_page + 1;
                end
                if (!b_chip && b_addr > max_addr0) max_addr0 = b_addr;
            end

            // m_done: a reader never reads at or past wr_done_off
            for (k = 1; k < 3; k = k + 1) if (c_gnt[k]) begin
                end_off = c_off[k*32 +: 32] + c_len[k*7 +: 7] - wr_done_off;
                if ($signed(end_off) > 0) begin say("m_done", v_done); v_done = v_done + 1; end
            end

            // m_head
            if (head_chk && u_ring.u_wr.wr_head !== head_want) begin
                say("m_head", v_head); v_head = v_head + 1;
            end
            head_chk  = c_gnt[0];
            head_want = c_off[0 +: 32] + c_len[0 +: 7];

            // m_commit: wr_done_off moves only when a write burst has ended
            if (wr_done_off !== done_off_q && !bdone_q) begin
                say("m_commit", v_commit); v_commit = v_commit + 1;
            end
            bdone_q = b_done && b_we;

            // m_order
            if (!u_ring.wr_any) any_cnt = 0;
            else any_cnt = any_cnt + 1;
            if (any_cnt > 4) begin
                if ($signed(wr_done_off - done_off_q) < 0 ||
                    $signed(oldest_off - oldest_q) < 0 ||
                    $signed(wr_done_off - acc_end) > 0 ||
                    $signed(wr_done_off - oldest_off) < 0) begin
                    say("m_order", v_order); v_order = v_order + 1;
                end
            end
            done_off_q = wr_done_off;
            oldest_q   = oldest_off;

            // m_oldest: oldest_off does not stay inside the guard. The tracker's
            // search is allowed 300 clocks. With nothing newer than oldest_off
            // to give (a long hole), it cannot move.
            if (ring_ready && u_ring.wr_any && oldest_off !== wr_done_off &&
                u_ring.u_wr.wr_head - oldest_off > (32'd1 << ring_bytes_log2) - GUARD)
                old_cnt = old_cnt + 1;
            else
                old_cnt = 0;
            if (old_cnt == 300) begin say("m_oldest", v_oldest); v_oldest = v_oldest + 1; end
        end
    end

    // ---- control -------------------------------------------------------------------
    // The reader tasks are automatic: both readers are driven at the same time.
    integer k5;

    // Reset (not the models) and start a session at offset first.
    task start_up(input [31:0] first);
        begin
            @(negedge clk);
            rst_n = 1'b0;
            idle_stream;
            repeat (5) @(negedge clk);
            off0 = first;
            off_next = first;
            nrec = 0;
            for (k5 = 0; k5 < 5; k5 = k5 + 1) seq[k5] = 0;
            $fwrite(fe, "RESET %0h %0h\n", n_in, first);
            rst_n = 1'b1;
        end
    endtask

    task wait_ready;
        begin
            while (ring_ready !== 1'b1) @(negedge clk);
        end
    endtask

    // until the writer holds nothing and the bus is free
    task drain;
        integer n;
        begin
            n = 0;
            while (n < 20) begin
                @(negedge clk);
                if (u_ring.u_wr.wr_empty && !u_ring.u_wr.c_req) n = n + 1;
                else n = 0;
            end
        end
    endtask

    task automatic rd_start(input bit r, input [31:0] from, input [31:0] to, input bit follow);
        begin
            @(negedge clk);
            if (!r) begin from_a = from; to_a = to; follow_a = follow; start_a = 1'b1; end
            else    begin from_b = from; to_b = to; follow_b = follow; start_b = 1'b1; end
            @(negedge clk);
            if (!r) begin start_a = 1'b0; from_a = ~from; to_a = ~to; follow_a = !follow; end
            else    begin start_b = 1'b0; from_b = ~from; to_b = ~to; follow_b = !follow; end
        end
    endtask

    task automatic rd_stop(input bit r);
        begin
            @(negedge clk);
            if (!r) stop_a = 1'b1; else stop_b = 1'b1;
            @(negedge clk);
            if (!r) stop_a = 1'b0; else stop_b = 1'b0;
        end
    endtask

    task automatic rd_wait(input bit r);
        begin
            while ((!r ? busy_a : busy_b) !== 1'b0) @(negedge clk);
            @(negedge clk);
        end
    endtask

    task automatic rd_end(input bit r);
        begin
            if (!r ? busy_a : busy_b) begin
                rd_stop(r);
                rd_wait(r);
            end
        end
    endtask

    // until the writer is empty and the named readers have nothing left to do
    task wait_caught(input [1:0] which);
        integer n;
        begin
            n = 0;
            while (n < 20) begin
                @(negedge clk);
                if (u_ring.u_wr.wr_empty &&
                    (!which[0] || (cur_a == wr_done_off && (st_a == 4'd1 || st_a == 4'd2))) &&
                    (!which[1] || (cur_b == wr_done_off && (st_b == 4'd1 || st_b == 4'd2))))
                    n = n + 1;
                else
                    n = 0;
            end
        end
    endtask

    // The oldest taken record whose distance behind wr_head is at most lim.
    function [31:0] oldest_within(input [31:0] lim);
        integer    i;
        reg [31:0] best;
        reg        stop_here;
        begin
            best = wr_done_off;
            stop_here = 0;
            for (i = nrec - 1; i >= 0 && i > nrec - NREC && !stop_here; i = i - 1)
                if (r_acc[i % NREC]) begin
                    if (u_ring.u_wr.wr_head - r_off[i % NREC] <= lim) best = r_off[i % NREC];
                    else stop_here = 1;
                end
            oldest_within = best;
        end
    endfunction

    // ---- the end ----------------------------------------------------------------
    task finish_rig;
        begin
            hold = 1'b0;
            low_a = 1'b0; low_b = 1'b0;
            ready_pa = 8; ready_pb = 8;
            if (ring_ready) drain;
            rd_end(0);
            rd_end(1);
            repeat (20) @(negedge clk);
            $fwrite(fe, "END %0h %0h %0h\n", ring_drops, wr_done_off, oldest_off);
            $fclose(fin); $fclose(fa); $fclose(fb); $fclose(fe);
            chk(v_req == 0, "m_req");
            chk(v_page == 0, "m_page");
            chk(v_done == 0, "m_done");
            chk(v_prio == 0, "m_prio");
            chk(v_stream == 0, "m_stream");
            chk(v_drop == 0, "m_drop");
            chk(v_head == 0, "m_head");
            chk(v_order == 0, "m_order");
            chk(v_commit == 0, "m_commit");
            chk(v_oldest == 0, "m_oldest");
            chk(u_m0.err_total() == 0 && u_m1.err_total() == 0, "m_model");
            @(negedge clk);
            stopped_clock = 1'b1;
        end
    endtask

    // ---- common directed cases -------------------------------------------------
    reg [63:0] pat0, pat1;
    integer    i9, w0, w1, sk_a, out_a, out_b, drops0;
    reg [31:0] wstart, first_rec, lost0, lost1;

    // c_cfg and c_early. A rig with no chip in use only has to drop.
    task c_cfg_early(input [1:0] chips, input bit half, input [4:0] log2,
                     input [1:0] fail);
        begin
            start_up(32'd0);
            for (i9 = 0; i9 < 3; i9 = i9 + 1) push(8'd4, 4, 0);
            while (ring_tested !== 1'b1) @(negedge clk);
            repeat (600) @(negedge clk);       // the index is cleared
            chk(ring_ready === (chips != 2'b00), "c_cfg ready");
            chk(ring_chips === chips && ring_half === half, "c_cfg chips and half");
            chk(ring_bytes_log2 === log2 && ring_test_fail === fail, "c_cfg log2 and fail");
            for (i9 = 0; i9 < 8; i9 = i9 + 1) begin
                pat0[63 - 8*i9 -: 8] = u_m0.mem[i9];
                pat1[63 - 8*i9 -: 8] = u_m1.mem[i9];
            end
            chk((!PRESENT0 || pat0 === 64'hA55A3CC30FF09669) &&
                (!PRESENT1 || pat1 === 64'hA55A3CC30FF09669), "c_cfg pattern at address 0");
            chk(ring_drops == 3, "c_early three drops");
            if (chips == 2'b00) begin
                for (i9 = 0; i9 < 5; i9 = i9 + 1) push_rand(64, 0);
                repeat (20) @(negedge clk);
                chk(ring_drops == 8 && wr_done_off == 0 && oldest_off == 0, "none drops all");
            end else begin
                first_rec = off_next;
                for (i9 = 0; i9 < 3; i9 = i9 + 1) push_rand(64, 2);
                drain;
                sk_a = n_skip_a; out_a = n_out_a;
                rd_start(0, 32'd0, wr_done_off, 1'b0);
                rd_wait(0);
                chk(n_skip_a == sk_a + 1 && lost_a == first_rec, "c_early skip to first_off");
                chk(n_out_a == out_a + 3 && cur_a == off_next, "c_early three records");
            end
        end
    endtask

    // c_wrap: four laps with both readers following.
    task c_wrap(input [31:0] laps);
        integer n, total;
        begin
            drain;
            wstart = off_next;
            lost0 = lost_a; lost1 = lost_b;
            drops0 = ring_drops;
            w0 = u_m0.n_writes; w1 = u_m1.n_writes;
            out_a = n_out_a; out_b = n_out_b;
            rd_start(0, wstart, 32'd0, 1'b1);
            rd_start(1, wstart, 32'd0, 1'b1);
            total = laps << ring_bytes_log2;
            n = 0;
            while (off_next - wstart < total) begin
                push_rand(256, 1);
                n = n + 1;
                if (({$random(seed_g)} % 2) == 0) begin
                    push_rand(256, 0);
                    n = n + 1;
                end
                wait_caught(2'b11);
            end
            chk(ring_drops == drops0, "c_wrap no drop");
            chk(lost_a == lost0 && lost_b == lost1, "c_wrap no loss");
            chk(n_out_a == out_a + n && n_out_b == out_b + n, "c_wrap all records out");
            chk(ring_chips != 2'b11 || (u_m0.n_writes > w0 && u_m1.n_writes > w1),
                "c_wrap both chips");
            rd_end(0);
            rd_end(1);
        end
    endtask

    // ---- random traffic ----------------------------------------------------------
    integer seed_r = SEED + 41;        // the writer's choices
    reg     writing = 1'b0;

    task random_writer(input [31:0] laps);
        reg [31:0] from, total;
        integer    flood, held_for;
        begin
            from = off_next;
            total = laps << ring_bytes_log2;
            flood = 0;
            while (off_next - from < total) begin
                if (({$random(seed_r)} % 50) == 0) fast = $random(seed_r);
                if (!hold && ({$random(seed_r)} % 60) == 0) begin
                    // the engine does not see the writer for a while
                    hold = 1'b1;
                    held_for = 100 + {$random(seed_r)} % 20000;
                    fork
                        begin
                            repeat (held_for) @(negedge clk);
                            hold = 1'b0;
                        end
                    join_none
                end
                if (({$random(seed_r)} % 40) == 0) flood = 5 + {$random(seed_r)} % 40;
                push_rand(256, (({$random(seed_r)} % 8) == 0) ? 3 : 0);
                if (flood > 0) begin
                    flood = flood - 1;
                    if (!hold) wait_room(284);
                end else begin
                    repeat ({$random(seed_r)} % 5000) @(negedge clk);
                end
                if (hold) repeat ({$random(seed_r)} % 600) @(negedge clk);
            end
        end
    endtask

    integer seed_a = SEED + 43, seed_b = SEED + 47;

    function integer rnd(input bit r, input integer n);
        if (!r) rnd = {$random(seed_a)} % n;
        else    rnd = {$random(seed_b)} % n;
    endfunction

    // a taken record among the last few, or the head
    function [31:0] recent(input integer back);
        integer i, left;
        begin
            recent = wr_done_off;
            left = back;
            for (i = nrec - 1; i >= 0 && i > nrec - 200 && left >= 0; i = i - 1)
                if (r_acc[i % NREC]) begin
                    recent = r_off[i % NREC];
                    left = left - 1;
                end
        end
    endfunction

    task automatic random_reader(input bit r);
        reg [31:0] from, to;
        reg        follow;
        integer    n, limit, target;
        reg [3:0]  s;
        begin
            while (writing) begin
                repeat (rnd(r, 3000) + 1) @(negedge clk);
                case (rnd(r, 6))
                    0:       from = oldest_off;
                    1:       from = recent(rnd(r, 20));
                    2:       from = wr_done_off;
                    3:       from = wr_done_off - rnd(r, 1 << ring_bytes_log2);
                    default: from = oldest_within((32'd1 << ring_bytes_log2) - GUARD);
                endcase
                to = from + rnd(r, 2 << ring_bytes_log2) - 200;
                follow = rnd(r, 2);
                target = rnd(r, 8);        // 0, 1: any state
                if (target >= 6)           // an old start, so that it has to jump
                    from = wr_done_off - (32'd1 << ring_bytes_log2);
                if (!r) ready_pa = 1 + rnd(r, 8);
                else    ready_pb = 1 + rnd(r, 8);
                rd_start(r, from, to, follow);
                limit = rnd(r, 2) ? rnd(r, 200) : rnd(r, 60000);
                if (target >= 6) limit = 0;
                n = 0;
                s = !r ? st_a : st_b;
                while ((!r ? busy_a : busy_b) && writing && n < limit) begin
                    @(negedge clk);
                    n = n + 1;
                end
                if (target >= 2) begin
                    n = 0;
                    s = !r ? st_a : st_b;
                    while ((!r ? busy_a : busy_b) && n < 20000 && s != target &&
                           !(target == 2 && s == 4'd1)) begin
                        @(negedge clk);
                        n = n + 1;
                        s = !r ? st_a : st_b;
                    end
                    // the state seen now is the one the stop arrives in
                    if (!r) stop_a = 1'b1; else stop_b = 1'b1;
                    @(negedge clk);
                    if (!r) stop_a = 1'b0; else stop_b = 1'b0;
                    rd_wait(r);
                end else begin
                    rd_end(r);
                end
            end
        end
    endtask

    task random_run(input [31:0] laps);
        begin
            start_up(32'd0);
            wait_ready;
            writing = 1'b1;
            fork
                begin
                    random_writer(laps);
                    writing = 1'b0;
                end
                random_reader(1'b0);
                random_reader(1'b1);
            join
            finish_rig;
            chk(cov_drop > 0, "cov drop");
            chk(cov_hole > 0, "cov hole");
            chk(cov_age > 0, "cov skip by age");
            chk(cov_torn > 0, "cov torn after load");
            chk(cov_stop[1] + cov_stop[2] > 0, "cov stop before load");
            chk(cov_stop[3] > 0, "cov stop loading");
            chk(cov_stop[4] > 0, "cov stop after load");
            chk(cov_stop[5] > 0, "cov stop sending");
            chk(cov_stop[6] > 0, "cov stop searching");
            chk(cov_stop[7] > 0, "cov stop jumping");
            chk(cov_both > 0, "cov both readers busy");
            $display("%0s: %0d records, %0d dropped, out a %0d b %0d, skips a %0d b %0d, torn %0d",
                     NAME, nrec, n_drop, n_out_a, n_out_b, n_skip_a, n_skip_b, cov_torn);
        end
    endtask

endmodule

`default_nettype wire
