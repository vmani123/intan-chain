// ============================================================================
// tb_rev1_stream_ctrl.sv -- the policy module against stand-ins: does reader A
// send what was missed, once, and does the card session run in the right order?
// ----------------------------------------------------------------------------
// Records are 64 bytes at multiples of 64, which fits 2^32. The stand-ins in
// this file (sc_reader, sc_card) behave as ring_rd and sd_spi_writer do at
// their ports and count every misuse. rec_mux is the real one; its bytes go to
// a file, and tools/rev1/check_stream_ctrl.py compares the TIME and STATUS
// records with a list written here from the bench's own signals.
//
// The cases that work on offsets run twice, near 0001_0000 and across 2^32.
// Every restart walks the DUT from offset 0 to the case's place in steps of
// less than 2^31, as a real stream would. Stimulus changes on the falling
// edge. The whole run is deterministic for a given SEED.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_stream_ctrl;

    parameter integer SEED = 1;
    localparam integer EXPECTED_CHECKS = 509;

    localparam integer NMAP = 32768;            // records the maps can tell apart

    integer errors = 0;
    integer checks = 0;
    integer seed;
    integer pass_no = 1;

    function integer rnd(input integer n);
        rnd = {$random(seed)} % n;
    endfunction

    // -------------------------------------------------------------- the clock
    reg clk = 1'b0;
    always #5.208 clk = ~clk;

    integer cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // ----------------------------------------------------------------- inputs
    reg        rst_n = 1'b0, mux_rst_n = 1'b0;
    reg        enable = 0, clear = 0;
    reg [31:0] tick = 0;
    always @(posedge clk) tick <= tick + 32'd1;
    reg [1:0]  link_src = 2, sd_mode = 0;
    reg        link_pin_inv = 0, link_pin = 0, esp_ready = 1;
    reg [31:0] spill_ticks = 500, status_period = 0;
    reg        rng_go = 0;
    reg [31:0] rng_from = 0, rng_to = 0;
    reg        ack_stb = 0, range_stb = 0, time_stb = 0, link_stb = 0, live_drop = 0;
    reg [31:0] ack_msg_off = 0, range_from = 0, range_to = 0;
    reg [31:0] time_unix_s = 0, time_tick = 0;
    reg [15:0] time_ms = 0;
    reg [7:0]  link_state = 0;
    reg [31:0] drop_off = 0;
    reg [10:0] drop_len = 11'd64;
    reg        ring_tested = 1, ring_ready = 1, ring_half = 0;
    reg [1:0]  ring_chips = 3, ring_test_fail = 0;
    reg [31:0] W = 0, O = 0;                    // wr_done_off, oldest_off
    reg        sd_enable = 1;
    reg [31:0] live_drops = 0, ring_drops = 0, sd_sector = 0, emg_overruns = 0;
    reg        gate_a = 1;
    reg        b_hold = 0;                      // reader B looks busy to the DUT
    reg [31:0] rate_a = 100, rate_b = 40;

    // ---------------------------------------------------------------- outputs
    wire        link_en;
    wire        rda_start, rda_stop, rda_done, rda_skip, rdb_start, rdb_stop, rdb_busy, rdb_done;
    wire [31:0] rda_from, rda_to, rda_cur, rda_skip_from, rda_skip_to, rdb_from, rdb_cur;
    wire        card_present, sd_init_ok, sd_busy, sess_open, d_ready;
    wire [7:0]  sd_err;
    wire        sess_start, sess_stop, sd_drain;
    wire [31:0] sess_s0_off, sess_unix_s;
    wire [31:0] emg_seq;
    wire        tm_req, tm_valid, st_req, st_valid;
    wire [7:0]  tm_type, tm_flags, tm_data, st_type, st_flags, st_data;
    wire [15:0] tm_nch, st_nch;
    wire [31:0] tm_tcap, st_tcap;
    wire [8:0]  tm_plen, st_plen;
    wire [31:0] ack_off, bf_from, bf_to, q_from, q_to, backfill_lost;
    wire        bf_pending, q_pending;
    wire [31:0] n_ranges, n_replaced, n_clipped, n_sess, n_sess_err, n_ignored, state;

    wire [3:0]  s_gnt, s_ready;
    reg         e_req = 0, e_valid = 0;
    reg  [7:0]  e_data = 0;

    stream_ctrl #(.CLK_HZ(96_000), .TAIL_CLKS(400)) dut (
        .clk(clk), .rst_n(rst_n), .enable(enable), .clear(clear), .tick(tick),
        .link_src(link_src), .link_pin_inv(link_pin_inv), .sd_mode(sd_mode),
        .spill_ticks(spill_ticks), .status_period(status_period),
        .rng_go(rng_go), .rng_from(rng_from), .rng_to(rng_to),
        .link_pin(link_pin), .esp_ready(esp_ready),
        .ack_stb(ack_stb), .ack_msg_off(ack_msg_off),
        .range_stb(range_stb), .range_from(range_from), .range_to(range_to),
        .time_stb(time_stb), .time_unix_s(time_unix_s), .time_ms(time_ms), .time_tick(time_tick),
        .link_stb(link_stb), .link_state(link_state),
        .link_en(link_en), .live_drop(live_drop), .drop_off(drop_off), .drop_len(drop_len),
        .ring_tested(ring_tested), .ring_ready(ring_ready), .ring_chips(ring_chips),
        .ring_half(ring_half), .ring_test_fail(ring_test_fail),
        .wr_done_off(W), .oldest_off(O),
        .rda_start(rda_start), .rda_from(rda_from), .rda_to(rda_to), .rda_stop(rda_stop),
        .rda_done(rda_done), .rda_cur(rda_cur), .rda_skip(rda_skip),
        .rda_skip_from(rda_skip_from), .rda_skip_to(rda_skip_to),
        .rdb_start(rdb_start), .rdb_from(rdb_from), .rdb_stop(rdb_stop),
        .rdb_busy(rdb_busy || b_hold), .rdb_done(rdb_done), .rdb_cur(rdb_cur),
        .sd_enable(sd_enable), .card_present(card_present), .sd_init_ok(sd_init_ok),
        .sd_busy(sd_busy), .sess_open(sess_open), .sd_err(sd_err),
        .sess_start(sess_start), .sess_stop(sess_stop), .sess_s0_off(sess_s0_off),
        .sess_unix_s(sess_unix_s), .sd_drain(sd_drain),
        .live_drops(live_drops), .ring_drops(ring_drops), .sd_sector(sd_sector),
        .emg_overruns(emg_overruns), .emg_seq(emg_seq),
        .tm_req(tm_req), .tm_type(tm_type), .tm_flags(tm_flags), .tm_nch(tm_nch),
        .tm_tcap(tm_tcap), .tm_plen(tm_plen), .tm_gnt(s_gnt[2]), .tm_valid(tm_valid),
        .tm_ready(s_ready[2]), .tm_data(tm_data),
        .st_req(st_req), .st_type(st_type), .st_flags(st_flags), .st_nch(st_nch),
        .st_tcap(st_tcap), .st_plen(st_plen), .st_gnt(s_gnt[3]), .st_valid(st_valid),
        .st_ready(s_ready[3]), .st_data(st_data),
        .ack_off(ack_off), .bf_from(bf_from), .bf_to(bf_to), .bf_pending(bf_pending),
        .q_pending(q_pending), .q_from(q_from), .q_to(q_to), .backfill_lost(backfill_lost),
        .n_ranges(n_ranges), .n_replaced(n_replaced), .n_clipped(n_clipped),
        .n_sess(n_sess), .n_sess_err(n_sess_err), .n_ignored(n_ignored), .state(state));

    // ----------------------------------------------------------- the stand-ins
    wire        a_busy, a_sent, b_sent;
    wire [31:0] a_sent_off, b_sent_off;
    wire        rdb_skip;
    wire [31:0] rdb_skip_from, rdb_skip_to;

    sc_reader #(.IS_A(1)) rd_a (
        .clk(clk), .rst_n(rst_n), .start(rda_start), .stop(rda_stop), .from_off(rda_from),
        .to_off(rda_to), .follow(1'b0), .gate(gate_a), .rate(rate_a), .wr_done_off(W),
        .oldest_off(O), .busy(a_busy), .done(rda_done), .cur(rda_cur), .skip(rda_skip),
        .skip_from(rda_skip_from), .skip_to(rda_skip_to), .sent(a_sent), .sent_off(a_sent_off));

    sc_reader #(.IS_A(0)) rd_b (
        .clk(clk), .rst_n(rst_n), .start(rdb_start), .stop(rdb_stop), .from_off(rdb_from),
        .to_off(32'd0), .follow(1'b1), .gate(d_ready || sd_drain), .rate(rate_b),
        .wr_done_off(W), .oldest_off(O), .busy(rdb_busy), .done(rdb_done), .cur(rdb_cur),
        .skip(rdb_skip), .skip_from(rdb_skip_from), .skip_to(rdb_skip_to), .sent(b_sent),
        .sent_off(b_sent_off));

    sc_card card (
        .clk(clk), .rst_n(rst_n), .sd_enable(sd_enable), .sess_start(sess_start),
        .sess_stop(sess_stop), .rdb_start(rdb_start), .rdb_busy(rdb_busy),
        .card_present(card_present), .init_ok(sd_init_ok), .busy(sd_busy),
        .sess_open(sess_open), .err_code(sd_err), .d_ready(d_ready));

    // ------------------------------------------------------- rec_mux and EMG
    reg     emg_hold = 0, emg_kick = 0;
    integer e_left = 0, e_wait = 0;
    wire        prs_valid, prs_sop, prs_eop;
    wire [7:0]  prs_data;
    wire [10:0] prs_len;
    wire [31:0] prs_off;

    rec_mux #(.NSRC(4)) u_mux (
        .clk(clk), .rst_n(mux_rst_n), .seq_clr(1'b0),
        .s_req({st_req, tm_req, 1'b0, e_req}),
        .s_type({st_type, tm_type, 8'd0, 8'd0}),
        .s_flags({st_flags, tm_flags, 8'd0, 8'd0}),
        .s_nch({st_nch, tm_nch, 16'd0, 16'd4}),
        .s_tcap({st_tcap, tm_tcap, 32'd0, tick}),
        .s_plen({st_plen, tm_plen, 9'd0, 9'd8}),
        .s_gnt(s_gnt),
        .s_valid({st_valid, tm_valid, 1'b0, e_valid && !emg_hold}),
        .s_ready(s_ready),
        .s_data({st_data, tm_data, 8'd0, e_data}),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off), .emg_seq(emg_seq));


    always @(posedge clk) begin
        if (s_gnt[0]) e_req <= 1'b0;
        if (e_valid && !emg_hold && s_ready[0]) begin
            e_data <= e_data + 8'd1;
            e_left <= e_left - 1;
            if (e_left == 1) begin e_valid <= 1'b0; e_wait <= 150; end
        end
        if (!e_req && !e_valid) begin
            if (e_wait > 0 && !emg_kick) e_wait <= e_wait - 1;
            else if (mux_rst_n) begin
                e_req <= 1'b1; e_valid <= 1'b1; e_left <= 8;
            end
        end
    end

    // -------------------------------------------------------- files and lists
    reg [8*200-1:0] outdir;
    integer fbin, flst;
    integer n_tl = 0, n_sl = 0;                 // T and S lines written

    always @(posedge clk) if (mux_rst_n && prs_valid) $fwrite(fbin, "%c", prs_data);

    // the values of the clock before, for the STATUS line
    reg        p_st_req = 0, p_link_en, p_esp, p_en, p_bfp, p_qp, p_rdy, p_half, p_tst;
    reg        p_cp, p_ok, p_so;
    reg [31:0] p_tick, p_ack, p_old, p_ld, p_rd, p_lost, p_sec, p_state, p_ov;
    reg [1:0]  p_chips, p_fail, p_mode;
    reg [7:0]  p_err;

    wire [31:0] exp_state = {p_err, p_state[23:22], p_so, p_ok, p_cp, p_state[18:16],
                             p_mode, p_fail, p_tst, p_half, p_chips, p_rdy, p_qp,
                             p_state[5], p_bfp, p_en, p_state[2], p_esp, p_link_en};

    reg [31:0] cov_or = 0, cov_and = 32'hFFFF_FFFF;
    reg [31:0] in_or [0:4], in_and [0:4];

    integer n_st = 0;                           // STATUS loads seen
    reg [31:0] last_st_tcap = 0, first_st_tcap = 0;
    integer st_gap_bad = 0, st_gap_want = 0, st_since = 0;

    always @(posedge clk) begin
        if (rst_n && time_stb && enable && !tm_req && !tm_valid) begin
            $fwrite(flst, "T %h %h %h %h\n", time_tick, time_unix_s, time_ms, emg_seq);
            n_tl = n_tl + 1;
        end
        if (rst_n && st_req && !p_st_req) begin
            $fwrite(flst, "S %h %h %h %h %h %h %h %h %h\n",
                    p_tick, p_ack, p_old, p_ld, p_rd, p_lost, p_sec, exp_state, p_ov);
            n_sl = n_sl + 1;
            n_st = n_st + 1;
            if (st_since == 0) first_st_tcap = st_tcap;
            else if (st_gap_want != 0 && st_tcap - last_st_tcap !== st_gap_want)
                st_gap_bad = st_gap_bad + 1;
            st_since = st_since + 1;
            last_st_tcap = st_tcap;
            in_or[0] = in_or[0] | p_old;  in_and[0] = in_and[0] & p_old;
            in_or[1] = in_or[1] | p_ld;   in_and[1] = in_and[1] & p_ld;
            in_or[2] = in_or[2] | p_rd;   in_and[2] = in_and[2] & p_rd;
            in_or[3] = in_or[3] | p_sec;  in_and[3] = in_and[3] & p_sec;
            in_or[4] = in_or[4] | p_ov;   in_and[4] = in_and[4] & p_ov;
        end
        p_st_req <= rst_n && st_req;
        p_tick <= tick;        p_ack <= ack_off;       p_old <= O;
        p_ld <= live_drops;    p_rd <= ring_drops;     p_lost <= backfill_lost;
        p_sec <= sd_sector;    p_ov <= emg_overruns;   p_state <= state;
        p_link_en <= link_en;  p_esp <= esp_ready;     p_en <= enable;
        p_bfp <= bf_pending;   p_qp <= q_pending;      p_rdy <= ring_ready;
        p_half <= ring_half;   p_tst <= ring_tested;   p_chips <= ring_chips;
        p_fail <= ring_test_fail; p_mode <= sd_mode;   p_cp <= card_present;
        p_ok <= sd_init_ok;    p_so <= sess_open;      p_err <= sd_err;
        if (rst_n) begin
            cov_or  <= cov_or | state;
            cov_and <= cov_and & state;
        end
    end

    // -------------------------------------------------------------- monitors
    integer m_strobe = 0, m_off = 0, m_src = 0, m_bf = 0;
    reg [5:0] p_stb = 0;
    integer   off_cnt = 0;
    reg       p_tm_req = 0, p_tm_gnt = 0, p_bf_pend = 0;
    reg       p_st_req2 = 0, p_st_gnt = 0;
    reg       tm_open = 0, st_open = 0;
    reg [31:0] tm_cap = 0, st_cap = 0, p_bf_to = 0;

    wire [5:0] stb = {rda_start, rda_stop, rdb_start, rdb_stop, sess_start, sess_stop};

    task viol(input integer which, input [8*48-1:0] what);
        begin
            $display("  monitor: %0s at cycle %0d", what, cyc);
            if (which == 0) m_strobe = m_strobe + 1;
            if (which == 1) m_off = m_off + 1;
            if (which == 2) m_src = m_src + 1;
            if (which == 3) m_bf = m_bf + 1;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            p_stb <= 0; off_cnt <= 0; p_tm_req <= 0; p_st_req2 <= 0; p_bf_pend <= 0;
            tm_open <= 0; st_open <= 0; p_tm_gnt <= 0; p_st_gnt <= 0;
        end else begin
            if ((stb & p_stb) != 0 && m_strobe < 5) viol(0, "a strobe two clocks wide");
            p_stb <= stb;

            off_cnt <= enable ? 0 : off_cnt + 1;
            if (!enable && off_cnt > 2 && m_off < 5) begin
                if (link_en)    viol(1, "link_en with enable low");
                if (rda_start)  viol(1, "rda_start with enable low");
                if (sess_start) viol(1, "sess_start with enable low");
                if (tm_req && !p_tm_req)  viol(1, "tm_req with enable low");
                if (st_req && !p_st_req2) viol(1, "st_req with enable low");
            end

            if (m_src < 5) begin
                if (p_tm_req && !tm_req && !p_tm_gnt) viol(2, "tm_req withdrawn");
                if (p_st_req2 && !st_req && !p_st_gnt) viol(2, "st_req withdrawn");
                if (s_ready[2] && !tm_valid) viol(2, "tm_valid low in a ready clock");
                if (s_ready[3] && !st_valid) viol(2, "st_valid low in a ready clock");
                if (tm_open && (tm_req || tm_valid) && tm_tcap !== tm_cap) viol(2, "tm_tcap moved");
                if (st_open && (st_req || st_valid) && st_tcap !== st_cap) viol(2, "st_tcap moved");
            end
            if (tm_req && !p_tm_req)  begin tm_open <= 1; tm_cap <= tm_tcap; end
            else if (!tm_req && !tm_valid) tm_open <= 0;
            if (st_req && !p_st_req2) begin st_open <= 1; st_cap <= st_tcap; end
            else if (!st_req && !st_valid) st_open <= 0;
            p_tm_req <= tm_req; p_tm_gnt <= s_gnt[2];
            p_st_req2 <= st_req; p_st_gnt <= s_gnt[3];

            if (bf_pending && m_bf < 5) begin
                if (!(($signed(bf_to - bf_from)) > 0)) viol(3, "bf_from not behind bf_to");
                if (p_bf_pend && $signed(bf_to - p_bf_to) < 0) viol(3, "bf_to went back");
            end
            p_bf_pend <= bf_pending;
            p_bf_to <= bf_to;
        end
    end

    // ------------------------------------------------- what the strobes did
    integer n_sa, n_xa, n_sb, n_xb, n_ss, n_sx;
    integer sa_cyc, xa_cyc, sb_cyc, xb_cyc, ss_cyc, sx_cyc, db_cyc, so_cyc, bb_cyc;
    reg [31:0] sa_from, sa_to, sb_from, ss_s0, ss_unix, xb_cur;
    reg        p_so2 = 0, p_bbusy = 0;
    integer    qrises = 0, total_stops = 0;
    reg        p_qpend = 0;

    reg [7:0]  cnt_a [0:NMAP-1];                // times reader A sent each record
    reg        on_live [0:NMAP-1];
    reg        on_card [0:NMAP-1];
    reg        lost_map [0:NMAP-1];
    reg [31:0] rbase = 0;                       // offset of map entry 0
    integer    n_sent_a = 0;
    reg        cut_model = 0;                   // third random run
    reg [31:0] skip_sum = 0, cut_sum = 0, m_from = 0;
    reg        m_pend = 0, m_run = 0;
    integer    cut_bad = 0;
    reg        was_empty = 0;

    function integer idx(input [31:0] off);
        reg [31:0] d;
        begin
            d = off - rbase;
            idx = d[20:6];
        end
    endfunction

    task mark_lost(input [31:0] from, input [31:0] to);
        reg [31:0] x;
        begin
            for (x = from; x !== to; x = x + 32'd64) lost_map[idx(x)] = 1'b1;
        end
    endtask

    always @(posedge clk) begin
        if (rst_n) begin
            if (rda_start)  begin n_sa = n_sa + 1; sa_cyc = cyc; sa_from = rda_from; sa_to = rda_to; end
            if (rda_stop)   begin n_xa = n_xa + 1; xa_cyc = cyc; total_stops = total_stops + 1; end
            if (rdb_start)  begin n_sb = n_sb + 1; sb_cyc = cyc; sb_from = rdb_from; end
            if (rdb_stop)   begin n_xb = n_xb + 1; xb_cyc = cyc; xb_cur = rdb_cur; end
            if (sess_start) begin n_ss = n_ss + 1; ss_cyc = cyc; ss_s0 = sess_s0_off; ss_unix = sess_unix_s; end
            if (sess_stop)  begin n_sx = n_sx + 1; sx_cyc = cyc; end
            if (rdb_done)   db_cyc = cyc;
            if (sess_open && !p_so2)  so_cyc = cyc;
            if (rdb_busy && !p_bbusy) bb_cyc = cyc;
            if (q_pending && !p_qpend) qrises = qrises + 1;
            if (a_sent) begin
                cnt_a[idx(a_sent_off)] = cnt_a[idx(a_sent_off)] + 8'd1;
                n_sent_a = n_sent_a + 1;
            end
            if (b_sent && !sd_drain) on_card[idx(b_sent_off)] = 1'b1;
            if (cut_model) begin
                if (rda_skip) begin
                    skip_sum = skip_sum + (rda_skip_to - rda_skip_from);
                    mark_lost(rda_skip_from, rda_skip_to);
                end
                // the range moved while reader A was idle: a cut
                if (m_pend && !m_run && bf_from !== m_from) begin
                    cut_sum = cut_sum + (bf_from - m_from);
                    mark_lost(m_from, bf_from);
                    if ($signed(O - bf_from) < 0) cut_bad = cut_bad + 1;
                end
            end
            m_pend = bf_pending; m_run = state[5]; m_from = bf_from;
            if (!bf_pending) was_empty = 1'b1;
        end else m_pend = 0;
        p_so2 <= sess_open;
        p_bbusy <= rdb_busy;
        p_qpend <= q_pending;
    end

    task chk(input cond, input [8*72-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  [%0d] %0s", pass_no, name);
            else begin
                errors = errors + 1;
                $display("  FAIL  [%0d] %0s   (cycle %0d)", pass_no, name, cyc);
                $display("        bf %h..%h pend %b  q %h..%h %b  W %h O %h  lost %h",
                         bf_from, bf_to, bf_pending, q_from, q_to, q_pending, W, O, backfill_lost);
                $display("        n_ranges %0d repl %0d clip %0d sess %0d err %0d ign %0d  state %h",
                         n_ranges, n_replaced, n_clipped, n_sess, n_sess_err, n_ignored, state);
                $display("        A starts %0d (%h..%h) stops %0d; card starts %0d stops %0d",
                         n_sa, sa_from, sa_to, n_xa, n_ss, n_sx);
                $fatal(1, "check failed");
            end
        end
    endtask

    // ---------------------------------------------------------- basic moves
    task idle(input integer n);
        repeat (n) @(negedge clk);
    endtask

    task zero_counts;
        begin
            n_sa = 0; n_xa = 0; n_sb = 0; n_xb = 0; n_ss = 0; n_sx = 0; n_sent_a = 0;
        end
    endtask

    task clear_maps;
        integer i;
        begin
            for (i = 0; i < NMAP; i = i + 1) begin
                cnt_a[i] = 0; on_live[i] = 0; on_card[i] = 0; lost_map[i] = 0;
            end
        end
    endtask

    // A reset device walked to W = w0, oldest_off = w0 - back, then enabled.
    task restart(input [31:0] w0, input [31:0] back);
        reg [31:0] target;
        begin
            @(negedge clk);
            enable = 0; sd_mode = 0; status_period = 0; emg_hold = 0; gate_a = 1; sd_enable = 1; b_hold = 0;
            card.dr_mode = 0; card.init_busy = 0; rd_a.skip_n = 0; st_gap_want = 0;
            idle(900);
            rst_n = 0;
            idle(4);
            link_src = 2; link_pin = 0; link_pin_inv = 0; esp_ready = 1; spill_ticks = 500;
            ring_ready = 1; ring_tested = 1; ring_chips = 3; ring_half = 0; ring_test_fail = 0;
            rate_a = 100; rate_b = 40; W = 0; O = 0;
            zero_counts;
            clear_maps;
            target = w0 - back;
            rbase = target;
            rst_n = 1;
            idle(4);
            while (target - O > 32'h4000_0000) begin
                O = O + 32'h4000_0000; W = O; idle(40);
            end
            O = target; W = target; idle(40);
            W = w0; idle(40);
            enable = 1;
            idle(10);
            zero_counts;
            was_empty = 0;
        end
    endtask

    task drop(input [31:0] off);
        begin
            @(negedge clk); live_drop = 1; drop_off = off; drop_len = 11'd64;
            @(negedge clk); live_drop = 0;
        end
    endtask

    task drop_n(input [31:0] off, input [10:0] len);
        begin
            @(negedge clk); live_drop = 1; drop_off = off; drop_len = len;
            @(negedge clk); live_drop = 0; drop_len = 11'd64;
            idle(30);
        end
    endtask

    task drop_rec;                              // drop the record at W; the ring finishes it later
        begin
            drop(W); idle(30); W = W + 32'd64;
        end
    endtask

    task drops(input integer n);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) drop_rec;
            idle(10);
        end
    endtask

    task live(input integer n);                 // records that went out live
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin W = W + 32'd64; idle(2); end
        end
    endtask

    task ack(input [31:0] off);
        begin
            @(negedge clk); ack_stb = 1; ack_msg_off = off;
            @(negedge clk); ack_stb = 0;
            idle(40);
        end
    endtask

    task rng(input [31:0] f, input [31:0] t);
        begin
            @(negedge clk); range_stb = 1; range_from = f; range_to = t;
            @(negedge clk); range_stb = 0;
            idle(40);
        end
    endtask

    task rgo(input [31:0] f, input [31:0] t);
        begin
            @(negedge clk); rng_go = 1; rng_from = f; rng_to = t;
            @(negedge clk); rng_go = 0;
            idle(40);
        end
    endtask

    task link(input up);
        begin
            @(negedge clk); link_pin = up ? link_pin_inv : !link_pin_inv;
        end
    endtask

    task time_msg(input [31:0] u, input [15:0] ms, input [31:0] at);
        begin
            @(negedge clk); time_stb = 1; time_unix_s = u; time_ms = ms; time_tick = at;
            @(negedge clk); time_stb = 0;
        end
    endtask

    task wait_idle(input integer limit);
        integer i;
        begin
            i = 0;
            while ((bf_pending || q_pending || state[5]) && i < limit) begin idle(10); i = i + 10; end
            idle(20);
        end
    endtask

    task wait_coff;                             // the card state back at C_OFF
        integer i;
        begin
            i = 0;
            while (state[18:16] !== 3'd0 && i < 20000) begin idle(1); i = i + 1; end
            idle(2);
        end
    endtask

    task cnts(input [31:0] lost, input integer nr, input integer nrep, input integer ncl,
              input integer ns, input integer nse, input integer nig, input [8*72-1:0] name);
        chk(backfill_lost === lost && n_ranges === nr && n_replaced === nrep && n_clipped === ncl
            && n_sess === ns && n_sess_err === nse && n_ignored === nig, name);
    endtask

    task start_is(input integer n, input [31:0] f, input [31:0] t, input [8*72-1:0] name);
        chk(n_sa === n && sa_from === f && sa_to === t, name);
    endtask

    // records [first, first+n) were each sent by A exactly once
    function once(input [31:0] first, input integer n);
        integer i;
        reg ok;
        begin
            ok = 1'b1;
            for (i = 0; i < n; i = i + 1)
                if (cnt_a[idx(first + 64 * i)] !== 8'd1) ok = 1'b0;
            once = ok;
        end
    endfunction

    function carded(input [31:0] first, input integer n);
        integer i;
        reg ok;
        begin
            ok = 1'b1;
            for (i = 0; i < n; i = i + 1)
                if (on_card[idx(first + 64 * i)] !== 1'b1) ok = 1'b0;
            carded = ok;
        end
    endfunction

    // the place of a case: near 0001_0000, or where its range holds offset 0
    function [31:0] at(input [31:0] across);
        at = (pass_no == 1) ? 32'h0001_0000 : across;
    endfunction

    localparam [31:0] M320 = 32'hFFFF_FEC0, M192 = 32'hFFFF_FF40, M128 = 32'hFFFF_FF80,
                      M64 = 32'hFFFF_FFC0;

    // =================================================== cases on the range
    task b_one;
        reg [31:0] X;
        begin
            X = at(32'd0);
            restart(X, 4096);
            drop(X);
            idle(100);
            chk(n_sa == 0 && bf_pending && bf_from === X && bf_to === X + 64, "b_one: no start before W passes");
            W = X + 64;
            idle(64);
            start_is(1, X, X + 64, "b_one: start");
            wait_idle(2000);
            chk(!bf_pending && n_xa == 0 && n_sa == 1 && once(X, 1), "b_one: sent once, no needless stop");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_one: counters");
        end
    endtask

    task b_lim;                                 // the second record is not in the ring yet
        reg [31:0] X;
        begin
            X = at(M64);
            restart(X, 4096);
            link(0);
            drop_rec;
            drop(X + 64);
            link(1);
            idle(64);
            start_is(1, X, X + 64, "b_lim: start ends at W");
            idle(300);
            chk(n_sa == 1 && bf_pending && bf_from === X + 64, "b_lim: the rest waits");
            W = X + 128;
            idle(64);
            start_is(2, X + 64, X + 128, "b_lim: second run");
            wait_idle(2000);
            chk(once(X, 2), "b_lim: each once");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_lim: counters");
        end
    endtask

    task b_burst;
        reg [31:0] X;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drops(10);
            idle(300);
            chk(n_sa == 0 && bf_pending, "b_burst: no start while down");
            link(1);
            idle(64);
            start_is(1, X, X + 640, "b_burst: one range");
            wait_idle(5000);
            chk(n_sa == 1 && once(X, 10) && n_sent_a == 10, "b_burst: all sent once");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_burst: counters");
        end
    endtask

    task b_during;
        reg [31:0] X;
        begin
            X = at(M64);
            restart(X, 4096);
            gate_a = 0;
            drop_rec;
            idle(64);
            start_is(1, X, X + 64, "b_during: first start");
            drop_rec;
            idle(100);
            chk(n_sa == 1 && sa_to === X + 64 && bf_to === X + 128, "b_during: the run keeps its end");
            gate_a = 1;
            idle(200);
            start_is(2, X + 64, X + 128, "b_during: then the rest");
            wait_idle(2000);
            chk(once(X, 2) && n_sent_a == 2, "b_during: each once");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_during: counters");
        end
    endtask

    task b_edge;                                // drops in A_STOP and in the clock of rda_done
        reg [31:0] X;
        integer i;
        begin
            X = at(M128);
            restart(X, 4096);
            gate_a = 0;
            drop_rec;
            idle(64);
            link(0);
            idle(10);
            drop_rec;                           // in A_STOP
            link(1);
            idle(10);
            gate_a = 1;
            i = 0;
            while (!rda_done && i < 1000) begin @(negedge clk); i = i + 1; end
            live_drop = 1; drop_off = W;        // in the clock of rda_done
            @(negedge clk); live_drop = 0;
            idle(30); W = W + 64;
            wait_idle(3000);
            chk(once(X, 3) && n_sent_a == 3, "b_edge: drops while stopping and at done");
            // link down in the clock of rda_start, then in the clock of rda_done
            link(0);
            drops(3);
            link(1);
            i = 0;
            while (!rda_start && i < 1000) begin @(negedge clk); i = i + 1; end
            link_pin = 1;
            idle(300);
            link(1);
            i = 0;
            while (!rda_done && i < 1000) begin @(negedge clk); i = i + 1; end
            link_pin = 1;
            idle(100);
            link(1);
            wait_idle(3000);
            chk(!bf_pending && once(X, 6) && n_sent_a == 6, "b_edge: link down at start and at done");
            cnts(0, 2, 0, 0, 0, 0, 0, "b_edge: counters");
        end
    endtask

    task b_down;
        reg [31:0] X, c;
        integer e, i;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drops(10);
            link(1);
            idle(64);
            start_is(1, X, X + 640, "b_down: start");
            i = 0;
            while (n_sent_a < 3 && i < 5000) begin idle(1); i = i + 1; end
            idle(20);
            chk(a_busy && n_xa == 0 && bf_pending && rda_cur === X + 192 && bf_from === rda_cur,
                "b_down: bf_from follows the running reader");
            link(0);
            e = cyc;
            idle(300);
            chk(n_xa == 1 && xa_cyc - e <= 4, "b_down: one stop within 4 clocks");
            c = rda_cur;
            chk(!a_busy && bf_pending && bf_from === c && c === X + 256, "b_down: kept from rda_cur");
            link(1);
            idle(64);
            start_is(2, c, X + 640, "b_down: resumes");
            wait_idle(3000);
            chk(once(X, 10) && n_sent_a == 10, "b_down: each record once");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_down: counters");
        end
    endtask

    task b_flap;
        reg [31:0] X;
        begin
            X = at(M64);
            restart(X, 4096);
            link(0);
            drops(2);
            gate_a = 0;
            link(1);
            idle(64);
            start_is(1, X, X + 128, "b_flap: start");
            link(0); idle(10); link(1); idle(100);
            chk(n_xa == 1 && n_sa == 1, "b_flap: one stop, no start yet");
            gate_a = 1;
            idle(130);
            start_is(2, X + 64, X + 128, "b_flap: one new start");
            wait_idle(2000);
            chk(once(X, 2) && n_sent_a == 2 && n_sa == 2 && n_xa == 1, "b_flap: nothing twice");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_flap: counters");
        end
    endtask

    // ===================================================== cases on the ACK
    task k_setup(input [31:0] X);
        begin
            restart(X, 4096);
            link(0);
            drops(10);
        end
    endtask

    task k_behind;
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            ack(X - 64);
            chk(ack_off === X - 64 && bf_pending && bf_from === X && bf_to === X + 640, "k_behind: unchanged");
            ack(X);
            chk(ack_off === X && bf_pending && bf_from === X, "k_behind: ACK at bf_from");
            link(1);
            idle(64);
            start_is(1, X, X + 640, "k_behind: start");
            cnts(0, 1, 0, 0, 0, 0, 0, "k_behind: counters");
        end
    endtask

    task k_in;
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            ack(X + 192);
            chk(ack_off === X + 192 && bf_from === X + 192 && bf_pending, "k_in: moved");
            link(1);
            idle(64);
            start_is(1, X + 192, X + 640, "k_in: start");
            cnts(0, 1, 0, 0, 0, 0, 0, "k_in: counters");
        end
    endtask

    task k_ahead;
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            ack(X + 640);
            chk(ack_off === X + 640 && !bf_pending && bf_from === X + 640, "k_ahead: ACK at bf_to");
            drops(2);
            live(4);
            ack(X + 960);
            chk(ack_off === X + 960 && !bf_pending && bf_from === bf_to, "k_ahead: ACK past bf_to");
            link(1);
            idle(300);
            chk(n_sa == 0, "k_ahead: no start");
            cnts(0, 2, 0, 0, 0, 0, 0, "k_ahead: counters");
        end
    endtask

    task k_run;
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            gate_a = 0;
            link(1);
            idle(64);
            start_is(1, X, X + 640, "k_run: start");
            ack(X + 256);
            chk(n_xa == 1 && bf_from === X + 256, "k_run: stop");
            gate_a = 1;
            idle(200);
            start_is(2, X + 256, X + 640, "k_run: start at the ACK");
            wait_idle(3000);
            chk(once(X + 256, 6) && n_sent_a == 7, "k_run: the rest once");
            cnts(0, 1, 0, 0, 0, 0, 0, "k_run: counters");
        end
    endtask

    task k_empty;                               // ACK past the range, then a drop at once
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            gate_a = 0;
            link(1);
            idle(64);
            live(4);
            @(negedge clk); ack_stb = 1; ack_msg_off = X + 896;
            @(negedge clk); ack_stb = 0;
            idle(5);
            drop(W);
            idle(40);
            chk(n_xa == 1 && bf_pending && bf_from === X + 896 && bf_to === X + 960, "k_empty: range is the drop");
            W = W + 64;
            gate_a = 1;
            idle(200);
            start_is(2, X + 896, X + 960, "k_empty: start");
            wait_idle(2000);
            chk(cnt_a[idx(X + 896)] == 1 && n_sent_a == 2, "k_empty: sent");
            cnts(0, 2, 0, 0, 0, 0, 0, "k_empty: counters");
        end
    endtask

    task k_emptyr;                              // the same with a RANGE of older data
        reg [31:0] X;
        begin
            X = at(32'd448);
            k_setup(X);
            gate_a = 0;
            link(1);
            idle(64);
            live(4);
            ack(X + 896);
            chk(!bf_pending, "k_emptyr: range emptied");
            rng(X - 640, X - 320);
            chk(q_pending && !bf_pending && state[5], "k_emptyr: RANGE waits for reader A");
            gate_a = 1;
            idle(200);
            start_is(2, X - 640, X - 320, "k_emptyr: then it runs");
            wait_idle(3000);
            chk(once(X - 640, 5), "k_emptyr: sent");
            cnts(0, 2, 0, 0, 0, 0, 0, "k_emptyr: counters");
        end
    endtask

    task k_bad;
        reg [31:0] X;
        begin
            X = at(M320);
            k_setup(X);
            ack(X + 64);
            ack(W + 64);
            chk(ack_off === X + 64 && bf_from === X + 64 && bf_to === X + 640 && bf_pending, "k_bad: ignored");
            cnts(0, 1, 0, 0, 0, 0, 1, "k_bad: counters");
        end
    endtask

    // =================================================== cases on the RANGE
    task b_range;
        reg [31:0] X, R;
        begin
            X = at(32'd704);
            R = X - 1024;
            restart(X, 4096);
            gate_a = 0;
            rng(R, R + 128);
            start_is(1, R, R + 128, "b_range: none pending, runs");
            chk(bf_pending && !q_pending, "b_range: taken");
            rng(R + 256, R + 384);
            chk(q_pending && q_from === R + 256 && bf_from === R && bf_to === R + 128, "b_range: second waits");
            rng(R + 512, R + 640);
            chk(q_pending && q_from === R + 512 && q_to === R + 640 && n_replaced == 1, "b_range: third replaces");
            rgo(R + 640, R + 768);
            chk(q_from === R + 640 && n_replaced == 2 && bf_from === R, "b_range: rng_go replaces");
            gate_a = 1;
            wait_idle(5000);
            start_is(2, R + 640, R + 768, "b_range: the last one runs");
            chk(once(R, 2) && once(R + 640, 2) && n_sent_a == 4, "b_range: just those records");
            cnts(0, 2, 2, 0, 0, 0, 0, "b_range: counters");
        end
    endtask

    task b_same;
        reg [31:0] X, R;
        begin
            X = at(32'd704);
            R = X - 1024;
            restart(X, 4096);
            link(0);
            idle(10);
            @(negedge clk);
            live_drop = 1; drop_off = X; drop_len = 64;
            ack_stb = 1; ack_msg_off = X - 256;
            range_stb = 1; range_from = R; range_to = R + 128;
            rng_go = 1; rng_from = R + 256; rng_to = R + 384;
            @(negedge clk);
            live_drop = 0; ack_stb = 0; range_stb = 0; rng_go = 0;
            idle(60);
            chk(bf_pending && bf_from === X && bf_to === X + 64 && ack_off === X - 256
                && q_pending && q_from === R + 256 && q_to === R + 384, "b_same: all four taken");
            cnts(0, 1, 1, 0, 0, 0, 0, "b_same: counters");
            W = X + 64;
            link(1);
            wait_idle(5000);
            chk(once(X, 1) && once(R + 256, 2) && n_sent_a == 3, "b_same: both ranges sent");
            cnts(0, 2, 1, 0, 0, 0, 0, "b_same: counters after");
        end
    endtask

    task b_empty;
        reg [31:0] X, R;
        begin
            X = at(32'd960);
            R = X - 1024;
            restart(X, 4096);
            rng(R, R);
            rng(R + 128, R);
            idle(100);
            chk(!bf_pending && !q_pending && n_sa == 0, "b_empty: nothing pending");
            cnts(0, 0, 0, 0, 0, 0, 2, "b_empty: counters");
        end
    endtask

    task b_old;
        reg [31:0] Y;
        integer k;
        begin
            Y = at(M128);                       // oldest_off
            // the RANGE arrives at each of the 12 clocks of the round robin
            for (k = 0; k < 12; k = k + 1) begin
                restart(Y + 4096, 4096);
                idle(k);
                rng(Y - 1024, Y + 256);
                idle(30);
                start_is(1, Y, Y + 256, "b_old: starts at oldest_off");
                wait_idle(3000);
                chk(once(Y, 4) && n_sent_a == 4, "b_old: the part still there");
                cnts(1024, 1, 0, 1, 0, 0, 0, "b_old: partly older");
            end
            Y = at(32'd768);
            restart(Y + 4096, 4096);
            rng(Y - 1024, Y - 512);
            idle(200);
            chk(n_sa == 0 && !bf_pending && !q_pending, "b_old: wholly older, no start");
            cnts(512, 1, 0, 1, 0, 0, 0, "b_old: wholly older");
        end
    endtask

    task b_end;
        reg [31:0] X;
        begin
            X = at(32'd64);
            restart(X, 4096);
            rng(X - 128, X + 4096);
            idle(30);
            start_is(1, X - 128, X, "b_end: ends at W");
            wait_idle(3000);
            chk(once(X - 128, 2) && n_sent_a == 2, "b_end: sent");
            cnts(0, 1, 0, 1, 0, 0, 0, "b_end: partly beyond");
            X = at(M128);
            restart(X, 4096);
            rng(X + 64, X + 4096);
            idle(200);
            chk(n_sa == 0 && !bf_pending && !q_pending, "b_end: wholly beyond, no range");
            cnts(0, 0, 0, 1, 0, 0, 0, "b_end: wholly beyond");
            // an end inside a record: the reader ends past it
            rng(X - 128, X - 32);
            wait_idle(3000);
            chk(once(X - 128, 2) && !bf_pending && n_sa == 1, "b_end: end inside a record");
            cnts(0, 1, 0, 1, 0, 0, 0, "b_end: inside a record");
        end
    endtask

    task b_age;
        reg [31:0] X;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drops(10);
            live(10);
            rng(X + 64, X + 1280);
            chk(bf_pending && q_pending, "b_age: range and queue");
            O = X + 192;
            idle(60);
            chk(bf_from === O && q_from === O && bf_pending && q_pending, "b_age: both starts moved");
            cnts(320, 1, 0, 2, 0, 0, 0, "b_age: first cut");
            O = X + 704;
            idle(80);
            chk(bf_pending && !q_pending && bf_from === O && bf_to === X + 1280, "b_age: past the first end");
            cnts(1280, 2, 0, 2, 0, 0, 0, "b_age: each range one cut");
            O = X + 1280;
            idle(60);
            chk(!bf_pending && !q_pending, "b_age: past the second end");
            cnts(1856, 2, 0, 2, 0, 0, 0, "b_age: all lost");
            // a queued range that the ring passes entirely, the range not
            O = W;
            drops(2);
            rng(O, O + 64);
            chk(q_pending && bf_pending, "b_age: queued");
            O = O + 64;
            idle(80);
            chk(!q_pending && bf_pending && bf_from === O, "b_age: queue emptied");
            cnts(1856 + 64 + 64, 3, 0, 4, 0, 0, 0, "b_age: queue lost");
            // a queued range that the ring passes and goes beyond, the range
            // further up untouched: only the queued bytes are lost
            O = W;                              // the rest of the last range
            idle(80);
            live(4);
            drops(2);
            rng(O, O + 64);
            chk(q_pending && bf_pending && q_from === O, "b_age: queued below the range");
            O = O + 128;
            idle(80);
            chk(!q_pending && bf_pending && bf_from === W - 128, "b_age: passed beyond the queue");
            cnts(1856 + 64 + 64 + 64 + 64, 4, 0, 5, 0, 0, 0, "b_age: only the queued length lost");
        end
    endtask

    task b_skip;
        reg [31:0] X;
        begin
            X = at(M128);
            restart(X, 4096);
            link(0);
            drops(10);
            rd_a.skip_n = 3;
            link(1);
            wait_idle(3000);
            chk(n_sent_a == 7 && once(X + 192, 7), "b_skip: seven sent");
            cnts(192, 1, 0, 0, 0, 0, 0, "b_skip: skips are lost bytes");
        end
    endtask

    task b_noring;
        reg [31:0] X;
        begin
            X = at(32'd0);
            restart(X, 4096);
            ring_ready = 0;
            drop_rec;
            idle(60);
            chk(!bf_pending && n_sa == 0, "b_noring: nothing pending");
            cnts(64, 0, 0, 0, 0, 0, 0, "b_noring: lost");
            ack(X);
            chk(ack_off === X, "b_noring: ACK still reported");
            // a range that is pending is not started while the ring is not ready
            ring_ready = 1;
            link(0);
            drop_rec;
            ring_ready = 0;
            link(1);
            idle(300);
            chk(n_sa == 0 && bf_pending, "b_noring: no start without a ring");
            ring_ready = 1;
            idle(64);
            start_is(1, X + 64, X + 128, "b_noring: start when the ring is ready");
            wait_idle(2000);
            chk(n_sa == 1 && once(X + 64, 1), "b_noring: sent once");
        end
    endtask

    task b_flush;
        reg [31:0] X;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drops(10);
            O = W;
            idle(60);
            chk(!bf_pending, "b_flush: nothing pending");
            cnts(640, 1, 0, 1, 0, 0, 0, "b_flush: the rest is lost");
            link(1);
            idle(100);
            chk(n_sa == 0, "b_flush: no start");
        end
    endtask

    task b_long;                                // more than 2^31 bytes with no ACK
        reg [31:0] X;
        integer i;
        reg never_empty;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drop_rec;
            idle(40);
            was_empty = 0;
            never_empty = 1;
            for (i = 0; i < 3; i = i + 1) begin
                W = W + 32'h4000_0000;
                drop(W - 64);
                idle(40);
                O = W - 32'h0010_0000;
                idle(40);
                if (!bf_pending) never_empty = 0;
            end
            chk(never_empty && !was_empty && bf_to === W, "b_long: never empty");
            chk(bf_from === O, "b_long: start follows oldest_off");
            cnts(O - X, 1, 0, 1, 0, 0, 0, "b_long: lost is all that was passed");
            link(1);
            idle(64);
            start_is(1, O, W, "b_long: start");
            link(0);
            idle(300);
            sd_mode = 2;
            idle(900);
            chk(n_ss == 1 && ss_s0 === O, "b_long: spill session starts at oldest_off");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task b_dis;
        reg [31:0] X, c;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drops(10);
            gate_a = 0;
            link(1);
            idle(64);
            enable = 0;
            idle(20);
            chk(n_xa == 1 && !link_en, "b_dis: stopped");
            gate_a = 1;
            idle(500);
            chk(n_sa == 1 && bf_pending && !a_busy, "b_dis: no start while off");
            c = rda_cur;
            enable = 1;
            idle(64);
            start_is(2, c, X + 640, "b_dis: resumes at rda_cur");
            wait_idle(3000);
            chk(once(X, 10), "b_dis: each once");
            cnts(0, 1, 0, 0, 0, 0, 0, "b_dis: counters");
        end
    endtask

    // Records are 28 to 284 bytes on the wire; the port carries up to 2047.
    task b_len;
        reg [31:0] X;
        begin
            X = at(M320);
            restart(X, 4096);
            link(0);
            drop_n(X, 28);
            chk(bf_pending && bf_from === X && bf_to === X + 28, "b_len: 28 bytes");
            W = X + 28;
            drop_n(W, 284);
            chk(bf_to === X + 312, "b_len: 284 bytes");
            W = X + 312;
            drop_n(W, 1024);
            chk(bf_to === X + 1336, "b_len: 1024 bytes");
            W = X + 1336;
            drop_n(W, 2044);
            chk(bf_to === X + 3380 && bf_from === X, "b_len: 2044 bytes");
            W = X + 3380;
            cnts(0, 1, 0, 0, 0, 0, 0, "b_len: counters");
            ring_ready = 0;
            drop_n(W, 28);
            cnts(28, 1, 0, 0, 0, 0, 0, "b_len: 28 lost");
            drop_n(W, 284);
            cnts(312, 1, 0, 0, 0, 0, 0, "b_len: 284 lost");
            drop_n(W, 1024);
            cnts(1336, 1, 0, 0, 0, 0, 0, "b_len: 1024 lost");
            drop_n(W, 2044);
            cnts(3380, 1, 0, 0, 0, 0, 0, "b_len: 2044 lost");
        end
    endtask

    // Reader A holds a record that the link does not take (the ready line is
    // low, link_en stays high) while more than 2^31 bytes go by. With
    // by_link = 1 link_en also falls during the block.
    task b_block(input integer by_link);
        reg [31:0] X, c;
        integer i;
        reg never_empty;
        begin
            X = at(M320);
            restart(X, 4096);
            if (by_link == 0) link_src = 0;
            gate_a = 0;
            drop_rec;
            idle(64);
            start_is(1, X, X + 64, "b_block: start");
            esp_ready = 0;
            if (by_link != 0) link(0);
            idle(10);
            chk(link_en === (by_link == 0), "b_block: link_en");
            was_empty = 0;
            never_empty = 1;
            // W and oldest_off move together, as the ring does, 3 * 2^30 in all
            for (i = 0; i < 6; i = i + 1) begin
                W = W + 32'h2000_0000;
                O = W - 32'h0010_0000;
                drop(W - 64);
                idle(100);
                if (!bf_pending) never_empty = 0;
            end
            chk(never_empty && !was_empty && a_busy && n_xa == 1, "b_block: never empty, one stop");
            chk(bf_from === O && bf_to === W, "b_block: aged while the reader is stuck");
            cnts(O - X, 1, 0, 1, 0, 0, 0, "b_block: lost is all that was passed");
            esp_ready = 1;
            link(1);
            gate_a = 1;
            idle(300);
            start_is(2, O, W, "b_block: then the rest");
            chk(bf_pending && bf_from !== X && bf_to === W, "b_block: the range survives");
            cnts(O - X, 1, 0, 1, 0, 0, 0, "b_block: nothing counted twice");
            // the new run is an ordinary one again
            i = 0;
            while (n_sent_a < 4 && i < 5000) begin idle(1); i = i + 1; end
            link_src = 2;
            link(0);
            idle(300);
            c = rda_cur;
            chk(!a_busy && c === O + 256 && bf_from === c, "b_block: kept from rda_cur afterwards");
        end
    endtask

    // The range is emptied by an ACK while the reader is stuck, and a new one is
    // made by a drop before the old run has ended.
    task b_block2;
        reg [31:0] X;
        integer i;
        begin
            X = at(M320);
            restart(X, 4096);
            link_src = 0;
            gate_a = 0;
            drop_rec;
            idle(64);
            esp_ready = 0;
            ack(W);
            chk(n_sa == 1 && n_xa == 1 && !bf_pending && a_busy, "b_block2: emptied, stopping");
            for (i = 0; i < 6; i = i + 1) begin
                W = W + 32'h2000_0000;
                O = W - 32'h0010_0000;
                idle(100);
            end
            drop_rec;
            idle(40);
            chk(bf_pending && bf_from === W - 64 && bf_to === W, "b_block2: a new range");
            esp_ready = 1;
            gate_a = 1;
            idle(300);
            start_is(2, W - 64, W, "b_block2: it is not lost with the old run");
            wait_idle(2000);
            chk(n_sent_a == 2 && cnt_a[idx(W - 64)] == 1, "b_block2: sent");
            cnts(0, 2, 0, 0, 0, 0, 0, "b_block2: counters");
        end
    endtask

    // ================================================================ link
    task l_src;
        begin
            restart(32'h0001_0000, 4096);
            link_src = 0; link_pin = 1; idle(5);
            chk(link_en && state[2], "l_src: 0 is always up");
            link_src = 3; idle(5);
            chk(link_en, "l_src: 3 is always up");
            link_src = 2; link_pin = 0; idle(5);
            chk(link_en, "l_src: pin low is up");
            link_pin = 1; #1;
            chk(link_en, "l_src: not before the edge");
            idle(1);
            chk(!link_en && !state[2], "l_src: one clock after the pin");
            link_pin_inv = 1; idle(2);
            chk(link_en, "l_src: inverted, pin high is up");
            link_pin = 0; idle(2);
            chk(!link_en, "l_src: inverted, pin low is down");
            link_src = 1; idle(3);
            chk(link_en, "l_src: up until a message says otherwise");
            link_stb = 1; link_state = 0; idle(1); link_stb = 0;
            chk(link_en, "l_src: not after one clock");
            idle(1);
            chk(!link_en, "l_src: LINK 0, two clocks");
            link_stb = 1; link_state = 2; idle(1); link_stb = 0; idle(3);
            chk(!link_en && n_ignored == 1, "l_src: LINK 2 ignored while down");
            link_stb = 1; link_state = 1; idle(1); link_stb = 0; idle(1);
            chk(link_en, "l_src: LINK 1");
            link_stb = 1; link_state = 8'd255; idle(1); link_stb = 0; idle(3);
            chk(link_en && n_ignored == 2, "l_src: LINK 255 ignored while up");
            enable = 0; idle(2);
            chk(!link_en && state[2], "l_src: never while disabled");
        end
    endtask

    // ================================================================ card
    task produce(input integer n);              // live records, one every 100 clocks
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin idle(100); W = W + 32'd64; end
        end
    endtask

    task wait_b(input integer limit);           // reader B has caught up
        integer i;
        begin
            i = 0;
            while (rdb_cur !== W && i < limit) begin idle(10); i = i + 10; end
        end
    endtask

    task c_block(input integer n);              // mode 1, reader B stuck in mid-record
        begin
            restart(32'h0001_0000, 4096);
            sd_mode = 1;
            idle(20);
            card.dr_mode = 1;
            produce(n);
            idle(300);
        end
    endtask

    task c_off;
        begin
            restart(32'h0001_0000, 4096);
            link(0);
            idle(3000);
            chk(n_ss == 0 && state[22], "c_off: mode 0, long outage");
            sd_mode = 3;
            idle(3000);
            chk(n_ss == 0, "c_off: mode 3");
            cnts(0, 0, 0, 0, 0, 0, 0, "c_off: counters");
        end
    endtask

    task c_rec;
        reg [31:0] X;
        begin
            X = 32'h0001_0000;
            restart(X, 4096);
            sd_mode = 1;
            idle(20);
            chk(n_ss == 1 && so_cyc == ss_cyc + 1, "c_rec: sess_open after sess_start");
            chk(n_sb == 1 && sb_cyc == ss_cyc + 2 && bb_cyc == ss_cyc + 3, "c_rec: rdb_start after sess_open");
            chk(ss_s0 === X && sb_from === X && sess_s0_off === X, "c_rec: starts at W");
            produce(30);
            wait_b(20000);
            chk(carded(X, 30), "c_rec: every record on the card");
            sd_mode = 0;
            wait_coff;
            chk(n_xb == 1 && n_sx == 1 && xb_cyc < db_cyc && sx_cyc == db_cyc + 1, "c_rec: stop, done, sess_stop");
            chk(!sess_open && !rdb_busy && n_ss == 1, "c_rec: closed");
            cnts(0, 0, 0, 0, 1, 0, 0, "c_rec: counters");
        end
    endtask

    task c_ign;
        integer first;
        begin
            restart(32'h0001_0000, 4096);
            card.ignore_next = 1;
            sd_mode = 1;
            idle(3);
            first = ss_cyc;
            idle(100);
            chk(n_ss == 2 && ss_cyc - first >= 8 && ss_cyc - first <= 11, "c_ign: tried again");
            chk(n_sb == 1 && sb_cyc == so_cyc + 1 && sb_cyc > ss_cyc, "c_ign: reader only after sess_open");
            cnts(0, 0, 0, 0, 1, 0, 0, "c_ign: counters");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task c_tail;
        reg [31:0] X;
        integer i;
        begin
            X = 32'h0001_0000;
            restart(X, 4096);
            sd_mode = 1;
            idle(20);
            card.dr_mode = 1;
            produce(20);
            enable = 0;
            for (i = 0; i < 3; i = i + 1) begin idle(90); W = W + 64; end
            idle(400);
            chk(n_xb == 0 && n_sx == 0, "c_tail: waits for the card");
            card.dr_mode = 0;
            wait_coff;
            chk(carded(X, 23), "c_tail: every record on the card");
            chk(n_xb == 1 && n_sx == 1 && xb_cyc < db_cyc && sx_cyc == db_cyc + 1, "c_tail: order");
            cnts(0, 0, 0, 0, 1, 0, 0, "c_tail: counters");
            // streaming back during the tail: close, then open again
            restart(X, 4096);
            sd_mode = 1;
            idle(20);
            produce(3);
            enable = 0;
            idle(100);
            enable = 1;
            i = 0;
            while (n_ss < 2 && i < 5000) begin idle(1); i = i + 1; end
            idle(10);
            chk(n_sx == 1 && n_ss == 2 && sx_cyc < ss_cyc && ss_s0 === W, "c_tail: enable back");
            cnts(0, 0, 0, 0, 2, 0, 0, "c_tail: counters 2");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task c_mode;
        integer e;
        begin
            restart(32'h0001_0000, 4096);
            sd_mode = 1;
            idle(20);
            card.dr_mode = 1;
            produce(3);
            sd_mode = 0;
            e = cyc;
            idle(100);
            chk(n_xb == 1 && xb_cyc - e <= 2 && n_sx == 0, "c_mode: 1 to 0 stops at once");
            card.dr_mode = 0;
            wait_coff;
            chk(n_sx == 1 && sx_cyc == db_cyc + 1 && rdb_cur !== W, "c_mode: at a record boundary");
            sd_mode = 1;
            idle(20);
            card.dr_mode = 1;
            produce(2);
            sd_mode = 2;
            e = cyc;
            idle(20);
            card.dr_mode = 0;
            wait_coff;
            idle(2000);
            chk(n_xb == 2 && xb_cyc - e <= 2 && n_sx == 2 && n_ss == 2, "c_mode: 1 to 2, link up, stays shut");
            link(0);
            idle(700);
            chk(n_ss == 3, "c_mode: opens on the outage");
            sd_mode = 1;
            e = cyc;
            i_wait_ss(4);
            chk(n_xb == 3 && xb_cyc - e <= 2 && n_sx == 3 && n_ss == 4 && ss_s0 === W, "c_mode: 2 to 1");
            cnts(0, 0, 0, 0, 4, 0, 0, "c_mode: counters");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task i_wait_ss(input integer n);
        integer i;
        begin
            i = 0;
            while (n_ss < n && i < 20000) begin idle(1); i = i + 1; end
            idle(10);
        end
    endtask

    task c_spill;
        reg [31:0] X, a;
        integer e, i;
        begin
            X = 32'h0001_0000;
            restart(X, 4096);
            sd_mode = 2;
            idle(1000);
            link(0); idle(400); link(1); idle(1000);
            chk(n_ss == 0, "c_spill: 400 down does nothing");
            live(20);
            a = O + 256;
            ack(a);
            ack(a - 128);
            chk(ack_off === a - 128, "c_spill: an older ACK is reported");
            link(0);
            e = cyc;
            idle(700);
            chk(n_ss == 1 && ss_cyc - e >= 500 && ss_cyc - e <= 510, "c_spill: opens after spill_ticks (pin)");
            chk(ss_s0 === a && sb_from === a, "c_spill: from the last ACK");
            link(1); idle(400); link(0); idle(400); link(1);
            e = cyc;
            chk(n_xb == 0, "c_spill: no close before up again for long");
            i = 0;
            while (n_sx < 1 && i < 20000) begin idle(1); i = i + 1; end
            chk(n_xb == 1 && xb_cyc - e >= 500 && xb_cyc - e <= 510, "c_spill: closes after spill_ticks");
            chk(sx_cyc == db_cyc + 1, "c_spill: sess_stop right after rdb_done");
            wait_coff;
            // the ready line: blinking, then down
            for (i = 0; i < 25; i = i + 1) begin esp_ready = ~esp_ready; idle(100); end
            esp_ready = 1;
            idle(1000);
            chk(n_ss == 1, "c_spill: a blinking ready line does nothing");
            live(40);
            O = a + 1024;
            idle(60);
            esp_ready = 0;
            e = cyc;
            idle(700);
            chk(n_ss == 2 && ss_cyc - e >= 500 && ss_cyc - e <= 510, "c_spill: opens after spill_ticks (ready)");
            chk(ss_s0 === O, "c_spill: from oldest_off, past the ACK");
            chk(link_en, "c_spill: ready does not gate link_en");
            esp_ready = 1; idle(400); esp_ready = 0; idle(100); esp_ready = 1;
            e = cyc;
            i = 0;
            while (n_sx < 2 && i < 30000) begin idle(1); i = i + 1; end
            chk(n_xb == 2 && xb_cyc - e >= 500 && xb_cyc - e <= 510, "c_spill: closes again");
            wait_coff;
            cnts(0, 0, 0, 0, 2, 0, 0, "c_spill: counters");
            // enable falling while the timer runs
            link(0); idle(400);
            enable = 0; idle(5); enable = 1;
            e = cyc;
            idle(700);
            chk(n_ss == 3 && ss_cyc - e >= 500 && ss_cyc - e <= 510, "c_spill: enable restarts the timer");
            link(1);
            sd_mode = 0;
            wait_coff;
            spill_ticks = 0;
            sd_mode = 2;
            idle(100);
            link(0);
            e = cyc;
            idle(20);
            chk(n_ss == 4 && ss_cyc - e <= 5, "c_spill: spill_ticks 0");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task c_lost_session(input integer code);    // the writer drops the session
        begin
            @(negedge clk);
            if (code == 12) card.remove;
            else card.error(code);
        end
    endtask

    task c_err;
        integer e;
        begin
            c_block(3);
            chk(rdb_busy && state[18:16] == 2, "c_err: reader B blocked");
            c_lost_session(10);
            e = cyc;
            idle(3);
            chk(n_xb == 1 && xb_cyc - e <= 2 && sd_drain, "c_err: stop and drain");
            idle(500);
            chk(!rdb_busy && !sd_drain && state[18:16] == 0, "c_err: reader B idle again");
            idle(2000);
            chk(n_ss == 1 && n_sx == 0, "c_err: nothing opens until the card is ready");
            cnts(0, 0, 0, 0, 1, 1, 0, "c_err: counted");
            W = W + 640;
            card.make_ready;
            idle(20);
            chk(n_ss == 2 && ss_s0 === W && n_sb == 2, "c_err: a new session at the end of the ring");
            card.dr_mode = 1;
            produce(2);
            idle(300);
            c_lost_session(12);
            idle(500);
            chk(!rdb_busy && !sd_drain, "c_err: removal drained");
            cnts(0, 0, 0, 0, 2, 2, 0, "c_err: removal counted");
            card.make_ready;
            idle(20);
            chk(n_ss == 3, "c_err: and a third");
            cnts(0, 0, 0, 0, 3, 2, 0, "c_err: counters");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task c_err_over(input [8*72-1:0] name);
        begin
            idle(500);
            chk(state[18:16] == 0 && !rdb_busy && !sd_drain && n_ss == 1, name);
            cnts(0, 0, 0, 0, 1, 1, 0, name);
        end
    endtask

    task c_err2;
        integer i;
        begin
            c_block(3);
            enable = 0;
            idle(100);
            chk(state[18:16] == 3, "c_err2: in the tail");
            c_lost_session(8'hFF);
            c_err_over("c_err2: lost in C_TAIL");
            c_block(3);
            sd_mode = 0;
            idle(20);
            chk(state[18:16] == 4, "c_err2: stopping");
            c_lost_session(9);
            c_err_over("c_err2: lost in C_STOP");
            c_block(0);
            card.dr_mode = 0;
            produce(3);
            wait_b(5000);
            sd_mode = 0;
            i = 0;
            while (n_sx < 1 && i < 2000) begin idle(1); i = i + 1; end
            idle(50);
            chk(state[18:16] == 5, "c_err2: closing");
            c_lost_session(11);
            c_err_over("c_err2: lost in C_CLOSE");
            c_block(3);
            sd_mode = 0;
            idle(20);
            card.dr_mode = 2;
            i = 0;
            while (!rdb_done && i < 2000) begin @(negedge clk); i = i + 1; end
            card.error(10);                     // in the clock of rdb_done
            c_err_over("c_err2: lost in the clock of rdb_done");
            chk(n_sx == 0, "c_err2: no sess_stop for a dead session");
        end
    endtask

    task c_dis;
        begin
            c_block(3);
            sd_enable = 0;
            idle(1000);
            chk(n_xb == 1 && !rdb_busy && !sd_drain && state[18:16] == 0 && n_ss == 1, "c_dis: drained");
            cnts(0, 0, 0, 0, 1, 0, 0, "c_dis: not an error");
            sd_enable = 1;
            sd_mode = 0;
        end
    endtask

    // Each thing that must be true before a session opens, one at a time.
    task c_gate(input [8*72-1:0] name);
        begin
            idle(200);
            chk(n_ss == 0 && state[18:16] == 0, name);
        end
    endtask

    task c_ready;
        begin
            restart(32'h0001_0000, 4096);
            ring_ready = 0;
            sd_mode = 1;
            c_gate("c_ready: no ring");
            ring_ready = 1; card.init_busy = 1;
            c_gate("c_ready: the writer is busy");
            card.init_busy = 0; card.card_present = 0;
            c_gate("c_ready: no card");
            card.card_present = 1; card.init_ok = 0;
            c_gate("c_ready: card not started");
            card.init_ok = 1; sd_enable = 0;
            c_gate("c_ready: writer off");
            sd_enable = 1; b_hold = 1;
            c_gate("c_ready: reader B busy");
            b_hold = 0;
            idle(20);
            chk(n_ss == 1 && n_sb == 1 && state[18:16] == 2, "c_ready: then it opens");
            sd_mode = 0;
            wait_coff;
        end
    endtask

    // Mode 2: the link is up again for long while the tail is still running.
    task c_tail2;
        reg [31:0] X;
        integer i;
        begin
            X = 32'h0001_0000;
            restart(X, 4096);
            spill_ticks = 50;
            sd_mode = 2;
            link(0);
            idle(300);
            chk(n_ss == 1, "c_tail2: open");
            card.dr_mode = 1;
            drops(10);
            link(1);
            enable = 0;
            idle(100);
            enable = 1;
            idle(600);
            chk(state[18:16] == 3 && n_xb == 0 && n_sx == 0, "c_tail2: the tail is not cut short");
            card.dr_mode = 0;
            i = 0;
            while (n_xb < 1 && i < 30000) begin idle(1); i = i + 1; end
            chk(n_xb == 1 && xb_cur === W, "c_tail2: stop only at end_off");
            wait_coff;
            chk(carded(X, 10) && n_sx == 1 && n_ss == 1, "c_tail2: every record on the card");
            sd_mode = 0;
        end
    endtask

    // A change of mode while the tail is held up ends it at once.
    task c_tail3;
        integer e;
        begin
            restart(32'h0001_0000, 4096);
            sd_mode = 1;
            idle(20);
            card.dr_mode = 1;
            produce(5);
            enable = 0;
            idle(100);
            chk(state[18:16] == 3 && n_xb == 0 && n_sx == 0, "c_tail3: in the tail");
            sd_mode = 0;
            e = cyc;
            idle(20);
            chk(n_xb == 1 && xb_cyc - e <= 2 && n_sx == 0, "c_tail3: a mode change ends the tail");
            card.dr_mode = 0;
            wait_coff;
            chk(n_sx == 1 && sx_cyc == db_cyc + 1 && !sess_open && n_ss == 1, "c_tail3: closed");
        end
    endtask

    // ======================================================= TIME and STATUS
    task t_time;
        integer i, t0;
        reg [15:0] ms;
        begin
            restart(32'h0001_0000, 4096);
            t0 = n_tl;
            for (i = 0; i < 4; i = i + 1) begin
                ms = (i == 0) ? 16'd0 : (i == 1) ? 16'd999 : (i == 2) ? 16'd1000 : 16'hFFFF;
                while (e_req || e_valid) @(negedge clk);
                @(negedge clk);
                time_stb = 1; emg_kick = 1;
                time_unix_s = 32'h6500_0000 + i; time_ms = ms; time_tick = tick - 96 - i;
                @(negedge clk);
                time_stb = 0; emg_kick = 0;
                idle(400);
            end
            chk(n_tl - t0 == 4 && !tm_req && !tm_valid, "t_time: four records");
            enable = 0;
            idle(5);
            time_msg(32'h6600_0000, 5, tick);
            idle(300);
            chk(n_tl - t0 == 4 && !tm_req && n_ignored == 0, "t_time: none while off, not counted");
            enable = 1;
            while (e_req || e_valid) @(negedge clk);
            emg_hold = 1; emg_kick = 1;
            idle(1);
            emg_kick = 0;
            idle(100);
            time_msg(32'h6700_0000, 1, tick - 50);
            idle(40);
            time_msg(32'h6700_0001, 2, tick - 50);
            idle(40);
            chk(tm_req && n_tl - t0 == 5 && n_ignored == 1, "t_time: the second finds it waiting");
            enable = 0;
            idle(300);
            chk(tm_req, "t_time: request held when enable falls");
            emg_hold = 0;
            idle(400);
            chk(!tm_req && !tm_valid, "t_time: sent");
        end
    endtask

    reg [31:0] u_base, u_ref;

    task u_open(input [31:0] when_t, input [31:0] want, input [8*72-1:0] name);
        integer i;
        begin
            i = 0;
            while (tick !== when_t && i < 1_000_000) begin @(negedge clk); i = i + 1; end
            sd_mode = 1;
            idle(20);
            if (sess_unix_s !== want) $display("        sess_unix_s %h, expected %h", sess_unix_s, want);
            chk(sd_mode == 1 && ss_cyc > 0 && state[18:16] == 2 && ss_unix === want
                && sess_unix_s === want, name);
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task t_unix;
        reg [31:0] tt;
        begin
            restart(32'h0001_0000, 4096);
            u_open(tick + 10, 0, "t_unix: no TIME yet, 0");
            chk(!state[23], "t_unix: time not known");
            tt = tick - 20000;
            u_base = 32'h7000_0000;
            u_ref = tt - 500 * 96;
            time_msg(u_base, 500, tt);
            idle(10);
            chk(state[23], "t_unix: time known");
            u_open(u_ref + 96000 - 40, u_base, "t_unix: just before a second");
            u_open(u_ref + 2 * 96000 + 40, u_base + 2, "t_unix: just after a second");
            u_open(u_ref + 3 * 96000 + 48000, u_base + 3, "t_unix: 2.5 s later");
            // an earlier time replaces the clock; ms over 999 counts as 999
            tt = tick - 200;
            u_base = 32'h0000_1000;
            u_ref = tt - 999 * 96;
            time_msg(u_base, 16'hFFFF, tt);
            idle(10);
            u_open(u_ref + 2 * 96000 - 40, u_base + 1, "t_unix: earlier message, ms 65535, before");
            u_open(u_ref + 3 * 96000 + 40, u_base + 3, "t_unix: after");
            // across a wrap of tick
            tick = 32'hFFFF_0000;
            idle(5);
            tt = tick - 200;
            u_base = 32'h7100_0000;
            u_ref = tt - 250 * 96;
            time_msg(u_base, 250, tt);
            idle(10);
            u_open(u_ref + 96000 - 40, u_base, "t_unix: tick wraps, before");
            u_open(u_ref + 2 * 96000 + 40, u_base + 2, "t_unix: tick wrapped, after");
        end
    endtask

    task s_period;
        integer s0, t0;
        reg [31:0] v;
        begin
            restart(32'h0001_0000, 4096);
            enable = 0;
            idle(20);
            status_period = 3000;
            idle(100);
            $fwrite(flst, "G bb8\n");
            st_since = 0; st_gap_bad = 0; st_gap_want = 3000;
            enable = 1;
            v = tick;
            idle(3000 * 20 + 100);
            chk(st_since == 20 && first_st_tcap === v + 2999, "s_period: first one period after enable");
            chk(st_gap_bad == 0, "s_period: exactly 3000 apart");
            $fwrite(flst, "G 0\n");
            st_gap_want = 0;
            status_period = 0;
            idle(200);
            s0 = n_sl;
            idle(20000);
            chk(n_sl == s0, "s_period: 0 is never");
            status_period = 1;
            idle(3000);
            chk(n_sl - s0 > 20, "s_period: 1 is as fast as rec_mux");
            status_period = 100000;
            idle(500);
            s0 = n_sl;
            status_period = 200;
            idle(400);
            chk(n_sl - s0 >= 2, "s_period: a shorter period at once");
            status_period = 0;
            idle(300);
            while (e_req || e_valid) @(negedge clk);
            emg_hold = 1; emg_kick = 1;
            idle(1);
            emg_kick = 0;
            idle(50);
            status_period = 50;
            idle(200);
            s0 = n_sl;
            enable = 0;
            idle(400);
            chk(st_req && n_sl == s0, "s_period: request held when enable falls");
            emg_hold = 0;
            idle(400);
            chk(!st_req && !st_valid, "s_period: sent");
        end
    endtask

    task s_words;
        integer i;
        begin
            restart(32'h0001_0000, 4096);
            status_period = 300;
            for (i = 0; i < 60; i = i + 1) begin
                live_drops = $random(seed);
                ring_drops = $random(seed);
                sd_sector = $random(seed);
                emg_overruns = $random(seed);
                ring_chips = rnd(4);
                ring_half = rnd(2);
                ring_tested = rnd(2);
                ring_test_fail = rnd(4);
                ring_ready = (rnd(4) != 0);
                esp_ready = rnd(2);
                link_pin = rnd(2);
                if (i % 7 == 3) ack(W);
                if (i % 9 == 4) drops(2);
                if (i % 11 == 5) rng(W - 256, W);
                idle(250 + rnd(100));
            end
            // bits high in one place and low in another
            O = 32'h0000_0000;
            restart(32'h0001_0000, 32'h0001_0000);
            status_period = 100;
            idle(400);
            restart(M64, 0);
            status_period = 100;
            live_drops = 0; ring_drops = 0; sd_sector = 0; emg_overruns = 0;
            idle(400);
            live_drops = 32'hFFFF_FFFF; ring_drops = 32'hFFFF_FFFF;
            sd_sector = 32'hFFFF_FFFF; emg_overruns = 32'hFFFF_FFFF;
            O = 32'hFFFF_FFFF; W = 32'hFFFF_FFFF;     // no record boundary: coverage only
            idle(400);
            status_period = 0;
        end
    endtask

    task x_clear;
        reg [31:0] f, t, a;
        integer i;
        begin
            restart(32'h0001_0000, 4096);
            sd_mode = 1;
            idle(20);
            card.error(10);
            idle(500);
            sd_mode = 0;
            card.make_ready;
            link(0);
            drops(4);
            rng(O - 128, W);
            rng(O - 64, W);
            rng(W, W);
            ack(W - 192);
            live(2);
            O = bf_from + 64;
            idle(60);
            chk(backfill_lost != 0 && n_ranges != 0 && n_replaced != 0 && n_clipped != 0
                && n_sess != 0 && n_sess_err != 0 && n_ignored != 0, "x_clear: everything counted");
            f = bf_from; t = bf_to; a = ack_off;
            ring_ready = 0;
            drop(W);
            i = 0;
            while (!dut.cut_v && i < 100) begin @(negedge clk); i = i + 1; end
            clear = 1;                          // in the clock of the increment
            @(negedge clk); clear = 0;
            idle(20);
            cnts(0, 0, 0, 0, 0, 0, 0, "x_clear: all counters zero");
            chk(bf_pending && bf_from === f && bf_to === t && ack_off === a, "x_clear: range and ACK kept");
        end
    endtask

    // ========================================================= random runs
    localparam integer GAP = 100;
    reg        prod_on = 0;
    integer    n_prod = 0;
    reg [31:0] ring_size = 32'h0010_0000;

    // the producer and the ring
    initial forever begin
        @(negedge clk);
        if (prod_on) begin
            if (link_en && esp_ready) on_live[idx(W)] = 1'b1;
            else begin live_drop = 1; drop_off = W; drop_len = 64; end
            @(negedge clk); live_drop = 0;
            repeat (59) @(negedge clk);
            W = W + 64;
            n_prod = n_prod + 1;
            if (W - O > ring_size) O = O + 4096;
            repeat (GAP - 61) @(negedge clk);
        end
    end

    function complete(input integer i);
        complete = on_live[i] || cnt_a[i] != 0;
    endfunction

    task finish_run;
        integer i;
        begin
            prod_on = 0;
            idle(2 * GAP);
            link_pin = 0; esp_ready = 1;
            wait_idle(600000);
            i = 0;
            if (sd_mode == 1) wait_b(600000);
            idle(100);
        end
    endtask

    integer run_sessions = 0;

    task random_run(input integer run, input [31:0] base);
        integer i, ack_i, ev, n, ok_all, ok_card;
        reg [31:0] f, t, lo, a;
        begin
            restart(base, 0);
            rate_a = 25; rate_b = 25;
            status_period = 5000;
            spill_ticks = 500;
            sd_mode = (run == 1) ? 2'd1 : 2'd2;
            idle(20);
            n_prod = 0;
            ack_i = 0;
            prod_on = 1;
            while (n_prod < 8100) begin
                idle(40 + rnd(4000));
                ev = rnd(run == 2 ? 7 : 6);
                if (ev <= 1) link_pin = rnd(2);
                else if (ev == 2) esp_ready = rnd(2);
                else if (ev == 3) begin
                    lo = base;
                    n = (W - lo) >> 6;
                    if (n > 4) begin
                        f = lo + 64 * rnd(n);
                        t = f + 64 * (1 + rnd(200));
                        if ($signed(t - W) > 0) t = W;
                        if ($signed(t - f) > 0) begin
                            range_stb = 1; range_from = f; range_to = t;
                            @(negedge clk); range_stb = 0;
                        end
                    end
                end else if (ev == 4) begin
                    while (ack_i < NMAP - 1 && complete(ack_i)) ack_i = ack_i + 1;
                    a = base + 64 * ack_i;
                    if ($signed(a - W) > 0) a = W;
                    ack_stb = 1; ack_msg_off = a;
                    @(negedge clk); ack_stb = 0;
                end else if (ev == 5) begin
                    time_msg($random(seed), rnd(1000), tick - rnd(200));
                end else if (sess_open) begin
                    @(negedge clk);
                    card.error(10);
                    idle(500);
                    card.make_ready;
                end
            end
            finish_run;
            ok_all = 1; ok_card = 1;
            n = (W - base) >> 6;
            for (i = 0; i < n; i = i + 1) begin
                if (!complete(i)) ok_all = 0;
                if (on_card[i] !== 1'b1) ok_card = 0;
            end
            $display("  run %0d: %0d records, %0d dropped ranges, %0d sessions", run, n, n_ranges, n_sess);
            chk(n >= 8000 && ok_all == 1, "r_all: every record sent live or by A");
            chk(backfill_lost === 0, "r_lost: nothing lost");
            chk(!bf_pending && !q_pending && !state[5] && !a_busy, "r_idle: nothing pending");
            if (run == 1) chk(ok_card == 1 && n_ss == 1, "r_card: every record on the card");
            else run_sessions = n_sess;
            sd_mode = 0;
            wait_coff;
        end
    endtask

    task small_ring_run(input [31:0] base);
        integer i, n, missing, unexplained;
        begin
            ring_size = 32'd16384;
            restart(base, 0);
            rate_a = 80;                        // slow: the ring overtakes a backfill
            status_period = 5000;
            skip_sum = 0; cut_sum = 0; cut_bad = 0;
            cut_model = 1;
            n_prod = 0;
            prod_on = 1;
            while (n_prod < 4000) begin
                link_pin = 1;
                idle(rnd(3) == 0 ? 3000 + rnd(5000) : 28000 + rnd(30000));
                link_pin = 0;
                idle(1000 + rnd(12000));
            end
            finish_run;
            cut_model = 0;
            missing = 0; unexplained = 0;
            n = (W - base) >> 6;
            for (i = 0; i < n; i = i + 1)
                if (!complete(i)) begin
                    missing = missing + 1;
                    if (!lost_map[i]) unexplained = unexplained + 1;
                end
            $display("  run 3: %0d records, %0d missing, skipped %0d bytes, cut %0d bytes",
                     n, missing, skip_sum, cut_sum);
            chk(missing > 0 && skip_sum > 0 && cut_sum > 0, "r3: both kinds of loss happened");
            chk(unexplained == 0, "r3: every missing record was reported lost");
            chk(backfill_lost === skip_sum + cut_sum, "r3: backfill_lost is their sum");
            chk(cut_bad == 0, "r3: cuts only behind oldest_off");
            chk(!bf_pending && !state[5], "r3: nothing pending");
            ring_size = 32'h0010_0000;
        end
    endtask

    // ================================================================= main
    integer i, q0, x0;

    initial begin
        #100_000_000;
        $fatal(1, "watchdog");
    end

    initial begin
        seed = SEED;
        if (!$value$plusargs("outdir=%s", outdir)) outdir = ".";
        fbin = $fopen({outdir, "/tb_rev1_stream_ctrl.bin"}, "wb");
        flst = $fopen({outdir, "/tb_rev1_stream_ctrl.lst"}, "w");
        if (fbin == 0 || flst == 0) $fatal(1, "cannot open the output files");
        for (i = 0; i < 5; i = i + 1) begin in_or[i] = 0; in_and[i] = 32'hFFFF_FFFF; end
        zero_counts;
        clear_maps;
        idle(5);
        mux_rst_n = 1;
        idle(5);

        for (pass_no = 1; pass_no <= 2; pass_no = pass_no + 1) begin
            b_one; b_lim; b_burst; b_during; b_edge; b_down; b_flap;
            k_behind; k_in; k_ahead; k_run; k_empty; k_emptyr; k_bad;
            b_range; b_same; b_empty; b_old; b_end; b_age; b_skip; b_noring; b_flush;
            b_long; b_dis;
            b_len; b_block(0); b_block(1); b_block2;
        end
        pass_no = 1;

        l_src;
        c_off; c_rec; c_ign; c_tail; c_mode; c_spill; c_err; c_err2; c_dis; c_ready; c_tail2; c_tail3;
        t_time; t_unix; s_period; s_words; x_clear;

        q0 = qrises; x0 = total_stops;
        random_run(1, 32'h0001_0000);
        pass_no = 2;
        random_run(2, 32'd0 - 32'd256000);
        chk(total_stops - x0 >= 10, "r_cover: at least 10 runs of A stopped");
        chk(qrises - q0 >= 5, "r_cover: at least 5 ranges queued");
        chk(run_sessions >= 3, "r_cover: at least 3 spill sessions");
        small_ring_run(32'd0 - 32'd128000);
        pass_no = 1;

        // ------------------------------------------------------------- the end
        enable = 0; status_period = 0; sd_mode = 0;
        idle(2000);
        chk(&cov_or && !(|cov_and), "s_words: every state bit both ways");
        chk((&in_or[0]) && (&in_or[1]) && (&in_or[2]) && (&in_or[3]) && (&in_or[4])
            && !(|in_and[0]) && !(|in_and[1]) && !(|in_and[2]) && !(|in_and[3]) && !(|in_and[4]),
            "s_words: every STATUS input bit both ways");
        chk(rd_a.breach == 0 && rd_b.breach == 0 && card.breach == 0, "m_breach");
        chk(m_strobe == 0, "m_strobe");
        chk(m_off == 0, "m_off");
        chk(m_src == 0, "m_src");
        chk(m_bf == 0, "m_bf");

        $fwrite(flst, "E %0h %0h\n", n_tl, n_sl);
        $fclose(flst);
        $fclose(fbin);

        $display("%0d checks, %0d errors, %0d TIME and %0d STATUS records, %0d clocks",
                 checks, errors, n_tl, n_sl, cyc);
        if (errors == 0 && checks == EXPECTED_CHECKS) $display("ALL CHECKS PASSED");
        else $fatal(1, "wrong number of checks: %0d, expected %0d", checks, EXPECTED_CHECKS);
        $finish;
    end

endmodule

// ----------------------------------------------------------------------------
// sc_reader -- what ring_rd does at its ports, with 64-byte records.
// A record takes `rate` clocks while gate is high. With gate low in mid-record
// the reader stays busy, also after a stop.
// ----------------------------------------------------------------------------
module sc_reader #(
    parameter IS_A = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        stop,
    input  wire [31:0] from_off,
    input  wire [31:0] to_off,
    input  wire        follow,
    input  wire        gate,
    input  wire [31:0] rate,
    input  wire [31:0] wr_done_off,
    input  wire [31:0] oldest_off,
    output reg         busy,
    output reg         done,
    output reg  [31:0] cur,
    output reg         skip,
    output reg  [31:0] skip_from,
    output reg  [31:0] skip_to,
    output reg         sent,
    output reg  [31:0] sent_off
);
    integer    breach = 0;
    integer    skip_n = 0;                  // records to skip, set by the bench
    integer    timer = 0;
    reg [31:0] to_q;
    reg        follow_q, stop_q;

    task misuse(input [8*40-1:0] what);
        begin
            breach = breach + 1;
            $display("  breach: reader %0s: %0s at %0t", IS_A ? "A" : "B", what, $time);
        end
    endtask

    task jump(input [31:0] target);
        reg [31:0] t;
        begin
            t = target;
            if (!follow_q && $signed(t - to_q) > 0) t = to_q;
            skip <= 1'b1; skip_from <= cur; skip_to <= t; cur <= t;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            busy <= 0; done <= 0; cur <= 0; skip <= 0; skip_from <= 0; skip_to <= 0;
            sent <= 0; sent_off <= 0; timer <= 0; stop_q <= 0; follow_q <= 0; to_q <= 0;
        end else begin
            done <= 0; skip <= 0; sent <= 0;
            if (start && busy) misuse("start while busy");
            if (start && stop) misuse("start with stop");
            if (IS_A && start) begin
                if ($signed(from_off - wr_done_off) >= 0) misuse("from not behind wr_done_off");
                if ($signed(to_off - wr_done_off) > 0)    misuse("to ahead of wr_done_off");
                if ($signed(to_off - from_off) <= 0)      misuse("to not ahead of from");
            end
            if (stop && busy) stop_q <= 1;
            if (start && !stop && !busy) begin
                busy <= 1; cur <= from_off; to_q <= to_off; follow_q <= follow;
                stop_q <= 0; timer <= 0;
            end else if (busy && !skip) begin
                if (timer == 0) begin
                    if (stop_q || stop || (!follow_q && $signed(cur - to_q) >= 0)) begin
                        busy <= 0; done <= 1; stop_q <= 0;
                    end else if (cur[5:0] != 0) begin
                        jump({cur[31:6] + 26'd1, 6'd0});
                    end else if ($signed(oldest_off - cur) > 128) begin
                        jump(oldest_off);
                    end else if (skip_n != 0) begin
                        jump(cur + 64 * skip_n);
                        skip_n = 0;
                    end else if ($signed(wr_done_off - cur) >= 64) begin
                        timer <= 1;
                    end
                end else if (gate) begin
                    if (timer >= rate) begin
                        cur <= cur + 32'd64; sent <= 1; sent_off <= cur; timer <= 0;
                    end else begin
                        timer <= timer + 1;
                    end
                end
            end
        end
    end
endmodule

// ----------------------------------------------------------------------------
// sc_card -- what sd_spi_writer does at its ports.
// sess_open one clock after a good sess_start; d_ready low for 200 clocks (the
// header), then random; sess_open falls 300 clocks after a sess_stop.
// ----------------------------------------------------------------------------
module sc_card (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       sd_enable,
    input  wire       sess_start,
    input  wire       sess_stop,
    input  wire       rdb_start,
    input  wire       rdb_busy,
    output reg        card_present,
    output reg        init_ok,
    output wire       busy,
    output reg        sess_open,
    output reg  [7:0] err_code,
    output reg        d_ready
);
    integer breach = 0;
    integer hdr = 0, closing = 0;
    integer dr_mode = 0;                    // 0 random, 1 low, 2 high
    integer seed = 77;
    reg     ignore_next = 0;
    reg     init_busy = 0;                  // card start-up: busy with no session

    assign busy = sess_open || init_busy;

    task misuse(input [8*40-1:0] what);
        begin
            breach = breach + 1;
            $display("  breach: card: %0s at %0t", what, $time);
        end
    endtask

    task error(input integer code);         // call on a falling edge
        begin
            err_code = code; init_ok = 0; sess_open = 0; closing = 0; d_ready = 0;
        end
    endtask

    task remove;
        begin
            error(12);
            card_present = 0;
        end
    endtask

    task make_ready;
        begin
            card_present = 1; init_ok = 1; err_code = 0;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            card_present = 1; init_ok = 1; sess_open <= 0; err_code = 0; d_ready <= 0;
            hdr = 0; closing = 0; ignore_next = 0;
        end else begin
            if (rdb_start && !sess_open) misuse("rdb_start with no session");
            if (sess_stop) begin
                if (!sess_open) misuse("sess_stop with no session");
                if (rdb_busy)   misuse("sess_stop while reader B is busy");
                if (sess_open && closing == 0) closing = 301;
            end
            if (sess_open && !sd_enable && closing == 0) closing = 301;
            if (closing > 0) begin
                closing = closing - 1;
                if (closing == 0) sess_open <= 0;
            end
            d_ready <= 0;
            if (sess_open && closing == 0) begin
                if (hdr > 0) hdr = hdr - 1;
                else d_ready <= (dr_mode == 2) || (dr_mode == 0 && ({$random(seed)} % 4) != 0);
            end
            if (sess_start) begin
                if (ignore_next) ignore_next = 0;
                else if (!(sd_enable && card_present && init_ok && err_code == 0 && !busy))
                    misuse("sess_start when not ready");
                else begin
                    sess_open <= 1; hdr = 200; closing = 0;
                end
            end
        end
    end
endmodule

`default_nettype wire
