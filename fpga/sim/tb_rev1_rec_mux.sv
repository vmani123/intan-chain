// ============================================================================
// tb_rev1_rec_mux.sv -- four sources fight for one record stream. Does every
// record come out whole, in priority order, and as the source ordered it?
// ----------------------------------------------------------------------------
// The sources live in this bench as arrays, one entry per source, with a queue
// of record orders each. What matters about them:
//
//   GARBAGE WHEN IDLE. A source with nothing on offer drives random values on
//   every field, on s_valid and on s_data. A multiplexer that reads a field too
//   late, or a byte from the wrong source, then produces a wrong record.
//
//   FIELDS THAT CHANGE AFTER THE GRANT. For about half the records the header
//   fields turn to garbage once s_gnt has been seen. DESIGN 4.2 asks a source
//   to hold them, but the multiplexer is meant to use its own copies only.
//
//   PAUSES. A source may hold s_valid low anywhere in its payload, and drives
//   garbage on s_data while it does.
//
// The bytes of the stream go to a file and tools/rev1/record.py compares them
// with an expectation file written from the orders, not from the DUT. The bench
// itself checks what a file cannot show: clocks, handshakes and port stability.
// Stimulus changes on the falling edge, everything is sampled on the rising one.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_rec_mux;

    parameter integer SEED = 1;
    localparam integer N_CHECKS = 31;
    localparam integer QD = 128;               // orders per source queue

    integer errors = 0;
    integer checks = 0;

    task automatic chk(input cond, input [8*60-1:0] name);
        begin
            checks = checks + 1;
            if (cond) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s", name); end
        end
    endtask

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst_n   = 1'b0;
    reg seq_clr = 1'b0;

    reg  [3:0]   s_req   = 4'd0;
    reg  [31:0]  s_type  = 0;
    reg  [31:0]  s_flags = 0;
    reg  [63:0]  s_nch   = 0;
    reg  [127:0] s_tcap  = 0;
    reg  [35:0]  s_plen  = 0;
    reg  [3:0]   s_valid = 4'd0;
    reg  [31:0]  s_data  = 0;
    wire [3:0]   s_gnt;
    wire [3:0]   s_ready;

    wire         prs_valid, prs_sop, prs_eop;
    wire [7:0]   prs_data;
    wire [10:0]  prs_len;
    wire [31:0]  prs_off;
    wire [31:0]  emg_seq;

    rec_mux #(.NSRC(4)) dut (
        .clk(clk), .rst_n(rst_n), .seq_clr(seq_clr),
        .s_req(s_req), .s_type(s_type), .s_flags(s_flags), .s_nch(s_nch),
        .s_tcap(s_tcap), .s_plen(s_plen), .s_gnt(s_gnt), .s_valid(s_valid),
        .s_ready(s_ready), .s_data(s_data),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop),
        .prs_eop(prs_eop), .prs_len(prs_len), .prs_off(prs_off),
        .emg_seq(emg_seq));

    // ------------------------------------------------------------------ sources
    // order queues, index {source, slot}
    reg [7:0]  q_type  [0:4*QD-1];
    reg [7:0]  q_flags [0:4*QD-1];
    reg [15:0] q_nch   [0:4*QD-1];
    reg [31:0] q_tcap  [0:4*QD-1];
    integer    q_plen  [0:4*QD-1];
    integer    q_pause [0:4*QD-1];             // eighths of the clocks held off
    integer    q_gap   [0:4*QD-1];
    reg        q_long  [0:4*QD-1];             // 1000-clock pause after byte 100
    reg        q_clr   [0:4*QD-1];             // raise seq_clr with s_req

    integer head [0:3];
    integer tail [0:3];

    localparam integer S_IDLE = 0, S_REQ = 1, S_SEND = 2;
    integer    st    [0:3];
    reg [7:0]  o_type  [0:3];
    reg [7:0]  o_flags [0:3];
    reg [15:0] o_nch   [0:3];
    reg [31:0] o_tcap  [0:3];
    integer    o_plen  [0:3];
    integer    o_pause [0:3];
    reg        o_long  [0:3];
    reg        o_scram [0:3];                  // change the fields after the grant
    integer    o_recno [0:3];
    integer    k       [0:3];                  // payload bytes taken
    integer    gap_left[0:3];
    integer    hold    [0:3];                  // clocks left of the long pause
    integer    recno   [0:3];
    reg        took    [0:3];
    reg        gap_loaded [0:3];

    integer seed;
    reg     clr_pulse = 1'b0;                 // control asks for one seq_clr clock
    reg     rec_cut [0:3];                    // the monitor saw this source's record end
    integer phase = 0;
    integer ordered = 0;
    integer long_pauses = 0;

    function automatic integer rnd(input integer n);
        rnd = {$random(seed)} % n;     // $random: Vivado's $random(seed) never moves the seed
    endfunction

    function automatic [7:0] pbyte(input integer src, input integer rec, input integer n);
        pbyte = n * 37 + rec * 11 + src * 71;
    endfunction

    // one order; dev is the sensor device, used by source 1 only
    task automatic push(input integer src, input integer plen, input integer pause,
                        input integer gap, input integer dev);
        integer a;
        begin
            if (tail[src] - head[src] >= QD) $fatal(1, "order queue full");
            a = src * QD + (tail[src] % QD);
            case (src)
                0: begin
                    q_type[a]  = rnd(2) ? 8'd2 : 8'd0;
                    q_flags[a] = rnd(8);
                    q_nch[a]   = $random(seed);
                end
                1: begin q_type[a] = 8'd3; q_flags[a] = 8'd0; q_nch[a] = dev[15:0]; end
                2: begin q_type[a] = 8'd4; q_flags[a] = 8'd0; q_nch[a] = 16'd0; end
                default: begin q_type[a] = 8'd5; q_flags[a] = 8'd0; q_nch[a] = 16'd0; end
            endcase
            q_tcap[a]  = $random(seed);
            q_plen[a]  = plen;
            q_pause[a] = pause;
            q_gap[a]   = gap;
            q_long[a]  = 1'b0;
            q_clr[a]   = 1'b0;
            tail[src]  = tail[src] + 1;
            ordered    = ordered + 1;
        end
    endtask

    integer i, a;
    always @(negedge clk) begin : sources
        seq_clr = 1'b0;
        if (clr_pulse) begin seq_clr = 1'b1; clr_pulse = 1'b0; end

        for (i = 0; i < 4; i = i + 1) begin
            if (!rst_n) begin
                st[i] = S_IDLE; took[i] = 1'b0; hold[i] = 0; gap_loaded[i] = 1'b0;
            end

            // what happened in the clock that just ended
            if (st[i] == S_SEND) begin
                if (took[i]) k[i] = k[i] + 1;
                if (k[i] >= o_plen[i]) st[i] = S_IDLE;      // also length 0
                else if (rec_cut[i]) st[i] = S_IDLE;        // record ended without it
            end
            took[i]    = 1'b0;
            rec_cut[i] = 1'b0;

            if (st[i] == S_IDLE && rst_n && head[i] != tail[i]) begin
                a = i * QD + (head[i] % QD);
                if (!gap_loaded[i]) begin gap_left[i] = q_gap[a]; gap_loaded[i] = 1'b1; end
                if (gap_left[i] > 0) gap_left[i] = gap_left[i] - 1;
                else begin
                    st[i]      = S_REQ;
                    o_type[i]  = q_type[a];
                    o_flags[i] = q_flags[a];
                    o_nch[i]   = q_nch[a];
                    o_tcap[i]  = q_tcap[a];
                    o_plen[i]  = q_plen[a];
                    o_pause[i] = q_pause[a];
                    o_long[i]  = q_long[a];
                    o_scram[i] = rnd(2);
                    o_recno[i] = recno[i];
                    recno[i]   = recno[i] + 1;
                    k[i]       = 0;
                    head[i]    = head[i] + 1;
                    gap_loaded[i] = 1'b0;
                    if (q_clr[a]) seq_clr = 1'b1;
                end
            end

            // drive this clock
            if (st[i] == S_REQ && s_gnt[i]) begin
                st[i]    = S_SEND;
                s_req[i] = 1'b0;
            end

            if (st[i] == S_IDLE) begin
                s_req[i]           = 1'b0;
                s_type [i*8  +: 8]  = $random(seed);
                s_flags[i*8  +: 8]  = $random(seed);
                s_nch  [i*16 +: 16] = $random(seed);
                s_tcap [i*32 +: 32] = $random(seed);
                s_plen [i*9  +: 9]  = $random(seed);
                s_valid[i]          = $random(seed);
                s_data [i*8  +: 8]  = $random(seed);
            end else begin
                if (st[i] == S_REQ) s_req[i] = 1'b1;
                s_type [i*8  +: 8]  = o_type[i];
                s_flags[i*8  +: 8]  = o_flags[i];
                s_nch  [i*16 +: 16] = o_nch[i];
                s_tcap [i*32 +: 32] = o_tcap[i];
                s_plen [i*9  +: 9]  = o_plen[i];
                if (st[i] == S_SEND && o_scram[i]) begin
                    s_type [i*8  +: 8]  = $random(seed);
                    s_flags[i*8  +: 8]  = $random(seed);
                    s_nch  [i*16 +: 16] = $random(seed);
                    s_tcap [i*32 +: 32] = $random(seed);
                    s_plen [i*9  +: 9]  = $random(seed);
                end

                if (o_long[i] && k[i] == 101) begin
                    hold[i] = 1000; o_long[i] = 1'b0; long_pauses = long_pauses + 1;
                end
                if (o_plen[i] == 0)   s_valid[i] = $random(seed);
                else if (hold[i] > 0) begin s_valid[i] = 1'b0; hold[i] = hold[i] - 1; end
                else                  s_valid[i] = (rnd(8) >= o_pause[i]);
                if (s_valid[i] && o_plen[i] != 0) s_data[i*8 +: 8] = pbyte(i, o_recno[i], k[i]);
                else                              s_data[i*8 +: 8] = $random(seed);
            end
        end
    end

    // ------------------------------------------------------------------ monitor
    integer fd = 0, fe = 0;
    integer cycle = 0;

    // violations and traffic, one pair per continuous check
    integer v_onehot = 0, v_greq = 0, v_prio = 0, v_owner = 0, v_count = 0;
    integer v_sop = 0, v_time = 0, v_b2b = 0, v_frame = 0, v_len = 0;
    integer v_stable = 0, v_off = 0, v_emg = 0, v_period = 0;
    integer n_gnt = 0, n_sop = 0, n_eop = 0, n_ready = 0, n_timed = 0, n_b2b = 0;
    integer n_gaps = 0, n_emg = 0, n_period = 0, n_pauses = 0, n_in_rec = 0;

    reg measure_len = 1'b0;                    // phases without pauses
    reg measure_period = 1'b0;

    reg        in_rec = 1'b0;
    integer    owner = -1;
    integer    cur_plen = 0;
    integer    taken [0:3];
    reg [3:0]  req_prev = 4'd0;
    reg        gnt_prev = 1'b0, eop_req_prev = 1'b0, clr_prev = 1'b0;
    integer    gnt_cycle = 0, last_gnt_cycle = -1;
    integer    eop_cycle = 0;              // last record finished, for the wait loops
    integer    nbytes = 0;
    reg [10:0] len_at_sop;
    reg [31:0] off_at_sop;
    reg [31:0] bench_off = 0;
    reg        paused = 1'b0;

    reg [31:0] c_emg = 0, c_s0 = 0, c_s1 = 0, c_time = 0, c_stat = 0;

    integer    glog [0:2047];
    integer    nlog = 0;

    reg [6:0]  len_seen [0:3];
    reg [15:0] pair_seen = 16'd0;

    // records checked on the ports only
    reg [31:0] first_off_after = 32'hFFFF_FFFF;
    reg [31:0] first_seq_after = 32'hFFFF_FFFF;
    reg        watch_first = 1'b0;
    integer    port_pos = 0;
    reg        wrapped = 1'b0;

    integer j, g, m;
    reg [31:0] seqv;

    function automatic integer len_index(input integer n);
        case (n)
            0: len_index = 0;
            1: len_index = 1;
            2: len_index = 2;
            3: len_index = 3;
            4: len_index = 4;
            255: len_index = 5;
            256: len_index = 6;
            default: len_index = -1;
        endcase
    endfunction

    always @(posedge clk) begin : monitor
        cycle = cycle + 1;
        if (!rst_n) begin
            in_rec = 1'b0; owner = -1; req_prev = 4'd0; gnt_prev = 1'b0;
            eop_req_prev = 1'b0; clr_prev = 1'b0; bench_off = 0; paused = 1'b0;
            c_emg = 0; c_s0 = 0; c_s1 = 0; c_time = 0; c_stat = 0;
            last_gnt_cycle = -1;
        end else begin
            for (j = 0; j < 4; j = j + 1)
                for (m = 0; m < 4; m = m + 1)
                    if (j != m && s_req[j] && s_req[m]) pair_seen[j*4+m] = 1'b1;

            // ---- emg_seq, before this clock's grant is counted ----
            if (s_gnt === 4'd0 && !clr_prev) begin
                n_emg = n_emg + 1;
                if (emg_seq !== c_emg) v_emg = v_emg + 1;
            end

            // ---- grant ----
            if ((s_gnt & (s_gnt - 4'd1)) !== 4'd0) v_onehot = v_onehot + 1;
            if (eop_req_prev) begin
                n_b2b = n_b2b + 1;
                if (s_gnt === 4'd0) v_b2b = v_b2b + 1;
            end
            if (s_gnt !== 4'd0) begin
                n_gnt = n_gnt + 1;
                g = s_gnt[0] ? 0 : s_gnt[1] ? 1 : s_gnt[2] ? 2 : 3;
                if (!req_prev[g]) v_greq = v_greq + 1;
                for (j = 0; j < g; j = j + 1)
                    if (req_prev[j]) v_prio = v_prio + 1;
                owner     = g;
                cur_plen  = o_plen[g];
                taken[g]  = 0;
                gnt_cycle = cycle;
                if (measure_period && last_gnt_cycle >= 0) begin
                    n_period = n_period + 1;
                    if (cycle - last_gnt_cycle != 285) v_period = v_period + 1;
                end
                last_gnt_cycle = cycle;
                if (nlog < 2048) begin glog[nlog] = g; nlog = nlog + 1; end
                if (len_index(cur_plen) >= 0) len_seen[g][len_index(cur_plen)] = 1'b1;

                case (o_type[g])
                    8'd0, 8'd2: begin seqv = c_emg; c_emg = c_emg + 1; end
                    8'd3: if (o_nch[g][0]) begin seqv = c_s1; c_s1 = c_s1 + 1; end
                          else             begin seqv = c_s0; c_s0 = c_s0 + 1; end
                    8'd4: begin seqv = c_time; c_time = c_time + 1; end
                    default: begin seqv = c_stat; c_stat = c_stat + 1; end
                endcase
                if (fe != 0) begin
                    $fwrite(fe, "%0h %0h %0h %0h %0h ", o_type[g], o_flags[g], seqv,
                            o_nch[g], o_tcap[g]);
                    if (cur_plen == 0) $fwrite(fe, "-");
                    for (j = 0; j < cur_plen; j = j + 1)
                        $fwrite(fe, "%02h", pbyte(g, o_recno[g], j));
                    $fwrite(fe, "\n");
                end
            end
            if (clr_prev) begin c_emg = 0; c_s0 = 0; c_s1 = 0; c_time = 0; c_stat = 0; end

            // ---- handshake ----
            if (s_ready !== 4'd0) begin
                n_ready = n_ready + 1;
                if (owner < 0 || s_ready !== (4'd1 << owner)) v_owner = v_owner + 1;
            end
            for (j = 0; j < 4; j = j + 1)
                if (s_valid[j] && s_ready[j]) begin
                    took[j]  = 1'b1;
                    taken[j] = taken[j] + 1;
                end
            if (owner >= 0 && s_ready[owner] && !s_valid[owner] && taken[owner] > 0) begin
                if (!paused) n_pauses = n_pauses + 1;
                paused = 1'b1;
            end else paused = 1'b0;

            // ---- stream ----
            if ((prs_sop === 1'b1) != gnt_prev) v_sop = v_sop + 1;
            if ((prs_sop || prs_eop) && prs_valid !== 1'b1) v_frame = v_frame + 1;
            if (prs_valid && prs_sop) begin
                n_sop = n_sop + 1;
                if (in_rec) v_frame = v_frame + 1;
                in_rec     = 1'b1;
                nbytes     = 0;
                len_at_sop = prs_len;
                off_at_sop = prs_off;
                if (prs_off !== bench_off) v_off = v_off + 1;
                if (bench_off < 32'h0001_0000 && fd != 0 && phase == 7) wrapped = 1'b1;
                if (watch_first) begin first_off_after = prs_off; port_pos = 0; end
            end else if (prs_valid && !in_rec) v_frame = v_frame + 1;
            if (in_rec) begin
                n_in_rec = n_in_rec + 1;
                if (!prs_valid) n_gaps = n_gaps + 1;
                if (prs_len !== len_at_sop || prs_off !== off_at_sop) v_stable = v_stable + 1;
            end
            if (prs_valid) begin
                if (fd != 0) $fwrite(fd, "%c", prs_data);
                if (watch_first && port_pos >= 4 && port_pos < 8)
                    first_seq_after[8*(port_pos-4) +: 8] = prs_data;
                if (watch_first && port_pos == 8) watch_first = 1'b0;
                port_pos  = port_pos + 1;
                nbytes    = nbytes + 1;
                bench_off = bench_off + 1;
            end
            if (prs_eop === 1'b1) begin
                n_eop = n_eop + 1;
                eop_cycle = cycle;
                if (!in_rec) v_frame = v_frame + 1;
                in_rec = 1'b0;
                if (nbytes != prs_len || nbytes != 28 + ((cur_plen + 3) / 4) * 4) v_len = v_len + 1;
                if (owner >= 0) begin
                    if (taken[owner] != cur_plen) v_count = v_count + 1;
                    if (st[owner] == S_SEND && k[owner] + took[owner] < o_plen[owner])
                        rec_cut[owner] = 1'b1;
                end
                if (measure_len) begin
                    n_timed = n_timed + 1;
                    if (cycle - gnt_cycle != prs_len) v_time = v_time + 1;
                end
            end

            eop_req_prev = (prs_eop === 1'b1) && (s_req != 4'd0);
            gnt_prev     = (s_gnt !== 4'd0);
            req_prev     = s_req;
            clr_prev     = seq_clr;
        end
    end

    // ------------------------------------------------------------------ control

    function automatic drained(input dummy);
        integer n;
        begin
            drained = !in_rec;
            for (n = 0; n < 4; n = n + 1)
                if (head[n] != tail[n] || st[n] != S_IDLE) drained = 1'b0;
        end
    endfunction

    // Every wait is bounded: a broken design must still reach the checks, so
    // that they say what is wrong instead of the watchdog saying only "stuck".
    function automatic stuck(input dummy);
        stuck = (cycle - eop_cycle) > 5000;    // the longest honest gap is the long pause
    endfunction

    task automatic wait_drain;
        integer quiet;
        begin
            quiet = 0;
            eop_cycle = cycle;
            while (quiet < 8 && !stuck(0)) begin
                @(posedge clk); #1;
                quiet = drained(0) ? quiet + 1 : 0;
            end
        end
    endtask

    task automatic wait_in_rec(input integer src, input integer bytes);
        integer t;
        begin
            t = 0;
            while (!(in_rec && owner == src && nbytes >= bytes) && t < 5000) begin
                @(posedge clk); #1; t = t + 1;
            end
        end
    endtask

    function automatic integer listed_len(input integer n);
        case (n)
            0: listed_len = 0;
            1: listed_len = 1;
            2: listed_len = 2;
            3: listed_len = 3;
            4: listed_len = 4;
            5: listed_len = 255;
            default: listed_len = 256;
        endcase
    endfunction

    integer n, s, r, start, cut;
    reg     ok_order, ok_late, ok_pre, ok_mid, ok_choice;
    reg [31:0] before_emg;

    task automatic push_after_clear;          // at least 2 records of every class
        begin
            push(0, 5, 0, 0, 0); push(0, 8, 0, 0, 0);
            push(1, 6, 0, 0, 0); push(1, 7, 0, 0, 1);
            push(1, 9, 0, 0, 0); push(1, 2, 0, 0, 1);
            push(2, 12, 0, 0, 0); push(2, 1, 0, 0, 0);
            push(3, 28, 0, 0, 0); push(3, 0, 0, 0, 0);
        end
    endtask

    function automatic all_above_zero(input dummy);
        all_above_zero = c_emg > 0 && c_s0 > 0 && c_s1 > 0 && c_time > 0 && c_stat > 0;
    endfunction

    reg [8*512-1:0] outdir;
    reg [8*640-1:0] path;

    task automatic open_files(input [8*32-1:0] base);
        begin
            $sformat(path, "%0s/%0s.bin", outdir, base);
            fd = $fopen(path, "wb");
            if (fd == 0) $fatal(1, "cannot open the output file");
            $sformat(path, "%0s/%0s.exp", outdir, base);
            fe = $fopen(path, "w");
            if (fe == 0) $fatal(1, "cannot open the expectation file");
        end
    endtask

    task automatic close_files;
        begin
            $fclose(fd); $fclose(fe);
            fd = 0; fe = 0;
        end
    endtask

    // Puts every sequence counter, and the bench's copy, just below a value
    // where one more record carries through all four bytes. Without this no
    // counter passes 255 and header bytes 5 to 7 are never anything but zero.
    localparam [31:0] SEQ_START = 32'h12FF_FFFE;
    localparam [31:0] SEQ_CARRY = 32'h1300_0000;

    task automatic preload_seq;
        begin
            dut.seq_emg   = SEQ_START;  c_emg  = SEQ_START;
            dut.seq_sens0 = SEQ_START;  c_s0   = SEQ_START;
            dut.seq_sens1 = SEQ_START;  c_s1   = SEQ_START;
            dut.seq_time  = SEQ_START;  c_time = SEQ_START;
            dut.seq_stat  = SEQ_START;  c_stat = SEQ_START;
        end
    endtask

    task automatic reset_dut;
        integer q;
        begin
            @(negedge clk);
            rst_n = 1'b0;
            for (q = 0; q < 4; q = q + 1) begin head[q] = 0; tail[q] = 0; end
            repeat (4) @(negedge clk);
            rst_n = 1'b1;
            repeat (2) @(negedge clk);
        end
    endtask

    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        seed = SEED;
        $display("tb_rev1_rec_mux, SEED = %0d", SEED);
        for (n = 0; n < 4; n = n + 1) begin
            head[n] = 0; tail[n] = 0; st[n] = S_IDLE; recno[n] = 0; took[n] = 0;
            hold[n] = 0; gap_loaded[n] = 0; rec_cut[n] = 0; len_seen[n] = 7'd0;
            taken[n] = 0; k[n] = 0; o_plen[n] = 0;
        end
        open_files("tb_rev1_rec_mux");
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // ---- phase 1: each source alone ----
        phase = 1;
        measure_len = 1'b1;
        for (s = 0; s < 4; s = s + 1) begin
            @(posedge clk); #1;
            for (n = 0; n < 7; n = n + 1) push(s, listed_len(n), 0, 0, n % 2);
            wait_drain;
        end

        // ---- phase 2: contention in known order ----
        phase = 2;
        ok_order = 1'b1;
        for (r = 0; r < 3; r = r + 1) begin
            @(posedge clk); #1;
            start = nlog;
            for (s = 0; s < 4; s = s + 1) push(s, 4 + s, 0, 0, r % 2);
            wait_drain;
            if (nlog - start != 4) ok_order = 1'b0;
            for (s = 0; s < 4; s = s + 1) if (glog[start + s] != s) ok_order = 1'b0;
        end
        chk(ok_order, "simultaneous order");

        @(posedge clk); #1;
        start = nlog;
        push(3, 40, 0, 0, 0);
        wait_in_rec(3, 5);
        push(2, 3, 0, 0, 0);
        push(0, 2, 0, 0, 0);
        wait_drain;
        ok_late = (nlog - start == 3) && glog[start] == 3 && glog[start+1] == 0
                  && glog[start+2] == 2;
        chk(ok_late, "late request order");

        // ---- phase 3: everybody at once, full length ----
        phase = 3;
        @(posedge clk); #1;
        last_gnt_cycle = -1;
        measure_period = 1'b1;
        for (n = 0; n < 5; n = n + 1)
            for (s = 0; s < 4; s = s + 1) push(s, 256, 0, 0, n % 2);
        wait_drain;
        measure_period = 1'b0;
        measure_len = 1'b0;

        // ---- phase 4: random ----
        phase = 4;
        @(posedge clk); #1;
        for (s = 0; s < 4; s = s + 1) begin
            for (n = 0; n < 100; n = n + 1) begin
                r = rnd(3);
                push(s, rnd(2) ? listed_len(rnd(7)) : rnd(257),
                     r == 0 ? 0 : r == 1 ? 1 : 6, rnd(601), rnd(2));
                if (s == 0 && n == 5) begin
                    a = s * QD + ((tail[s] - 1) % QD);
                    q_plen[a] = 256; q_pause[a] = 0; q_long[a] = 1'b1;
                end
            end
        end
        // while the long pause lasts, the other three must be asking
        eop_cycle = cycle;
        for (n = 0; n < 40000 && long_pauses == 0; n = n + 1) begin @(posedge clk); #1; end
        repeat (900) @(posedge clk);
        #1;
        chk(owner == 0 && in_rec && s_req[3:1] == 3'b111, "others wait through a long pause");
        wait_drain;

        // ---- phase 5: seq_clr idle, mid-record, on the choice ----
        phase = 5;
        @(posedge clk); #1;
        ok_pre = all_above_zero(0);
        clr_pulse = 1'b1;
        repeat (4) @(posedge clk);
        #1;
        push_after_clear;
        wait_drain;

        ok_pre = ok_pre && all_above_zero(0);
        push(0, 200, 0, 0, 0);
        wait_in_rec(0, 40);
        clr_pulse = 1'b1;
        @(posedge clk); @(posedge clk); #1;
        ok_mid = in_rec;
        push_after_clear;
        wait_drain;

        ok_pre = ok_pre && all_above_zero(0);
        push(3, 16, 0, 0, 0);
        q_clr[3 * QD + ((tail[3] - 1) % QD)] = 1'b1;
        @(posedge seq_clr);                       // driven together with s_req
        @(posedge clk); #1;                       // the edge that makes the choice
        ok_choice = !in_rec && s_req == 4'b1000;
        @(posedge clk); #1;
        ok_choice = ok_choice && gnt_prev;
        push_after_clear;
        wait_drain;
        chk(ok_pre, "every class above 0 before each clear");
        chk(ok_mid, "clear landed in mid-record");
        chk(ok_choice, "clear landed on the choice clock");
        close_files;

        // ---- phase 6: reset in mid-record ----
        phase = 6;
        @(posedge clk); #1;
        push(0, 256, 0, 0, 0);
        wait_in_rec(0, 60);
        @(negedge clk);
        rst_n = 1'b0;
        for (n = 0; n < 4; n = n + 1) begin head[n] = 0; tail[n] = 0; end
        cut = 1;
        @(posedge clk); #1;
        ok_order = (s_gnt === 4'd0) && (prs_valid === 1'b0) && (prs_sop === 1'b0)
                   && (prs_eop === 1'b0) && (s_ready === 4'd0);
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        watch_first = 1'b1;
        @(posedge clk); #1;
        push(0, 10, 0, 0, 0); push(2, 12, 0, 0, 0); push(3, 28, 0, 0, 0);
        wait_drain;
        chk(ok_order && first_off_after == 32'd0 && first_seq_after == 32'd0, "reset");

        // ---- phase 7: the offset wraps, the sequence counters carry ----
        phase = 7;
        open_files("tb_rev1_rec_mux_b");
        reset_dut;
        dut.off_cnt = 32'hFFFF_F000;
        bench_off   = 32'hFFFF_F000;
        preload_seq;
        @(posedge clk); #1;
        start = n_in_rec;
        for (n = 0; n < 10; n = n + 1)
            for (s = 0; s < 4; s = s + 1)
                push(s, 100 + rnd(157), rnd(2), rnd(200), n % 2);
        wait_drain;
        close_files;
        chk(wrapped && bench_off < 32'h0001_0000 && bench_off > 32'd904, "offset wrapped");
        // above SEQ_CARRY means at least one record was numbered past the carry
        chk(c_emg > SEQ_CARRY && c_s0 > SEQ_CARRY && c_s1 > SEQ_CARRY &&
            c_time > SEQ_CARRY && c_stat > SEQ_CARRY, "every seq counter carried");

        // ---- the continuous monitors ----
        chk(v_onehot == 0 && n_gnt > 400,     "grant one-hot");
        chk(v_greq == 0 && n_gnt > 400,       "grant has request");
        chk(v_prio == 0 && n_gnt > 400,       "priority");
        chk(v_owner == 0 && n_ready > 1000,   "ready only for owner");
        chk(v_count == 0 && n_eop > 400,      "payload count");
        chk(v_sop == 0 && n_sop > 400,        "sop after grant");
        chk(v_time == 0 && n_timed >= 40,     "record length in clocks");
        chk(v_b2b == 0 && n_b2b > 20,         "back to back");
        chk(v_period == 0 && n_period >= 19,  "period");
        chk(v_frame == 0 && n_sop > 400,      "framing");
        chk(v_len == 0 && n_eop > 400,        "length matches");
        chk(v_stable == 0 && n_gaps > 1000,   "len and off stable");
        chk(v_off == 0 && n_sop > 400,        "offset runs on");
        chk(v_emg == 0 && n_emg > 1000,       "emg_seq");

        // ---- coverage ----
        for (s = 0; s < 4; s = s + 1) chk(len_seen[s] == 7'h7F, "all listed lengths seen on a source");
        chk((pair_seen | 16'h8421) == 16'hFFFF, "every pair of sources contended");
        chk(n_pauses >= 50, "at least 50 mid-payload pauses");
        chk(long_pauses == 1, "the long pause happened");
        chk(n_eop == ordered - cut && n_gnt == ordered, "all delivered");

        $display("  %0d records, %0d pauses, %0d clocks", n_eop, n_pauses, cycle);
        if (errors == 0 && checks == N_CHECKS) begin
            $display("ALL CHECKS PASSED (%0d)", checks);
            $finish;
        end else begin
            $display("THERE WERE FAILURES: %0d errors, %0d of %0d checks", errors, checks, N_CHECKS);
            $fatal(1, "tb_rev1_rec_mux failed");
        end
    end

    initial begin
        #5_000_000;                               // 500,000 clocks
        $display("THERE WERE FAILURES: timeout in phase %0d", phase);
        $fatal(1, "TIMEOUT");
    end

endmodule

`default_nettype wire
