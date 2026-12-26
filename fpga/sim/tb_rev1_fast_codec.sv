// ============================================================================
// tb_rev1_fast_codec.sv -- does the codec in emg_stage send exactly what
// docs/rev1/CODEC.md says, and can what it sends be decoded?
// ----------------------------------------------------------------------------
// emg_stage (with fast_codec inside) drives source 0 of a real rec_mux, and its
// seq_clr drives the multiplexer's. Source 1 is a "blocker" that can keep the
// multiplexer busy.
//
//   Part A  the committed vectors: every header and payload byte here, then the
//           codec state memory.
//   Part B  cases the vectors do not hold. The bench writes what it fed in, and
//           tools/rev1/check_codec.py (a post command) compares and decodes.
//   Part C  reset in the middle of a pass.
//
// The monitor watches the channel stream and the settings, never the data
// outputs, to write the expectation file. Whether a sample should be accepted
// is stated by the scenario.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_fast_codec;

    parameter integer SEED = 1;
    localparam integer N_CHECKS = 21;

    localparam integer NS = 308;            // vector samples
    localparam integer NP = 44204;          // vector payload bytes
    localparam integer LAT_ON = 778;        // accepted sample_done to s_req, codec on
    localparam integer PERIOD = 5880;       // shortest sample period, clocks

    integer errors = 0;
    integer checks = 0;

    task chk(input cond, input [8*60-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s", name); end
        end
    endtask

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg        rst_n = 1'b0;
    reg        clear = 1'b0;
    reg [31:0] tick  = 32'hFFFF_F000;          // wraps during the run
    always @(posedge clk) tick <= tick + 32'd1;

    reg               b_valid = 1'b0;
    reg [6:0]         b_ch    = 7'd0;
    reg signed [15:0] b_value = 16'd0;
    reg               b_done  = 1'b0;
    reg               flag_realistic = 1'b0;
    reg               codec_en = 1'b0;
    reg [15:0]        key_interval = 16'd256;

    wire        e_req, e_valid, seq_clr;
    wire [7:0]  e_type, e_flags, e_data;
    wire [15:0] e_nch;
    wire [31:0] e_tcap;
    wire [8:0]  e_plen;
    wire [31:0] overruns, kfc, fbc;

    reg         blk_req = 1'b0;
    reg         blk_valid = 1'b0;
    reg [7:0]   blk_data = 8'd0;
    localparam [31:0] BLK_TCAP = 32'h1234_5678;

    wire [3:0]  s_gnt, s_ready;
    wire        prs_valid, prs_sop, prs_eop;
    wire [7:0]  prs_data;
    wire [10:0] prs_len;
    wire [31:0] prs_off;
    wire [31:0] emg_seq;

    emg_stage #(.N_CH(128)) dut (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .valid(b_valid), .ch(b_ch), .value(b_value), .sample_done(b_done), .tick(tick),
        .flag_realistic(flag_realistic), .flag_codec(1'b0),
        .codec_en(codec_en), .key_interval(key_interval), .seq_clr(seq_clr),
        .s_req(e_req), .s_type(e_type), .s_flags(e_flags), .s_nch(e_nch),
        .s_tcap(e_tcap), .s_plen(e_plen), .s_gnt(s_gnt[0]), .s_valid(e_valid),
        .s_ready(s_ready[0]), .s_data(e_data), .emg_overruns(overruns),
        .emg_keyframes(kfc), .emg_raw_fallbacks(fbc));

    rec_mux #(.NSRC(4)) u_mux (
        .clk(clk), .rst_n(rst_n), .seq_clr(seq_clr),
        .s_req  ({2'b00, blk_req, e_req}),
        .s_type ({8'd0, 8'd0, 8'd4, e_type}),
        .s_flags({8'd0, 8'd0, 8'd0, e_flags}),
        .s_nch  ({16'd0, 16'd0, 16'd0, e_nch}),
        .s_tcap ({32'd0, 32'd0, BLK_TCAP, e_tcap}),
        .s_plen ({9'd0, 9'd0, 9'd12, e_plen}),
        .s_gnt(s_gnt),
        .s_valid({2'b00, blk_valid, e_valid}),
        .s_ready(s_ready),
        .s_data ({8'd0, 8'd0, blk_data, e_data}),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop),
        .prs_eop(prs_eop), .prs_len(prs_len), .prs_off(prs_off), .emg_seq(emg_seq));

    // ------------------------------------------------------------------ blocker
    reg     blk_go = 1'b0, blk_hold = 1'b0, blk_busy = 1'b0, blk_took = 1'b0;
    integer blk_k = 0;

    always @(negedge clk) begin
        if (blk_took) blk_k = blk_k + 1;
        blk_took = 1'b0;
        if (blk_go) begin blk_go = 1'b0; blk_busy = 1'b1; blk_req = 1'b1; blk_k = 0; end
        if (s_gnt[1]) blk_req = 1'b0;
        if (blk_busy && blk_k >= 12) blk_busy = 1'b0;
        blk_valid = blk_busy && !blk_hold;
        blk_data  = 8'hB0 + blk_k;
    end
    always @(posedge clk) if (s_ready[1] && blk_valid) blk_took = 1'b1;

    // ------------------------------------------------------------------ vectors
    reg [31:0]  m_counts [0:2];
    reg [15:0]  m_samp   [0:NS*128-1];
    reg [31:0]  m_meta   [0:NS-1];
    reg [7:0]   m_pay    [0:NP-1];
    reg [119:0] m_state  [0:127];

    // ------------------------------------------------------------------ monitor
    integer fd = 0, fe = 0;
    integer cycle = 0;
    reg        exp_accept = 1'b0;              // set by the scenario
    reg        part_a = 1'b0;
    reg        fb_expect = 1'b0;               // every coded-path sample must fall back
    reg        armed = 1'b0;                   // after the first reset edge

    reg [15:0] store [0:127];
    reg        prev_en = 1'b0;
    reg [15:0] prev_ki = 16'd256;

    reg        holding = 1'b0;                 // accepted, last byte not yet taken
    reg        offered = 1'b0;                 // from s_req to the last byte taken
    reg        req_prev = 1'b0;
    reg        blocked = 1'b0;                 // the blocker was in the way of this sample
    reg        last_now = 1'b0;
    reg [72:0] snap;                           // type, flags, n_ch, t_cap, length
    integer    taken = 0, cur_len = 0;
    integer    acc_cycle = 0, lat_due = -1;

    integer n_lat = 0, v_lat = 0, max_lat = 0;
    integer max_time = 0, n_time = 0;
    integer n_ready = 0, v_pause = 0;
    integer n_offered_clk = 0, v_payw = 0, v_stable = 0;
    integer n_type2 = 0, v_len = 0;
    integer n_payw = 0, writes_pass = 0, max_writes = 0, v_buf = 0;
    integer n_fb = 0, v_fb = 0;
    integer bk = 0, bf = 0;                    // bench's counts since the last clear
    integer n_clr = 0, exp_clr = 0, v_clr = 0;
    reg     hit_pass = 1'b0, hit_wait = 1'b0, hit_send = 1'b0, hit_acc = 1'b0;
    reg     hit_last = 1'b0, hit_before = 1'b0;
    reg     hit_252 = 1'b0, hit_253 = 1'b0;    // payloads of exactly 2016 and 2017 bits
    integer v_x = 0;

    integer vi = 0, pp = 0, v_hdr = 0, v_pl = 0;

    integer j;
    wire take = e_valid && s_ready[0];

    always @(posedge clk) begin : monitor
        cycle = cycle + 1;

        if (armed) begin
            if (^{seq_clr, e_req, e_type, e_flags, e_nch, e_tcap, e_plen, e_valid,
                  overruns, kfc, fbc} === 1'bx) v_x = v_x + 1;
            if (e_valid === 1'b1 && ^e_data === 1'bx) v_x = v_x + 1;
        end
        if (!rst_n) armed = 1'b1;

        if (!rst_n) begin
            holding = 1'b0; offered = 1'b0; req_prev = 1'b0; lat_due = -1;
            taken = 0; bk = 0; bf = 0;
        end else begin
            last_now = take && offered && taken == cur_len - 1;

            // ---- the request ----
            if (e_req && !req_prev) begin
                n_lat = n_lat + 1;
                if (cycle != lat_due) begin
                    v_lat = v_lat + 1;
                    if (v_lat <= 3) $display("  s_req at clock %0d, due at %0d", cycle, lat_due);
                end
                lat_due = -1;
                if (cycle - acc_cycle > max_lat) max_lat = cycle - acc_cycle;
                offered = 1'b1;
                taken   = 0;
                cur_len = e_plen;
                snap    = {e_type, e_flags, e_nch, e_tcap, e_plen};
                if (e_flags[2]) bk = bk + 1;
                else if (e_flags[1] && e_type == 8'd0) bf = bf + 1;
            end else if (cycle == lat_due) begin
                v_lat = v_lat + 1;
                if (v_lat <= 3) $display("  no s_req at clock %0d", cycle);
                lat_due = -1;
            end

            if (offered) begin
                n_offered_clk = n_offered_clk + 1;
                if ({e_type, e_flags, e_nch, e_tcap, e_plen} !== snap) v_stable = v_stable + 1;
                if (dut.u_codec.pay_we !== 1'b0) v_payw = v_payw + 1;
            end
            if (blk_busy) blocked = 1'b1;

            // ---- the payload buffer ----
            if (dut.u_codec.start) writes_pass = 0;
            if (dut.u_codec.pay_we === 1'b1) begin
                n_payw = n_payw + 1;
                writes_pass = writes_pass + 1;
                if (writes_pass > max_writes) max_writes = writes_pass;
                if (!(dut.u_codec.pay_wa < 8'd252) || writes_pass > 252) v_buf = v_buf + 1;
                if (dut.u_codec.key_r !== 1'b0) v_buf = v_buf + 1;  // a keyframe pass writes nothing
            end
            if (dut.codec_done === 1'b1 && dut.u_codec.key_r === 1'b0) begin
                if (dut.u_codec.total == 12'd2016) hit_252 = 1'b1;
                if (dut.u_codec.total == 12'd2017) hit_253 = 1'b1;
            end

            // ---- the grant ----
            if (s_gnt[0]) begin
                if (e_type == 8'd2) begin
                    n_type2 = n_type2 + 1;
                    if (e_plen < 9'd16 || e_plen > 9'd252) v_len = v_len + 1;
                end else if (e_type !== 8'd0 || e_plen !== 9'd256) begin
                    v_len = v_len + 1;
                end
                if (fb_expect && e_flags[2] === 1'b0) begin
                    n_fb = n_fb + 1;
                    if (e_type !== 8'd0 || e_flags !== 8'd2) v_fb = v_fb + 1;
                end
                if (part_a) begin
                    if (vi >= NS || e_type !== {4'd0, m_meta[vi][23:20]}
                        || e_flags !== {4'd0, m_meta[vi][27:24]}
                        || e_plen !== m_meta[vi][8:0]) begin
                        v_hdr = v_hdr + 1;
                        if (v_hdr <= 3)
                            $display("  vector %0d: type %0d flags %0h length %0d, meta %08h",
                                     vi, e_type, e_flags, e_plen, m_meta[vi]);
                    end
                    vi = vi + 1;
                end
            end

            // ---- payload ----
            if (s_ready[0]) begin
                n_ready = n_ready + 1;
                if (e_valid !== 1'b1) v_pause = v_pause + 1;
            end
            if (b_done && take) begin
                if (last_now && e_type == 8'd2) hit_last = 1'b1;
                if (taken == cur_len - 2 && e_type == 8'd2) hit_before = 1'b1;
            end
            if (take) begin
                if (part_a) begin
                    if (pp >= NP || e_data !== m_pay[pp]) begin
                        v_pl = v_pl + 1;
                        if (v_pl <= 3)
                            $display("  vector %0d: payload byte %0d is %02h", vi - 1, taken, e_data);
                    end
                    pp = pp + 1;
                end
                taken = taken + 1;
            end

            // ---- clear ----
            if (seq_clr) begin
                n_clr = n_clr + 1;
                if (holding && !last_now) v_clr = v_clr + 1;
            end
            if (clear) begin
                if (holding && !offered)           hit_pass = 1'b1;
                if (offered && e_req && blk_busy)  hit_wait = 1'b1;
                if (offered && e_valid && taken > 1) hit_send = 1'b1;
                if (b_done && exp_accept)          hit_acc  = 1'b1;
                bk = 0; bf = 0;
            end

            if (last_now) begin
                offered = 1'b0;
                holding = 1'b0;
                if (!blocked) begin
                    n_time = n_time + 1;
                    if (cycle - acc_cycle > max_time) max_time = cycle - acc_cycle;
                end
            end

            // ---- what happened, in order ----
            if (fe != 0) begin
                if (codec_en !== prev_en) $fwrite(fe, "C %0h\n", codec_en);
                if (key_interval !== prev_ki) $fwrite(fe, "K %04h\n", key_interval);
                if (clear) $fwrite(fe, "R\n");
            end
            prev_en = codec_en;
            prev_ki = key_interval;

            if (b_valid) store[b_ch] = b_value;
            if (b_done) begin
                if (exp_accept) begin
                    if (fe != 0) begin
                        $fwrite(fe, "S %0h %08h ", flag_realistic, tick);
                        for (j = 0; j < 128; j = j + 1) $fwrite(fe, "%04h", store[j]);
                        $fwrite(fe, "\n");
                    end
                    holding   = 1'b1;
                    blocked   = blk_busy;
                    acc_cycle = cycle;
                    lat_due   = cycle + (codec_en ? LAT_ON : 1);
                end else if (fe != 0) begin
                    $fwrite(fe, "D %08h\n", tick);
                end
            end
            req_prev = e_req;

            if (prs_valid && fd != 0) $fwrite(fd, "%c", prs_data);
        end
    end

    // ------------------------------------------------------------------ stimulus
    integer seed;
    reg [15:0] val [0:127];                    // the next sample, by channel
    integer order = 0;
    integer row = 0;
    integer v_run = 0, n_run = 0, v_cnt = 0;
    reg     kf_seen = 1'b0, fb_seen = 1'b0;

    function integer order_ch(input integer o, input integer n);
        case (o)
            0:       order_ch = n / 4 + 32 * (n % 4);      // as spi_master
            1:       order_ch = 127 - n;
            2:       order_ch = n;
            default: order_ch = (n * 37) % 128;
        endcase
    endfunction

    // channels first..first+count-1 of the order, on consecutive falling edges
    task drive_channels(input integer o, input integer first, input integer count);
        integer n;
        begin
            for (n = first; n < first + count; n = n + 1) begin
                @(negedge clk);
                b_valid = 1'b1;
                b_ch    = order_ch(o, n);
                b_value = val[order_ch(o, n)];
                b_done  = (n == 127);
            end
            @(negedge clk);
            b_valid = 1'b0; b_done = 1'b0;
        end
    endtask

    // the last channel with sample_done in the current falling edge's clock
    task last_channel_now(input integer o);
        begin
            b_valid = 1'b1;
            b_ch    = order_ch(o, 127);
            b_value = val[order_ch(o, 127)];
            b_done  = 1'b1;
            @(negedge clk);
            b_valid = 1'b0; b_done = 1'b0;
        end
    endtask

    task next_order;
        order = (order + 1) % 4;
    endtask

    // a whole sample with no idle time after it
    task feed(input accept);
        begin
            next_order;
            exp_accept = accept;
            drive_channels(order, 0, 128);
            exp_accept = 1'b0;
        end
    endtask

    task idle(input integer n);
        repeat (n) @(negedge clk);
    endtask

    task send;
        begin
            feed(1'b1);
            idle(1000);
        end
    endtask

    function integer noise(input integer peak);
        integer r;
        begin
            r = $random(seed);
            noise = ((r & 32'h7FFF_FFFF) % (2 * peak + 1)) - peak;
        end
    endfunction

    task gen_noise(input integer peak);
        integer c, r;
        begin
            for (c = 0; c < 128; c = c + 1) begin
                if (peak >= 32767) begin r = $random(seed); val[c] = r[15:0]; end
                else val[c] = noise(peak);
            end
        end
    endtask

    task send_noise(input integer peak, input integer count);
        integer n;
        begin
            for (n = 0; n < count; n = n + 1) begin
                gen_noise(peak);
                send;
            end
        end
    endtask

    // The sample after a keyframe of all zeros, built to code to 896 + sum_q
    // bits (sum_q from 1024 to 1152). In that state every channel predicts 3/4
    // of the step of the channel before and has k = 6, so an error of 32*q
    // costs 7 + q bits.
    task gen_bits(input integer sum_q);
        integer c, q, prev;
        begin
            prev = 0;
            for (c = 0; c < 128; c = c + 1) begin
                q      = (c < sum_q - 1024) ? 9 : 8;
                prev   = ((3 * prev) >>> 2) + 32 * q;
                val[c] = prev[15:0];
            end
        end
    endtask

    task clear_pulse;
        begin
            @(negedge clk);
            clear = 1'b1;
            @(negedge clk);
            clear = 1'b0;
        end
    endtask

    // until nothing is held or on the wire; bounded
    task wait_idle;
        integer n, quiet;
        begin
            n = 0; quiet = 0;
            while (quiet < 40 && n < 5000) begin
                @(posedge clk); #1;
                n = n + 1;
                quiet = (!e_req && !e_valid && !blk_busy && !prs_valid && !holding)
                        ? quiet + 1 : 0;
            end
            if (n >= 5000) begin
                $display("THERE WERE FAILURES: the stage never went idle (row %0d)", row);
                $fatal(1, "TIMEOUT");
            end
            @(negedge clk);
        end
    endtask

    // the falling edge of a clock in which the bench has seen `n` bytes taken
    // and the next one is being taken
    task at_byte(input integer number);
        integer n;
        begin
            n = 0;
            @(negedge clk);
            while (!(take && offered && taken == number - 1) && n < 3000) begin
                @(negedge clk);
                n = n + 1;
            end
        end
    endtask

    task wait_req;
        integer n;
        begin
            n = 0;
            while (!e_req && n < 3000) begin @(negedge clk); n = n + 1; end
        end
    endtask

    task wait_sending;
        integer n;
        begin
            n = 0;
            while (!(offered && e_valid && taken >= 50) && n < 3000) begin
                @(negedge clk);
                n = n + 1;
            end
        end
    endtask

    task start_blocker;
        integer n;
        begin
            blk_hold = 1'b1;
            blk_go   = 1'b1;
            n = 0;
            while (!s_gnt[1] && n < 2000) begin @(posedge clk); #1; n = n + 1; end
            @(negedge clk);
        end
    endtask

    task row_end;
        begin
            wait_idle;
            n_run = n_run + 1;
            if (kfc !== bk || fbc !== bf) begin
                v_run = v_run + 1;
                $display("  row %0d: counters %0d/%0d, bench %0d/%0d", row, kfc, fbc, bk, bf);
            end
        end
    endtask

    // ------------------------------------------------------------------ files
    reg [8*512-1:0] outdir, vecdir;
    reg [8*640-1:0] path;
    reg [8*8-1:0]   tag;

    task open_files;
        begin
            $sformat(path, "%0s/tb_rev1_fast_codec_%0s.bin", outdir, tag);
            fd = $fopen(path, "wb");
            if (fd == 0) $fatal(1, "cannot open the output file");
            $sformat(path, "%0s/tb_rev1_fast_codec_%0s.exp", outdir, tag);
            fe = $fopen(path, "w");
            if (fe == 0) $fatal(1, "cannot open the expectation file");
            prev_en = 1'b0;
            prev_ki = 16'd256;
        end
    endtask

    task close_files;
        begin
            $fclose(fd); $fclose(fe);
            fd = 0; fe = 0;
        end
    endtask

    task write_state;
        integer c, fs;
        begin
            $sformat(path, "%0s/tb_rev1_fast_codec_%0s.state", outdir, tag);
            fs = $fopen(path, "w");
            if (fs == 0) $fatal(1, "cannot open the state file");
            for (c = 0; c < 128; c = c + 1) $fwrite(fs, "%030h\n", dut.u_codec.st_mem[c]);
            $fclose(fs);
        end
    endtask

    reg reset_ok = 1'b1;

    task do_reset;
        begin
            @(negedge clk);
            rst_n = 1'b0;
            @(posedge clk); #1;
            if (!(e_req === 1'b0 && e_valid === 1'b0 && seq_clr === 1'b0
                  && dut.codec_done === 1'b0 && overruns === 32'd0
                  && kfc === 32'd0 && fbc === 32'd0)) reset_ok = 1'b0;
            idle(3);
            rst_n = 1'b1;
            idle(2);
        end
    endtask

    // ------------------------------------------------------------------ the run
    integer n, c, s, k, t0, bad;
    reg [31:0] ov;
    reg        ok_over = 1'b1, last_known, was_nonzero;

    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        if (!$value$plusargs("vecdir=%s", vecdir)) vecdir = "fpga/sim/vectors/rev1";
        seed = SEED;
        $display("tb_rev1_fast_codec, SEED = %0d", SEED);
        $sformat(path, "%0s/codec_counts.mem", vecdir);  $readmemh(path, m_counts);
        $sformat(path, "%0s/codec_samples.mem", vecdir); $readmemh(path, m_samp);
        $sformat(path, "%0s/codec_meta.mem", vecdir);    $readmemh(path, m_meta);
        $sformat(path, "%0s/codec_payload.mem", vecdir); $readmemh(path, m_pay);
        $sformat(path, "%0s/codec_state.mem", vecdir);   $readmemh(path, m_state);
        last_known = (^m_samp[NS*128-1] !== 1'bx) && (^m_meta[NS-1] !== 1'bx)
                     && (^m_pay[NP-1] !== 1'bx) && (^m_state[127] !== 1'bx);
        chk(m_counts[0] == NS && m_counts[1] == 64 && m_counts[2] == NP && last_known,
            "vector files loaded");

        idle(4);
        rst_n = 1'b1;
        idle(2);

        // ================================================ part A: the vectors
        tag = "vec";
        open_files;
        codec_en     = 1'b1;
        key_interval = m_counts[1][15:0];
        part_a       = 1'b1;
        for (s = 0; s < NS; s = s + 1) begin
            if (m_meta[s][28]) begin
                clear_pulse;
                exp_clr = exp_clr + 1;
            end
            for (c = 0; c < 128; c = c + 1) val[c] = m_samp[128*s + c];
            send;
            if (kfc !== bk || fbc !== bf) v_cnt = v_cnt + 1;
            if (kfc != 0) kf_seen = 1'b1;
            if (fbc != 0) fb_seen = 1'b1;
        end
        wait_idle;
        part_a = 1'b0;
        write_state;
        close_files;
        chk(vi == NS && v_hdr == 0, "vectors: type, flags, length");
        chk(pp == NP && v_pl == 0,  "vectors: payload");
        bad = 0;
        for (c = 0; c < 128; c = c + 1)
            if (dut.u_codec.st_mem[c] !== m_state[c]) begin
                bad = bad + 1;
                if (bad <= 3)
                    $display("  state %0d is %030h, expected %030h", c, dut.u_codec.st_mem[c], m_state[c]);
            end
        chk(bad == 0, "vectors: codec state");
        chk(v_cnt == 0 && kf_seen && fb_seen, "vectors: counters");

        // ==================================================== part B: the rest
        codec_en = 1'b0;
        key_interval = 16'd256;
        was_nonzero = kfc != 0 && fbc != 0;
        do_reset;
        if (!was_nonzero) reset_ok = 1'b0;          // the reset had nothing to zero
        tag = "run";
        open_files;

        row = 1;
        for (n = 0; n < 3; n = n + 1) begin
            flag_realistic = (n == 1);
            gen_noise(900);
            send;
        end
        flag_realistic = 1'b0;
        row_end;

        row = 2;
        codec_en = 1'b1;
        key_interval = 16'd16;
        for (k = 0; k < 5; k = k + 1) begin
            for (n = 0; n < 20; n = n + 1) begin
                flag_realistic = n[1] ^ k[0];
                gen_noise(k == 0 ? 4 : k == 1 ? 60 : k == 2 ? 900 : k == 3 ? 9000 : 32767);
                send;
            end
        end
        flag_realistic = 1'b0;
        row_end;

        row = 3;
        gen_noise(32767);
        val[0] = 16'h7FFF; val[1] = 16'h8000; val[2] = 16'hFFFF; val[3] = 16'h0000;
        for (n = 0; n < 10; n = n + 1) send;
        row_end;

        row = 4;
        fb_expect = 1'b1;
        for (n = 0; n < 12; n = n + 1) begin
            for (c = 0; c < 128; c = c + 1) val[c] = ((n + c) & 1) ? -16'sd16384 : 16'sd16384;
            send;
        end
        wait_idle;
        fb_expect = 1'b0;
        for (n = 0; n < 12; n = n + 1) begin
            for (c = 0; c < 128; c = c + 1) val[c] = ((n + c) & 1) ? 16'h8000 : 16'h7FFF;
            send;
        end
        // the limit to the bit: 2016 bits go coded, 2017 bits (253 bytes) raw
        @(negedge clk);
        codec_en = 1'b0;
        key_interval = 16'd2;                       // keyframe, coded, keyframe, coded
        idle(4);
        codec_en = 1'b1;
        for (n = 0; n < 2; n = n + 1) begin
            for (c = 0; c < 128; c = c + 1) val[c] = 16'd0;
            send;
            gen_bits(1120 + n);
            send;
        end
        key_interval = 16'd16;
        row_end;

        // ---- switching ----
        row = 5;
        codec_en = 1'b0;
        send_noise(60, 3);
        codec_en = 1'b1;
        send_noise(60, 5);
        @(negedge clk);                             // off and on between two samples
        codec_en = 1'b0;
        idle(4);
        codec_en = 1'b1;
        send_noise(60, 3);
        gen_noise(60);                              // off in the middle of a pass
        feed(1'b1);
        idle(300);
        codec_en = 1'b0;
        idle(800);
        send_noise(60, 2);
        gen_noise(60);                              // on while a raw record is sent
        feed(1'b1);
        wait_sending;
        codec_en = 1'b1;
        idle(800);
        send_noise(60, 4);
        row_end;

        // ---- key_interval ----
        row = 6;
        @(negedge clk);
        codec_en = 1'b0;
        @(negedge clk);
        codec_en = 1'b1;                            // the next one is a keyframe
        send_noise(60, 9);                          // count is 9
        key_interval = 16'd5;      send_noise(60, 4);
        key_interval = 16'd0;      send_noise(60, 3);
        key_interval = 16'd1;      send_noise(60, 3);
        key_interval = 16'd2;      send_noise(60, 5);
        key_interval = 16'd65535;  send_noise(60, 4);
        gen_noise(60);                              // written during a pass
        feed(1'b1);
        idle(300);
        key_interval = 16'd16;
        idle(800);
        send_noise(60, 3);
        gen_noise(60);                              // 1 during a pass, 16 again after it
        feed(1'b1);
        idle(300);
        key_interval = 16'd1;
        idle(800);
        key_interval = 16'd16;
        send_noise(60, 3);
        gen_noise(60);                              // 1 on the very clock after sample_done:
        feed(1'b1);                                 // the accepted sample still has 16
        key_interval = 16'd1;
        idle(1000);
        key_interval = 16'd16;
        send_noise(60, 3);
        row_end;

        // ---- clear ----
        row = 7;
        key_interval = 16'd1000;
        send_noise(60, 3);
        wait_idle;
        clear_pulse;                                // idle
        exp_clr = exp_clr + 1;
        send_noise(60, 3);
        gen_noise(60);                              // during a pass
        feed(1'b1);
        idle(300);
        clear_pulse;
        exp_clr = exp_clr + 1;
        wait_idle;
        send_noise(60, 2);
        wait_idle;
        start_blocker;                              // waiting for the multiplexer
        gen_noise(60);
        feed(1'b1);
        wait_req;
        idle(5);
        clear_pulse;
        exp_clr = exp_clr + 1;
        idle(20);
        blk_hold = 1'b0;
        wait_idle;
        send_noise(60, 2);
        gen_noise(32767);                           // while the bytes are taken
        feed(1'b1);
        wait_sending;
        clear_pulse;
        exp_clr = exp_clr + 1;
        wait_idle;
        send_noise(60, 2);
        gen_noise(60);                              // twice within one pass
        feed(1'b1);
        idle(100);
        clear_pulse;
        idle(200);
        clear_pulse;
        exp_clr = exp_clr + 1;
        wait_idle;
        send_noise(60, 2);
        wait_idle;
        gen_noise(60);                              // on an accepted sample_done
        next_order;
        exp_accept = 1'b1;
        drive_channels(order, 0, 127);
        clear = 1'b1;
        last_channel_now(order);
        clear = 1'b0;
        exp_accept = 1'b0;
        exp_clr = exp_clr + 1;
        wait_idle;
        send_noise(60, 2);
        codec_en = 1'b0;                            // codec off, while a record is sent
        send_noise(60, 1);
        gen_noise(60);
        feed(1'b1);
        wait_sending;
        clear_pulse;
        exp_clr = exp_clr + 1;
        wait_idle;
        send_noise(60, 2);
        codec_en = 1'b1;
        send_noise(60, 2);
        row_end;

        // ---- drops ----
        row = 8;
        key_interval = 16'd4;
        send_noise(60, 3);
        wait_idle;
        ov = overruns;
        start_blocker;
        gen_noise(60);   feed(1'b1);                // X waits
        idle(20);
        gen_noise(900);  feed(1'b0);                // Y dropped
        gen_noise(9000); feed(1'b0);                // Z dropped
        idle(1000);
        blk_hold = 1'b0;
        wait_idle;
        if (overruns !== ov + 32'd2) ok_over = 1'b0;
        send_noise(60, 3);
        // A drop after the codec went off and on: the next accepted sample is
        // still a keyframe. The long interval keeps the count from making one.
        key_interval = 16'd1000;
        send_noise(60, 2);
        gen_noise(60);   feed(1'b1);
        idle(20);
        codec_en = 1'b0;
        idle(4);
        codec_en = 1'b1;
        idle(4);
        gen_noise(900);  feed(1'b0);
        wait_idle;
        ov = ov + 32'd1;
        send_noise(60, 2);
        key_interval = 16'd4;
        gen_noise(60);   feed(1'b1);                // dropped 200 clocks into a pass
        idle(71);
        gen_noise(900);  feed(1'b0);
        wait_idle;
        if (overruns !== ov + 32'd3) ok_over = 1'b0;
        send_noise(60, 3);
        gen_noise(60);   feed(1'b1);                // clear on the clock of a drop
        idle(71);
        gen_noise(900);
        next_order;
        drive_channels(order, 0, 127);
        clear = 1'b1;
        last_channel_now(order);
        clear = 1'b0;
        exp_clr = exp_clr + 1;
        if (overruns !== 32'd0) ok_over = 1'b0;
        wait_idle;
        send_noise(60, 3);
        row_end;

        // ---- the clock of the last byte of a coded sample ----
        row = 9;
        key_interval = 16'd1000;
        send_noise(60, 6);
        wait_idle;
        ov = overruns;
        gen_noise(60);
        feed(1'b1);                                 // P
        gen_noise(60);                              // Q
        next_order;
        drive_channels(order, 0, 127);
        wait_req;
        @(negedge clk);                             // the monitor has the length
        at_byte(cur_len);
        exp_accept = 1'b1;
        last_channel_now(order);
        exp_accept = 1'b0;
        idle(3);
        if (overruns !== ov) ok_over = 1'b0;
        gen_noise(60);                              // R, while Q is coded and sent
        next_order;
        drive_channels(order, 0, 127);
        wait_req;
        @(negedge clk);                             // the monitor has the length
        at_byte(cur_len - 1);
        last_channel_now(order);
        wait_idle;
        if (overruns !== ov + 32'd1) ok_over = 1'b0;
        send_noise(60, 2);
        row_end;

        // ---- the real rate ----
        row = 10;
        wait_idle;
        ov = overruns;
        t0 = cycle + 10;
        for (s = 0; s < 6; s = s + 1) begin
            gen_noise(900);
            while (cycle < t0 + s * PERIOD) @(negedge clk);
            exp_accept = 1'b1;
            for (n = 0; n < 128; n = n + 4) begin
                drive_channels(0, n, 4);
                if (n != 124) idle(79);
            end
            exp_accept = 1'b0;
        end
        row_end;
        if (overruns !== ov) ok_over = 1'b0;
        write_state;
        close_files;

        // ================================================== part C: reset
        row = 11;
        send_noise(60, 1);
        gen_noise(60);
        feed(1'b1);                                 // a coded sample
        idle(20);
        clear_pulse;                                // pending
        gen_noise(60);
        feed(1'b0);                                 // something for reset to zero
        idle(150);
        if (overruns !== 32'd1 || dut.u_codec.busy !== 1'b1 || dut.clr_pend !== 1'b1)
            reset_ok = 1'b0;
        do_reset;
        bad = n_lat;
        for (n = 0; n < 1000; n = n + 1) begin
            @(posedge clk); #1;
            if (e_req !== 1'b0 || dut.codec_done !== 1'b0 || seq_clr !== 1'b0) reset_ok = 1'b0;
        end
        if (n_lat != bad) reset_ok = 1'b0;
        tag = "rst";
        open_files;
        gen_noise(60);
        feed(1'b1);
        wait_req;
        if (e_flags !== 8'd6 || e_type !== 8'd0) reset_ok = 1'b0;    // a keyframe
        idle(1000);
        send_noise(60, 3);
        wait_idle;
        close_files;

        // ============================================== the continuous checks
        chk(v_lat == 0 && n_lat >= NS + 200,                  "request latency");
        chk(max_lat > 1 && max_lat <= 8 * 128 + 16,           "pass budget");
        chk(n_time >= NS && max_time < PERIOD && max_time > LAT_ON, "fits the sample period");
        chk(v_pause == 0 && n_ready > 40000,                  "source never pauses");
        chk(v_payw == 0 && n_payw > 10000 && n_offered_clk > 40000, "payload ready at request");
        chk(v_stable == 0 && n_offered_clk > 40000,           "fields stable");
        chk(v_len == 0 && n_type2 >= 100,                     "coded length");
        chk(v_buf == 0 && n_payw > 10000 && max_writes == 252, "buffer address");
        chk(v_fb == 0 && n_fb >= 8,                           "fallback reached");
        chk(v_run == 0 && n_run == 10,                        "run: counters");
        chk(ok_over,                                          "overrun count");
        chk(hit_last && hit_before && hit_252 && hit_253,     "boundary really hit");
        chk(v_clr == 0 && n_clr == exp_clr && n_clr >= 10,    "clear waits");
        chk(hit_pass && hit_wait && hit_send && hit_acc,      "clear really hit");
        chk(reset_ok,                                         "reset");
        chk(v_x == 0 && armed,                                "no unknown");

        $display("  latency %0d, sample to last byte at most %0d, at most %0d bytes written in a pass",
                 max_lat, max_time, max_writes);
        $display("  %0d requests, %0d coded, %0d seq clears, %0d clocks", n_lat, n_type2, n_clr, cycle);
        if (errors == 0 && checks == N_CHECKS) begin
            $display("ALL CHECKS PASSED (%0d)", checks);
            $finish;
        end else begin
            $display("THERE WERE FAILURES: %0d errors, %0d of %0d checks", errors, checks, N_CHECKS);
            $fatal(1, "tb_rev1_fast_codec failed");
        end
    end

    initial begin
        #15_000_000;                              // 1,500,000 clocks
        $display("THERE WERE FAILURES: timeout in row %0d", row);
        $fatal(1, "TIMEOUT");
    end

endmodule

`default_nettype wire
