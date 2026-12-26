// ============================================================================
// tb_rev1_emg_stage.sv -- does a sample come out as a RAW16 record with every
// channel in its place, whatever order it arrived in, and is a late one dropped
// whole?
// ----------------------------------------------------------------------------
// emg_stage drives source 0 of a real rec_mux. Source 1 is a "blocker" that can
// keep the multiplexer busy. The channel stream comes from the bench or from a
// real pattern_gen.
//
// The bench watches the CHANNEL stream (never emg_stage's outputs), stores each
// value by `ch`, and writes the expected record at sample_done. Whether a sample
// should be accepted is stated by the scenario, so a design that drops or keeps
// the wrong one disagrees with the file. tools/rev1/record.py does the compare.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_emg_stage;

    parameter integer SEED = 1;
    localparam integer N_CHECKS = 17;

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

    reg        rst_n = 1'b0;
    reg        clear = 1'b0;
    reg [31:0] tick  = 32'hFFFF_F000;          // wraps during the run
    always @(posedge clk) tick <= tick + 32'd1;

    // channel stream: bench or pattern_gen
    reg               b_valid = 1'b0;
    reg [6:0]         b_ch    = 7'd0;
    reg signed [15:0] b_value = 16'd0;
    reg               b_done  = 1'b0;
    reg               sel_pg  = 1'b0;
    reg               pg_start = 1'b0;
    reg               flag_realistic = 1'b0;
    reg               flag_codec     = 1'b0;

    wire               pg_valid, pg_done, pg_busy;
    wire [6:0]         pg_ch;
    wire signed [15:0] pg_value;

    pattern_gen #(.N_CH(128)) u_pg (
        .clk(clk), .rst_n(rst_n), .start(pg_start), .realistic(flag_realistic),
        .valid(pg_valid), .ch(pg_ch), .value(pg_value), .done(pg_done), .busy(pg_busy));

    wire               valid       = sel_pg ? pg_valid : b_valid;
    wire [6:0]         ch          = sel_pg ? pg_ch    : b_ch;
    wire signed [15:0] value       = sel_pg ? pg_value : b_value;
    wire               sample_done = sel_pg ? pg_done  : b_done;

    wire        e_req, e_valid;
    wire [7:0]  e_type, e_flags, e_data;
    wire [15:0] e_nch;
    wire [31:0] e_tcap;
    wire [8:0]  e_plen;
    wire [31:0] overruns;

    // blocker: type 4, 12 payload bytes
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
        .valid(valid), .ch(ch), .value(value), .sample_done(sample_done), .tick(tick),
        .flag_realistic(flag_realistic), .flag_codec(flag_codec),
        .codec_en(1'b0), .key_interval(16'd256), .seq_clr(),
        .emg_keyframes(), .emg_raw_fallbacks(),
        .s_req(e_req), .s_type(e_type), .s_flags(e_flags), .s_nch(e_nch),
        .s_tcap(e_tcap), .s_plen(e_plen), .s_gnt(s_gnt[0]), .s_valid(e_valid),
        .s_ready(s_ready[0]), .s_data(e_data), .emg_overruns(overruns));

    rec_mux #(.NSRC(4)) u_mux (
        .clk(clk), .rst_n(rst_n), .seq_clr(1'b0),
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

    // ------------------------------------------------------------------ monitor
    integer fd = 0, fe = 0;
    integer cycle = 0;

    reg [15:0] store [0:127];
    reg        exp_accept = 1'b0;              // set by the scenario
    integer    n_accept = 0, n_emg_gnt = 0;
    integer    emg_seq_n = 0, time_seq_n = 0;

    reg [31:0] q_tcap  [0:255];
    reg [7:0]  q_flags [0:255];
    integer    q_wr = 0, q_rd = 0;

    integer v_lat = 0, v_tcap = 0, v_flags = 0, v_const = 0, v_pause = 0;
    integer v_time = 0, v_stable = 0;
    integer n_lat = 0, n_ready = 0, n_time = 0, n_stable = 0;

    reg        acc_prev = 1'b0, req_prev = 1'b0;
    reg        sending = 1'b0;                 // from EMG grant to its eop
    reg        offered = 1'b0;                 // from s_req to the last byte taken
    reg [72:0] snap;                           // type, flags, n_ch, t_cap, length
    integer    taken = 0;                      // bytes taken of the current record
    integer    gnt_cycle = 0;
    reg        emg_open = 1'b0;
    reg        hit_256 = 1'b0, hit_255 = 1'b0;
    integer    overlap = 0;
    integer    phase = 0;
    integer    n_eop = 0;

    // records checked on the ports only
    reg [7:0]  port [0:511];
    integer    port_n = 0;

    integer j;
    wire take = e_valid && s_ready[0];

    always @(posedge clk) begin : monitor
        cycle = cycle + 1;
        if (!rst_n) begin
            acc_prev = 1'b0; req_prev = 1'b0; sending = 1'b0; offered = 1'b0;
            emg_open = 1'b0; taken = 0; port_n = 0;
        end else begin
            // ---- request latency ----
            if ((e_req && !req_prev) != acc_prev) v_lat = v_lat + 1;
            if (acc_prev) n_lat = n_lat + 1;

            // ---- fields stable ----
            if (e_req && !req_prev) begin
                offered = 1'b1;
                snap = {e_type, e_flags, e_nch, e_tcap, e_plen};
            end
            if (offered) begin
                n_stable = n_stable + 1;
                if ({e_type, e_flags, e_nch, e_tcap, e_plen} !== snap) v_stable = v_stable + 1;
            end

            // ---- grant ----
            if (s_gnt[0]) begin
                n_emg_gnt = n_emg_gnt + 1;
                if (e_tcap !== q_tcap[q_rd % 256]) v_tcap = v_tcap + 1;
                if (e_flags !== q_flags[q_rd % 256]) v_flags = v_flags + 1;
                q_rd = q_rd + 1;
                if (e_type !== 8'd0 || e_nch !== 16'd128 || e_plen !== 9'd256)
                    v_const = v_const + 1;
                gnt_cycle = cycle;
                sending = 1'b1;
                emg_open = 1'b1;
                taken = 0;
            end

            // ---- payload ----
            if (s_ready[0]) begin
                n_ready = n_ready + 1;
                if (e_valid !== 1'b1) v_pause = v_pause + 1;
            end
            if (sample_done && take && taken == 255) hit_256 = 1'b1;
            if (sample_done && take && taken == 254) hit_255 = 1'b1;
            if (take) begin
                taken = taken + 1;
                if (taken == 256) offered = 1'b0;
            end

            // ---- the channel stream ----
            if (valid) store[ch] = value;
            if (valid && sending && phase == 3) overlap = overlap + 1;
            if (sample_done && exp_accept) begin
                q_tcap[q_wr % 256]  = tick;
                q_flags[q_wr % 256] = {6'd0, flag_codec, flag_realistic};
                q_wr = q_wr + 1;
                n_accept = n_accept + 1;
                if (fe != 0) begin
                    $fwrite(fe, "0 %0h %0h 80 %0h ", {flag_codec, flag_realistic},
                            emg_seq_n, tick);
                    for (j = 0; j < 128; j = j + 1)
                        $fwrite(fe, "%02h%02h", store[j][7:0], store[j][15:8]);
                    $fwrite(fe, "\n");
                end
                emg_seq_n = emg_seq_n + 1;
            end
            acc_prev = sample_done && exp_accept;
            req_prev = e_req;

            // ---- stream ----
            if (prs_valid) begin
                if (fd != 0) $fwrite(fd, "%c", prs_data);
                if (prs_sop) port_n = 0;
                if (port_n < 512) port[port_n] = prs_data;
                port_n = port_n + 1;
            end
            if (prs_eop) begin
                n_eop = n_eop + 1;
                if (emg_open) begin
                    n_time = n_time + 1;
                    if (cycle - gnt_cycle != 284) v_time = v_time + 1;
                    emg_open = 1'b0;
                    sending = 1'b0;
                end
            end
        end
        if (s_ready[1] && blk_valid) blk_took = 1'b1;
    end

    // ------------------------------------------------------------------ stimulus
    integer sample_id = 0;
    reg [15:0] last_vals [0:127];              // by channel, of the last sample made

    // distinct for every (sample, channel): an odd multiplier permutes 16 bits
    task automatic new_sample;
        integer c, x;
        begin
            for (c = 0; c < 128; c = c + 1) begin
                x = (sample_id * 128 + c) * 40503;
                last_vals[c] = x[15:0];
            end
            if (sample_id == 0) begin
                last_vals[5] = 16'h8000; last_vals[6] = 16'h7FFF;
                last_vals[7] = 16'h00FF; last_vals[8] = 16'hFF00;
            end
            sample_id = sample_id + 1;
        end
    endtask

    function automatic integer order_ch(input integer order, input integer n);
        case (order)
            0:       order_ch = n / 4 + 32 * (n % 4);      // as spi_master
            1:       order_ch = 127 - n;
            2:       order_ch = n;
            default: order_ch = (n * 37) % 128;
        endcase
    endfunction

    // channels first..first+count-1 of the order; drives on falling edges
    task automatic drive_channels(input integer order, input integer first, input integer count);
        integer n;
        begin
            for (n = first; n < first + count; n = n + 1) begin
                @(negedge clk);
                b_valid = 1'b1;
                b_ch    = order_ch(order, n);
                b_value = last_vals[order_ch(order, n)];
                b_done  = (n == 127);
                if (order == 0 && n % 4 == 3 && n != 127) begin
                    @(negedge clk);
                    b_valid = 1'b0; b_done = 1'b0;
                    repeat (79) @(negedge clk);
                end
            end
            @(negedge clk);
            b_valid = 1'b0; b_done = 1'b0;
        end
    endtask

    // drive the last channel with sample_done on the current falling edge
    task automatic last_channel_now(input integer order);
        begin
            b_valid = 1'b1;
            b_ch    = order_ch(order, 127);
            b_value = last_vals[order_ch(order, 127)];
            b_done  = 1'b1;
            @(negedge clk);
            b_valid = 1'b0; b_done = 1'b0;
        end
    endtask

    task automatic send_sample(input integer order, input accept);
        begin
            new_sample;
            exp_accept = accept;
            drive_channels(order, 0, 128);
            exp_accept = 1'b0;
        end
    endtask

    // until nothing is offered or on the wire; bounded, so a broken design ends
    task automatic wait_idle;
        integer n, quiet;
        begin
            n = 0; quiet = 0;
            while (quiet < 40 && n < 4000) begin
                @(posedge clk); #1;
                n = n + 1;
                quiet = (!e_req && !e_valid && !blk_busy && !prs_valid && !sending)
                        ? quiet + 1 : 0;
            end
        end
    endtask

    // the falling edge of the clock in which payload byte `number` is taken
    task automatic at_byte(input integer number, output reached);
        integer n;
        begin
            n = 0; reached = 1'b0;
            while (!reached && n < 2000) begin
                @(negedge clk);
                n = n + 1;
                reached = take && taken == number - 1;
            end
        end
    endtask

    task automatic start_blocker;
        integer n;
        begin
            // the line is written now: the blocker is the next record out
            if (fe != 0) begin
                $fwrite(fe, "4 0 %0h 0 %0h ", time_seq_n, BLK_TCAP);
                for (n = 0; n < 12; n = n + 1) $fwrite(fe, "%02h", 8'hB0 + n[7:0]);
                $fwrite(fe, "\n");
            end
            time_seq_n = time_seq_n + 1;
            blk_hold = 1'b1;
            blk_go   = 1'b1;
            n = 0;
            while (!s_gnt[1] && n < 2000) begin @(posedge clk); #1; n = n + 1; end
        end
    endtask

    reg [8*512-1:0] outdir;
    reg [8*640-1:0] path;

    integer n, seed, bad;
    reg     ok, ok_a, ok_b;
    reg [31:0] ov;

    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        seed = SEED;
        $display("tb_rev1_emg_stage, SEED = %0d", SEED);
        $sformat(path, "%0s/tb_rev1_emg_stage.bin", outdir);
        fd = $fopen(path, "wb");
        if (fd == 0) $fatal(1, "cannot open the output file");
        $sformat(path, "%0s/tb_rev1_emg_stage.exp", outdir);
        fe = $fopen(path, "w");
        if (fe == 0) $fatal(1, "cannot open the expectation file");

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // ---- phase 1: four channel orders ----
        phase = 1;
        for (n = 0; n < 4; n = n + 1) begin
            flag_realistic = n[0];
            flag_codec     = n[1];
            send_sample(n, 1'b1);
            wait_idle;
        end
        flag_codec = 1'b0;

        // ---- phase 2: the real pattern generator ----
        phase = 2;
        sel_pg = 1'b1;
        exp_accept = 1'b1;
        for (n = 0; n < 8; n = n + 1) begin
            @(negedge clk);
            flag_realistic = (n >= 4);
            pg_start = 1'b1;
            @(negedge clk);
            pg_start = 1'b0;
            repeat (398) @(negedge clk);
        end
        wait_idle;
        exp_accept = 1'b0;
        sel_pg = 1'b0;
        flag_realistic = 1'b0;

        // ---- phase 3: write N+1 while N is being sent ----
        phase = 3;
        send_sample(2, 1'b1);
        for (n = 0; n < 3; n = n + 1) begin
            new_sample;
            drive_channels(n == 1 ? 1 : 2, 0, 127);      // overlaps the record on the wire
            ok = sending;
            wait_idle;
            @(negedge clk);
            exp_accept = 1'b1;
            last_channel_now(n == 1 ? 1 : 2);
            exp_accept = 1'b0;
        end
        wait_idle;
        chk(overruns == 32'd0, "no overrun in phases 1 to 3");
        chk(overlap >= 100, "overlap really happened");

        // ---- phase 4: overrun while the multiplexer is held ----
        phase = 4;
        start_blocker;
        flag_realistic = 1'b1; flag_codec = 1'b0;
        send_sample(2, 1'b1);                             // X waits
        repeat (20) @(negedge clk);
        flag_realistic = 1'b0; flag_codec = 1'b1;
        send_sample(1, 1'b0);                             // Y dropped
        send_sample(3, 1'b0);                             // Z dropped
        repeat (20) @(negedge clk);
        blk_hold = 1'b0;                                  // blocker, then X
        wait_idle;
        send_sample(2, 1'b1);                             // W
        wait_idle;
        chk(overruns == 32'd2, "overrun count: 2 after phase 4");
        flag_codec = 1'b0;

        // ---- phase 5: the clock of the last payload byte ----
        phase = 5;
        ov = overruns;
        send_sample(2, 1'b1);                             // P, being sent
        new_sample;                                       // Q
        drive_channels(2, 0, 127);
        at_byte(256, ok);
        exp_accept = 1'b1;
        last_channel_now(2);
        exp_accept = 1'b0;
        repeat (3) @(negedge clk);
        chk(ok && overruns == ov, "overrun count: +0 on the last byte");
        new_sample;                                       // R, while Q is being sent
        drive_channels(2, 0, 127);
        at_byte(255, ok);
        last_channel_now(2);
        wait_idle;
        chk(ok && overruns == ov + 32'd1, "overrun count: +1 one clock earlier");
        chk(hit_256 && hit_255, "boundary really hit");

        // ---- phase 6: clear ----
        phase = 6;
        @(negedge clk);
        clear = 1'b1;
        @(negedge clk);
        clear = 1'b0;
        @(negedge clk);
        ok_a = (overruns == 32'd0);
        start_blocker;
        send_sample(2, 1'b1);                             // S waits
        send_sample(2, 1'b0);                             // dropped, counts 1
        ok_b = (overruns == 32'd1);
        new_sample;                                       // dropped with clear
        drive_channels(2, 0, 127);
        clear = 1'b1;
        last_channel_now(2);
        clear = 1'b0;
        @(negedge clk);
        ok_b = ok_b && (overruns == 32'd0);
        blk_hold = 1'b0;
        wait_idle;
        chk(ok_a, "clear: 0 after clear");
        chk(ok_b, "clear: 0 when it meets a drop");

        chk(n_emg_gnt == n_accept && n_accept > 0, "dropped sample not sent");

        // ---- phase 7: reset while a record is being sent ----
        phase = 7;
        $fclose(fd); $fclose(fe);
        fd = 0; fe = 0;
        send_sample(2, 1'b1);
        send_sample(2, 1'b0);                             // a drop, so reset has something to zero
        send_sample(2, 1'b1);
        n = 0;
        while (!(sending && taken >= 50) && n < 2000) begin @(negedge clk); n = n + 1; end
        ok = sending;
        rst_n = 1'b0;
        @(posedge clk); #1;
        ok = ok && s_gnt === 4'd0 && prs_valid === 1'b0 && e_req === 1'b0
             && e_valid === 1'b0 && overruns === 32'd0;
        repeat (3) @(negedge clk);
        q_rd = q_wr;
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        port_n = 0;
        send_sample(3, 1'b1);
        wait_idle;
        bad = 0;
        if (port_n != 284) bad = bad + 1;
        if (port[0] !== 8'h5A || port[1] !== 8'hA5 || port[2] !== 8'h00) bad = bad + 1;
        for (n = 4; n < 8; n = n + 1) if (port[n] !== 8'h00) bad = bad + 1;       // seq 0
        for (n = 20; n < 24; n = n + 1) if (port[n] !== 8'h00) bad = bad + 1;     // offset 0
        for (n = 0; n < 128; n = n + 1)
            if ({port[24 + 2*n + 1], port[24 + 2*n]} !== last_vals[n]) bad = bad + 1;
        chk(ok && bad == 0, "reset");

        // ---- the continuous monitors ----
        chk(v_lat == 0 && n_lat >= 20,          "request latency");
        chk(v_tcap == 0 && n_emg_gnt >= 20,     "t_cap");
        chk(v_flags == 0 && n_emg_gnt >= 20,    "flags");
        chk(v_const == 0 && n_emg_gnt >= 20,    "constants");
        chk(v_pause == 0 && n_ready >= 20*256,  "source never pauses");
        chk(v_time == 0 && n_time >= 20,        "record time");
        chk(v_stable == 0 && n_stable > 20*256, "fields stable");

        $display("  %0d EMG records, %0d clocks", n_emg_gnt, cycle);
        if (errors == 0 && checks == N_CHECKS) begin
            $display("ALL CHECKS PASSED (%0d)", checks);
            $finish;
        end else begin
            $display("THERE WERE FAILURES: %0d errors, %0d of %0d checks", errors, checks, N_CHECKS);
            $fatal(1, "tb_rev1_emg_stage failed");
        end
    end

    initial begin
        #2_000_000;                               // 200,000 clocks
        $display("THERE WERE FAILURES: timeout in phase %0d", phase);
        $fatal(1, "TIMEOUT");
    end

endmodule

`default_nettype wire
