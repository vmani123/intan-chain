// ============================================================================
// tb_rev1_backchan.sv -- messages from the ESP (backchan_rx).
// ----------------------------------------------------------------------------
// The bench builds its frames with its own bit-serial CRC and judges the
// module only by its ports: a log of every strobe with its fields and tick,
// and the changes of the four counters.
//
// Two copies of the device, one after the other. "fast" has 32 clocks per bit
// and a gap limit of three characters, for the many framing cases. "full" has
// every parameter at its default, for the true bit rate, baud error and the
// 20 ms gap; it is kept short because it is slow to simulate.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_backchan;

    parameter integer SEED = 1;

    localparam integer EXPECTED_CHECKS = 1405;

    integer checks = 0;
    integer errors = 0;
    integer seed;
    reg [255:0] last_fail = 0;

    task chk(input cond, input [255:0] name);
        begin
            checks = checks + 1;
            if (cond !== 1'b1) begin
                errors = errors + 1;
                // The first 40, then the first of every further kind.
                if (errors <= 40 || name !== last_fail)
                    $display("  FAIL  %0s  at %0t", name, $time);
                last_fail = name;
            end
        end
    endtask

    backchan_rig #(.FAST(1)) fast ();
    backchan_rig #(.FAST(0)) full ();

    localparam integer DIV  = 32;
    localparam integer HALF = DIV / 2;
    localparam integer GAP  = 960;
    localparam integer CHR  = 10 * DIV;

    initial begin
        #1_000_000_000;
        $fatal(1, "watchdog: the bench did not finish");
    end

    function [127:0] rnd128(input integer dummy);
        rnd128 = {$random(seed), $random(seed), $random(seed), $random(seed)};
    endfunction

    // A number from 0 to n-1.
    function integer rnd(input integer n);
        rnd = {$random(seed)} % n;
    endfunction

    // Send one good ACK carrying off, directly.
    task good_ack(input [31:0] off);
        begin
            fast.mk(8'h01, 4, {96'd0, off});
            fast.send(fast.frlen);
        end
    endtask

    // ---------------- golden frames ----------------
    // len bytes, first byte in the highest used position of bytes_.
    task golden(input [7:0] typ, input integer plen, input [127:0] payload,
                input integer len, input [167:0] bytes_);
        integer i, k;
        reg     same;
        begin
            fast.mk(typ, plen, payload);
            same = (fast.frlen == len);
            for (i = 0; i < len; i = i + 1) begin
                if (fast.fr[i] !== bytes_[8 * (len - 1 - i) +: 8]) same = 1'b0;
                fast.fr[i] = bytes_[8 * (len - 1 - i) +: 8];
            end
            chk(same, "golden: mk builds the reference bytes");
            k = (fast.nlen(typ) >= 0) ? 1 : 0;
            fast.snap;
            fast.send(len);
            fast.quiet_line;
            fast.expect_delta(k, k, 1 - k, 0, 0, "golden: counts");
            if (k == 1)
                chk(fast.last_is(typ, fast.fields_of(typ, payload)), "golden: fields");
        end
    endtask

    task one_type(input [7:0] typ, input [127:0] payload);
        begin
            fast.mk(typ, fast.nlen(typ), payload);
            fast.snap;
            fast.send(fast.frlen);
            fast.quiet_line;
            fast.expect_delta(1, 1, 0, 0, 0, "types: counts");
            chk(fast.last_is(typ, fast.fields_of(typ, payload)), "types: fields");
        end
    endtask

    // ---------------- damaged and truncated frames ----------------
    // Six kinds of frame: the four known ones, then unknown with N = 5 and 16.
    function [7:0] dtype(input integer k);
        dtype = (k < 4) ? 8'(k + 1) : (k == 4) ? 8'h07 : 8'h05;
    endfunction

    function integer dlen(input integer k);
        dlen = (k == 0) ? 4 : (k == 1) ? 8 : (k == 2) ? 6 : (k == 3) ? 1 : (k == 4) ? 5 : 16;
    endfunction

    reg [127:0] dpay [0:17];      // three payloads for each of the six

    task make_payloads;
        integer      k, p;
        reg [127:0]  v;
        begin
            for (k = 0; k < 6; k = k + 1)
                for (p = 0; p < 3; p = p + 1) begin
                    v = rnd128(0);
                    if (p == 2) begin
                        if (dlen(k) >= 3) v[23:0] = 24'h10_09_C3;
                        else              v[7:0]  = 8'hC3;
                    end
                    dpay[3 * k + p] = v;
                end
        end
    endtask

    task corrupt;
        integer      k, p, j, m, L, n, newlen;
        integer      want;          // 0 either, 1 frame, 2 CRC
        reg [7:0]    x, newtype;
        reg [31:0]   off;
        reg          ok;
        begin
            for (k = 0; k < 6; k = k + 1)
            for (p = 0; p < 3; p = p + 1) begin
                n = dlen(k);
                L = n + 5;
                for (j = 0; j < L; j = j + 1)
                for (m = 0; m < 2; m = m + 1) begin
                    fast.mk(dtype(k), n, dpay[3 * k + p]);
                    x = 8'(1 + rnd(255));
                    fast.fr[j] = fast.fr[j] ^ x;
                    newtype = fast.fr[1];
                    newlen  = fast.fr[2];
                    if (j == 0)      want = 1;
                    else if (j == 1) want = (fast.nlen(newtype) >= 0 && fast.nlen(newtype) != n) ? 1 : 2;
                    else if (j == 2) want = (fast.nlen(dtype(k)) >= 0 || newlen > 16) ? 1 : 0;
                    else             want = 2;
                    fast.snap;
                    fast.send(L);
                    if (m == 1) fast.quiet_line;
                    off = $random(seed);
                    good_ack(off);
                    fast.quiet_line;
                    ok = fast.d_stb(0) == 1 && fast.d_good(0) == 1 && fast.d_unk(0) == 0 &&
                         fast.d_crc(0) + fast.d_frm(0) == 1 &&
                         (want != 1 || fast.d_frm(0) == 1) &&
                         (want != 2 || fast.d_crc(0) == 1) &&
                         fast.last_is(8'h01, {32'd0, off});
                    chk(ok, "corrupt");
                    if (ok !== 1'b1 && errors <= 10)
                        $display("        type %h payload %0d byte %0d mode %0d xor %h: stb %0d crc %0d frame %0d",
                                 dtype(k), p, j, m, x, fast.d_stb(0), fast.d_crc(0), fast.d_frm(0));
                end
            end
        end
    endtask

    task trunc;
        integer      k, p, j, m, L, n;
        reg [31:0]   off;
        reg          ok;
        begin
            for (k = 0; k < 6; k = k + 1)
            for (p = 0; p < 3; p = p + 1) begin
                n = dlen(k);
                L = n + 5;
                for (j = 1; j < L; j = j + 1)
                for (m = 0; m < 2; m = m + 1) begin
                    fast.mk(dtype(k), n, dpay[3 * k + p]);
                    fast.snap;
                    fast.send(j);
                    if (m == 1) fast.quiet_line;
                    off = $random(seed);
                    good_ack(off);
                    fast.quiet_line;
                    ok = fast.d_stb(0) == 1 && fast.d_good(0) == 1 && fast.d_unk(0) == 0 &&
                         fast.d_crc(0) + fast.d_frm(0) == 1 &&
                         fast.last_is(8'h01, {32'd0, off});
                    chk(ok, "trunc");
                    if (ok !== 1'b1 && errors <= 10)
                        $display("        type %h payload %0d cut %0d mode %0d: stb %0d crc %0d frame %0d",
                                 dtype(k), p, j, m, fast.d_stb(0), fast.d_crc(0), fast.d_frm(0));
                end
            end
        end
    endtask

    // ---------------- 40 frames with no pause ----------------
    reg [7:0]  want_t [0:39];
    reg [63:0] want_f [0:39];

    task b2b;
        integer      i, nk, nu, n, base;
        reg [7:0]    typ;
        reg [127:0]  pay;
        reg          ok;
        begin
            nk = 0;
            nu = 0;
            fast.snap;
            for (i = 0; i < 40; i = i + 1) begin
                if (rnd(4) == 0) begin
                    typ = 8'(5 + rnd(251));
                    n   = rnd(17);
                end else begin
                    typ = 8'(1 + rnd(4));
                    n   = fast.nlen(typ);
                end
                pay = rnd128(0);
                fast.mk(typ, n, pay);
                fast.send(fast.frlen);
                if (fast.nlen(typ) >= 0) begin
                    want_t[nk] = typ;
                    want_f[nk] = fast.fields_of(typ, pay);
                    nk = nk + 1;
                end else nu = nu + 1;
            end
            fast.quiet_line;
            fast.expect_delta(nk, nk, nu, 0, 0, "b2b: counts");
            base = fast.s_log;
            ok = 1'b1;
            for (i = 0; i < nk; i = i + 1)
                if (fast.log_t[base + i] !== want_t[i] || fast.log_f[base + i] !== want_f[i])
                    ok = 1'b0;
            chk(ok, "b2b: each logged once, in order");
            chk(nk > 0 && nu > 0, "b2b: known and unknown both sent");
        end
    endtask

    // ---------------- the whole run ----------------
    integer     i, j, k, n, t, ok_i;
    reg [31:0]  t0, off, v0, v1, v2, v3, v4;
    reg [127:0] pay;
    reg [7:0]   typ;

    initial begin
        seed = SEED;
        fast.start;
        chk(fast.all_zero(0), "reset: all outputs 0");

        // crc_check: the bench's own CRC.
        t0 = 32'h0000_FFFF;
        for (i = 0; i < 9; i = i + 1) t0[15:0] = fast.bench_crc(t0[15:0], 8'h31 + 8'(i));
        chk(t0[15:0] === 16'h29B1, "crc_check");

        golden(8'h01, 4, 128'h12345678, 9, 168'hC3_01_04_78_56_34_12_4C_12);
        golden(8'h01, 4, 128'hC3C3C3C3, 9, 168'hC3_01_04_C3_C3_C3_C3_41_3F);
        golden(8'h02, 8, 128'h01234567_89ABCDEF, 13,
               168'hC3_02_08_EF_CD_AB_89_67_45_23_01_B8_36);
        golden(8'h03, 6, 128'h03E7_6A4F1C80, 11, 168'hC3_03_06_80_1C_4F_6A_E7_03_A1_5C);
        golden(8'h04, 1, 128'h0, 6, 168'hC3_04_01_00_6D_23);
        golden(8'h04, 1, 128'h1, 6, 168'hC3_04_01_01_4C_33);
        golden(8'h7F, 0, 128'h0, 5, 168'hC3_7F_00_68_05);
        golden(8'h05, 16, 128'h0F0E0D0C_0B0A0908_07060504_03020100, 21,
               168'hC3_05_10_00_01_02_03_04_05_06_07_08_09_0A_0B_0C_0D_0E_0F_01_0A);

        // types
        for (i = 1; i <= 4; i = i + 1) begin
            one_type(8'(i), 128'h0);
            one_type(8'(i), {128{1'b1}});
            one_type(8'(i), {16{8'hC3}});
            one_type(8'(i), 128'h100F0E0D_0C0B0A09_08070605_04030201);
            for (j = 0; j < 8; j = j + 1) one_type(8'(i), rnd128(0));
        end
        one_type(8'h04, 128'h00);
        one_type(8'h04, 128'h01);
        one_type(8'h04, 128'h02);
        one_type(8'h04, 128'hC3);

        b2b;

        // latency
        for (i = 1; i <= 4; i = i + 1) begin
            fast.quiet_line;
            fast.mk(8'(i), fast.nlen(8'(i)), rnd128(0));
            fast.snap;
            fast.send(fast.frlen);
            t0 = fast.t_start;
            fast.quiet_line;
            fast.expect_delta(1, 1, 0, 0, 0, "latency: counts");
            chk(fast.last_tick(0) === t0 + 6 + HALF + 9 * DIV, "latency: exact");
        end

        // tick_plain: the tick wraps inside the frame.
        fast.quiet_line;
        fast.tick = 32'hFFFF_FFFF - 1000;
        pay = {80'd0, 16'd500, 32'h1234_5678};
        fast.mk(8'h03, 6, pay);
        fast.snap;
        fast.send_byte(fast.fr[0], 1'b1);
        t0 = fast.t_start;
        for (i = 1; i < fast.frlen; i = i + 1) fast.send_byte(fast.fr[i], 1'b1);
        chk(fast.tick < t0, "tick_plain: tick wrapped");
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 0, "tick_plain: counts");
        chk(fast.time_tick === t0 + 3 + HALF + 9 * DIV, "tick_plain: exact");

        // tick_late: a false start holds the TIME back until the gap.
        fast.snap;
        fast.send_byte(8'hC3, 1'b1);
        fast.send_byte(8'h05, 1'b1);
        fast.send_byte(8'h10, 1'b1);
        fast.send_byte(fast.fr[0], 1'b1);
        t0 = fast.t_start;
        for (i = 1; i < fast.frlen; i = i + 1) fast.send_byte(fast.fr[i], 1'b1);
        chk(fast.d_stb(0) == 0, "tick_late: held before the gap");
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 1, "tick_late: counts");
        chk(fast.last_is(8'h03, fast.fields_of(8'h03, pay)), "tick_late: fields");
        chk(fast.last_tick(0) - t0 > GAP, "tick_late: delivered after the gap");
        chk(fast.time_tick === t0 + 3 + HALF + 9 * DIV, "tick_late: exact");

        make_payloads;
        corrupt;
        trunc;

        // len_bad
        for (i = 1; i <= 4; i = i + 1)
            for (n = 0; n <= 16; n = n + 1)
                if (n != fast.nlen(8'(i))) begin
                    fast.mk(8'(i), n, rnd128(0) & {16{8'h3F}});
                    fast.snap;
                    fast.send(fast.frlen);
                    fast.quiet_line;
                    fast.expect_delta(0, 0, 0, 0, 1, "len_bad");
                end

        // len_now: refused at the length byte.
        fast.snap;
        fast.send_byte(8'hC3, 1'b1);
        fast.send_byte(8'h09, 1'b1);
        fast.send_byte(8'h11, 1'b1);
        t0 = fast.t_start + 2 + HALF + 9 * DIV;       // the stop sample
        chk(fast.d_frm(0) == 1 && fast.err_tick - t0 >= 1 && fast.err_tick - t0 <= 10,
            "len_now: 17");
        fast.quiet_line;
        fast.snap;
        fast.send_byte(8'hC3, 1'b1);
        fast.send_byte(8'h01, 1'b1);
        fast.send_byte(8'h05, 1'b1);
        t0 = fast.t_start + 2 + HALF + 9 * DIV;
        chk(fast.d_frm(0) == 1 && fast.err_tick - t0 >= 1 && fast.err_tick - t0 <= 10,
            "len_now: ACK of 5");
        fast.quiet_line;

        // unknown
        for (k = 0; k < 5; k = k + 1) begin
            typ = (k == 0) ? 8'h00 : (k == 1) ? 8'h05 : (k == 2) ? 8'h7F :
                  (k == 3) ? 8'hC3 : 8'hFF;
            for (j = 0; j < 4; j = j + 1) begin
                n = (j == 0) ? 0 : (j == 1) ? 1 : (j == 2) ? 15 : 16;
                fast.mk(typ, n, rnd128(0));
                fast.snap;
                fast.send(fast.frlen);
                off = $random(seed);
                good_ack(off);
                fast.quiet_line;
                fast.expect_delta(1, 1, 1, 0, 0, "unknown: counts");
                chk(fast.last_is(8'h01, {32'd0, off}), "unknown: next frame");
            end
        end

        // unk_short
        fast.mk(8'h05, 10, 128'h0A090807_06050403_0201);
        fast.fr[2] = 8'h03;
        fast.snap;
        fast.send(fast.frlen);
        good_ack(32'h1111_2222);
        fast.quiet_line;
        chk(fast.d_stb(0) == 1 && fast.d_unk(0) == 0 && fast.d_crc(0) + fast.d_frm(0) == 1,
            "unk_short");

        // count_two
        fast.snap;
        for (i = 0; i < 2; i = i + 1) begin
            fast.mk(8'h01, 4, 128'h0403_0201);
            fast.fr[4] = fast.fr[4] ^ 8'h10;
            fast.send(fast.frlen);
        end
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 2, 0, "count_two");

        // count_good
        fast.snap;
        fast.mk(8'h04, 2, 128'h0101);
        fast.send(fast.frlen);
        fast.mk(8'h04, 1, 128'h01);
        fast.send(fast.frlen);
        fast.mk(8'h04, 2, 128'h0101);
        fast.send(fast.frlen);
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 2, "count_good");

        // count_unknown: a good frame of unknown type also ends the uncounted run.
        fast.snap;
        fast.mk(8'h04, 2, 128'h0101);
        fast.send(fast.frlen);
        fast.mk(8'h7F, 0, 128'h0);
        fast.send(fast.frlen);
        fast.mk(8'h04, 2, 128'h0101);
        fast.send(fast.frlen);
        fast.quiet_line;
        fast.expect_delta(0, 0, 1, 0, 2, "count_unknown");

        // count_gap
        fast.snap;
        fast.send_byte(8'h55, 1'b1);
        fast.quiet_line;
        fast.send_byte(8'h55, 1'b1);
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 0, 2, "count_gap");

        // count_gap_bad: a byte with a bad stop bit restarts the gap counter.
        fast.snap;
        fast.send_byte(8'h55, 1'b0);
        fast.quiet_line;
        fast.send_byte(8'h55, 1'b0);
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 0, 2, "count_gap_bad");

        // gap_ok, gap_bad
        for (j = 0; j < 2; j = j + 1) begin
            fast.mk(8'h01, 4, 128'h0403_0201);
            fast.snap;
            for (i = 0; i < fast.frlen; i = i + 1) begin
                fast.send_byte(fast.fr[i], 1'b1);
                if (i == 4) fast.wait_clks(j == 0 ? GAP - HALF - 10 : GAP + 10);
            end
            fast.quiet_line;
            if (j == 0) begin
                fast.expect_delta(1, 1, 0, 0, 0, "gap_ok");
                chk(fast.last_is(8'h01, 64'h0403_0201), "gap_ok: fields");
            end else
                fast.expect_delta(0, 0, 0, 0, 2, "gap_bad");
        end

        // stop_bad
        fast.mk(8'h02, 8, 128'h08070605_04030201);
        fast.snap;
        for (i = 0; i < 5; i = i + 1) fast.send_byte(fast.fr[i], i != 4);
        fast.wait_clks(2 * CHR);
        good_ack(32'h0000_0BAD);
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 1, "stop_bad");
        chk(fast.last_is(8'h01, 64'h0BAD), "stop_bad: fields");

        // stop_bad_c3: a C3 with a low stop bit does not start a frame.
        fast.mk(8'h01, 4, 128'h0403_0201);
        fast.snap;
        fast.send_byte(fast.fr[0], 1'b0);
        fast.wait_clks(CHR);
        for (i = 1; i < fast.frlen; i = i + 1) fast.send_byte(fast.fr[i], 1'b1);
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 0, 1, "stop_bad_c3");

        // stuck_low
        fast.snap;
        fast.rx = 1'b0;
        fast.wait_clks(50 * CHR);
        fast.rx = 1'b1;
        fast.wait_clks(2 * DIV);
        good_ack(32'h0000_57CC);
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 1, "stuck_low");

        // glitch
        fast.snap;
        for (i = 0; i < 20; i = i + 1) begin
            n = (i == 0) ? 1 : (i == 1) ? HALF - 4 : 1 + rnd(HALF - 4);
            fast.rx = 1'b0;
            fast.wait_clks(n);
            fast.rx = 1'b1;
            fast.wait_clks(CHR);
        end
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 0, 0, "glitch");

        // noise: stray bytes between frames.
        for (i = 0; i < 300; i = i + 1) begin
            fast.snap;
            n = rnd(16);
            for (j = 0; j < n; j = j + 1) begin
                t = rnd(4);
                typ = (t == 0) ? 8'hC3 : (t == 1) ? 8'(rnd(16)) : 8'(rnd(256));
                fast.send_byte(typ, 1'b1);
            end
            good_ack(32'(i));
            fast.quiet_line;
            chk(fast.d_stb(0) == 1 && fast.d_good(0) == 1 && fast.last_is(8'h01, 64'(i)),
                "noise");
        end

        // noise_line: random levels.
        fast.snap;
        for (i = 0; i < 200; i = i + 1) begin
            fast.rx = 1'($random(seed));
            fast.wait_clks(1 + rnd(3 * DIV));
        end
        fast.rx = 1'b1;
        fast.quiet_line;
        good_ack(32'h0000_1234);
        fast.quiet_line;
        chk(fast.d_stb(0) == 1 && fast.d_good(0) == 1 && fast.last_is(8'h01, 64'h1234),
            "noise_line");

        // enable_off
        fast.quiet_line;
        good_ack(32'hAAAA_5555);
        fast.quiet_line;
        fast.mk(8'h01, 4, 128'h0403_0201);
        fast.snap;
        v0 = fast.msgs_good; v1 = fast.msgs_unknown; v2 = fast.err_crc;
        v3 = fast.err_frame; v4 = fast.ack_off;
        for (i = 0; i < 4; i = i + 1) fast.send_byte(fast.fr[i], 1'b1);
        fast.enable = 1'b0;
        good_ack(32'h0000_0FF0);
        fast.quiet_line;
        chk(fast.msgs_good === v0 && fast.msgs_unknown === v1 && fast.err_crc === v2 &&
            fast.err_frame === v3 && fast.ack_off === v4 && v4 === 32'hAAAA_5555,
            "enable_off: all held");
        fast.enable = 1'b1;
        fast.quiet_line;
        good_ack(32'h0000_0E0E);
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 0, "enable_off: counts");
        chk(fast.last_is(8'h01, 64'h0E0E), "enable_off: fields");

        // enable_byte: enable falls inside a character. The receiver must
        // forget it, or its remains arrive later as a stray byte.
        fast.snap;
        fast.rx = 1'b0;
        fast.wait_clks(3 * DIV);
        fast.rx = 1'b1;
        fast.wait_clks(DIV);
        fast.enable = 1'b0;
        fast.wait_clks(3);
        fast.enable = 1'b1;
        fast.quiet_line;
        fast.expect_delta(0, 0, 0, 0, 0, "enable_byte");

        // clear
        fast.mk(8'h01, 4, 128'h0403_0201);
        fast.fr[4] = 8'h77;
        fast.send(fast.frlen);
        fast.quiet_line;
        fast.send_byte(8'h55, 1'b1);
        fast.quiet_line;
        fast.mk(8'h09, 2, 128'h0201);
        fast.send(fast.frlen);
        good_ack(32'd1);
        fast.quiet_line;
        chk(fast.msgs_good != 0 && fast.msgs_unknown != 0 && fast.err_crc != 0 &&
            fast.err_frame != 0, "clear: all four non-zero first");
        v4 = fast.ack_off;
        fast.clear = 1'b1;
        fast.wait_clks(1);
        fast.clear = 1'b0;
        chk(fast.msgs_good === 0 && fast.msgs_unknown === 0 && fast.err_crc === 0 &&
            fast.err_frame === 0 && fast.ack_off === v4, "clear: zeroed");
        fast.clear = 1'b1;
        fast.snap;
        good_ack(32'd2);
        fast.quiet_line;
        fast.clear = 1'b0;
        fast.wait_clks(2);
        chk(fast.msgs_good === 0 && fast.d_stb(0) == 1 && fast.ack_off === 32'd2,
            "clear: wins over the count");
        fast.send_byte(8'h55, 1'b1);
        fast.quiet_line;
        chk(fast.err_frame === 1, "clear: counting again");
        fast.enable = 1'b0;
        fast.clear = 1'b1;
        fast.wait_clks(1);
        fast.clear = 1'b0;
        chk(fast.err_frame === 0, "clear: while disabled");
        fast.enable = 1'b1;
        fast.quiet_line;

        // reset_mid
        fast.mk(8'h01, 4, 128'h0403_0201);
        for (i = 0; i < 4; i = i + 1) fast.send_byte(fast.fr[i], 1'b1);
        fast.rst_n = 1'b0;
        fast.wait_clks(3);
        fast.rst_n = 1'b1;
        chk(fast.all_zero(0), "reset_mid: all outputs 0");
        fast.snap;
        good_ack(32'h0000_0E5E);
        fast.quiet_line;
        fast.expect_delta(1, 1, 0, 0, 0, "reset_mid: counts");

        chk(fast.bad_one == 0,   "fast: m_one");
        chk(fast.bad_hold == 0,  "fast: m_hold");
        chk(fast.bad_known == 0, "fast: m_known");
        fast.run = 1'b0;

        // ---------------- full rate ----------------
        full.start;
        for (k = 0; k < 3; k = k + 1) begin
            full.bit_ns = 8680.6 * (k == 0 ? 1.00 : k == 1 ? 0.98 : 1.02);
            full.snap;
            full.mk(8'h01, 4, 128'hFF00AA55);
            full.send(full.frlen);
            chk(full.d_stb(0) == 1 && full.last_is(8'h01, 64'hFF00AA55), "f_baud: ACK 1");
            full.mk(8'h01, 4, 128'h00FF0180);
            full.send(full.frlen);
            chk(full.d_stb(0) == 2 && full.last_is(8'h01, 64'h00FF0180), "f_baud: ACK 2");
            full.mk(8'h03, 6, 128'h03E7_6A4F1C80);
            full.send_byte(full.fr[0], 1'b1);
            t0 = full.t_start;
            for (i = 1; i < full.frlen; i = i + 1) full.send_byte(full.fr[i], 1'b1);
            #(30 * full.bit_ns);
            full.expect_delta(3, 3, 0, 0, 0, "f_baud: counts");
            chk(full.last_is(8'h03, 64'h03E7_6A4F1C80), "f_baud: TIME");
            if (k == 0) begin
                off = full.time_tick - t0;
                chk(off >= 7914 && off <= 7918, "f_tick");
            end
        end

        full.bit_ns = 8680.6;
        for (j = 0; j < 2; j = j + 1) begin
            full.mk(8'h01, 4, 128'h0403_0201 + j);
            full.snap;
            for (i = 0; i < full.frlen; i = i + 1) begin
                full.send_byte(full.fr[i], 1'b1);
                if (i == 4) begin
                    if (j == 0) #19_000_000;
                    else        #21_000_000;
                end
            end
            #(30 * full.bit_ns);
            if (j == 0) begin
                full.expect_delta(1, 1, 0, 0, 0, "f_gap_ok");
                chk(full.last_is(8'h01, 64'h0403_0201), "f_gap_ok: fields");
            end else
                full.expect_delta(0, 0, 0, 0, 2, "f_gap_bad");
        end

        chk(full.bad_one == 0,   "full: m_one");
        chk(full.bad_hold == 0,  "full: m_hold");
        chk(full.bad_known == 0, "full: m_known");

        $display("seed %0d: %0d checks, %0d errors", SEED, checks, errors);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end
        $fatal(1, "FAILED: %0d errors, %0d checks of %0d", errors, checks, EXPECTED_CHECKS);
    end

endmodule

// ============================================================================
// backchan_rig -- one device with its clock, tick, line and monitors.
// ----------------------------------------------------------------------------
// Tasks start and end just after a falling clock edge (FAST = 1). With
// FAST = 0 the line is driven with real delays, unrelated to the clock, and
// the device keeps all its default parameters.
// ============================================================================
module backchan_rig #(
    parameter integer FAST = 1
);

    localparam integer DIV = 32;       // of the fast device
    localparam integer GAP = 960;

    reg         run    = 1'b0;
    reg         clk    = 1'b0;
    reg         rst_n  = 1'b0;
    reg         enable = 1'b1;
    reg         clear  = 1'b0;
    reg         rx     = 1'b1;
    reg  [31:0] tick   = 32'd0;

    wire        ack_stb, range_stb, time_stb, link_stb;
    wire [31:0] ack_off, range_from, range_to, time_unix_s, time_tick;
    wire [15:0] time_ms;
    wire [7:0]  link_state;
    wire [31:0] msgs_good, msgs_unknown, err_crc, err_frame;

    initial forever begin
        if (!run) @(posedge run);
        #5.208 clk = 1'b1;
        #5.208 clk = 1'b0;
    end

    always @(posedge clk) tick <= tick + 1;

    generate
        if (FAST != 0) begin : g
            backchan_rx #(.CLK_HZ(32000), .BAUD(1000), .GAP_CLKS(GAP)) dut (
                .clk(clk), .rst_n(rst_n), .enable(enable), .clear(clear), .rx(rx), .tick(tick),
                .ack_stb(ack_stb), .ack_off(ack_off),
                .range_stb(range_stb), .range_from(range_from), .range_to(range_to),
                .time_stb(time_stb), .time_unix_s(time_unix_s), .time_ms(time_ms),
                .time_tick(time_tick), .link_stb(link_stb), .link_state(link_state),
                .msgs_good(msgs_good), .msgs_unknown(msgs_unknown),
                .err_crc(err_crc), .err_frame(err_frame));
        end else begin : g
            backchan_rx dut (
                .clk(clk), .rst_n(rst_n), .enable(enable), .clear(clear), .rx(rx), .tick(tick),
                .ack_stb(ack_stb), .ack_off(ack_off),
                .range_stb(range_stb), .range_from(range_from), .range_to(range_to),
                .time_stb(time_stb), .time_unix_s(time_unix_s), .time_ms(time_ms),
                .time_tick(time_tick), .link_stb(link_stb), .link_state(link_state),
                .msgs_good(msgs_good), .msgs_unknown(msgs_unknown),
                .err_crc(err_crc), .err_frame(err_frame));
        end
    endgenerate

    // ---------------- monitors ----------------
    reg [7:0]  log_t [0:8191];
    reg [63:0] log_f [0:8191];
    reg [31:0] log_k [0:8191];
    integer    nlog      = 0;
    integer    bad_one   = 0;
    integer    bad_hold  = 0;
    integer    bad_known = 0;

    reg        live = 1'b0;            // set once reset has been released
    reg        rst_b = 1'b0;           // rst_n in the clock before
    reg [31:0] p_ack, p_err;
    reg [63:0] p_range, p_link;
    reg [79:0] p_time;
    reg [31:0] err_tick;               // tick of the last change of err_frame

    task log_one(input [7:0] typ, input [63:0] f);
        begin
            log_t[nlog] = typ;
            log_f[nlog] = f;
            log_k[nlog] = tick;
            nlog = nlog + 1;
        end
    endtask

    always @(posedge clk) begin
        if (rst_n === 1'b1) live = 1'b1;
        if (live) begin
            // m_log
            if (ack_stb === 1'b1)   log_one(8'h01, {32'd0, ack_off});
            if (range_stb === 1'b1) log_one(8'h02, {range_to, range_from});
            if (time_stb === 1'b1)  log_one(8'h03, {16'd0, time_ms, time_unix_s});
            if (link_stb === 1'b1)  log_one(8'h04, {56'd0, link_state});
            // m_one
            if (32'(ack_stb) + 32'(range_stb) + 32'(time_stb) + 32'(link_stb) > 1) begin
                bad_one = bad_one + 1;
                if (bad_one <= 5) $display("  FAIL  m_one at %0t", $time);
            end
            // m_hold
            if (rst_b === 1'b1 &&
                ((ack_off !== p_ack && ack_stb !== 1'b1) ||
                 ({range_to, range_from} !== p_range && range_stb !== 1'b1) ||
                 ({time_tick, time_ms, time_unix_s} !== p_time && time_stb !== 1'b1) ||
                 ({56'd0, link_state} !== p_link && link_stb !== 1'b1))) begin
                bad_hold = bad_hold + 1;
                if (bad_hold <= 5) $display("  FAIL  m_hold at %0t", $time);
            end
            // m_known
            if (^{ack_stb, ack_off, range_stb, range_from, range_to, time_stb,
                  time_unix_s, time_ms, time_tick, link_stb, link_state,
                  msgs_good, msgs_unknown, err_crc, err_frame} === 1'bx) begin
                bad_known = bad_known + 1;
                if (bad_known <= 5) $display("  FAIL  m_known at %0t", $time);
            end
            if (err_frame !== p_err) err_tick = tick;
        end
        rst_b   = rst_n;
        p_ack   = ack_off;
        p_range = {range_to, range_from};
        p_time  = {time_tick, time_ms, time_unix_s};
        p_link  = {56'd0, link_state};
        p_err   = err_frame;
    end

    // ---------------- reset and time ----------------
    task start;
        begin
            run = 1'b1;
            repeat (5) @(negedge clk);
            rst_n = 1'b1;
            repeat (5) @(negedge clk);
        end
    endtask

    task wait_clks(input integer n);
        repeat (n) @(negedge clk);
    endtask

    task quiet_line;
        wait_clks(GAP + 2 * 10 * DIV);
    endtask

    // ---------------- frames ----------------
    reg [7:0] fr [0:23];
    integer   frlen;

    // CRC-16/CCITT-FALSE, one bit at a time.
    function [15:0] bench_crc(input [15:0] state, input [7:0] d);
        integer    b;
        reg [15:0] c;
        reg        fb;
        begin
            c = state;
            for (b = 7; b >= 0; b = b - 1) begin
                fb = c[15] ^ d[b];
                c  = {c[14:0], 1'b0};
                if (fb) begin
                    c[12] = ~c[12];
                    c[5]  = ~c[5];
                    c[0]  = ~c[0];
                end
            end
            bench_crc = c;
        end
    endfunction

    function integer nlen(input [7:0] typ);
        nlen = (typ == 8'h01) ? 4 : (typ == 8'h02) ? 8 : (typ == 8'h03) ? 6 :
               (typ == 8'h04) ? 1 : -1;
    endfunction

    // The log's field word for a good frame of this type and payload.
    function [63:0] fields_of(input [7:0] typ, input [127:0] p);
        fields_of = (typ == 8'h01) ? {32'd0, p[31:0]} :
                    (typ == 8'h02) ? p[63:0] :
                    (typ == 8'h03) ? {16'd0, p[47:0]} : {56'd0, p[7:0]};
    endfunction

    task mk(input [7:0] typ, input integer len, input [127:0] payload);
        integer    i;
        reg [15:0] c;
        begin
            fr[0] = 8'hC3;
            fr[1] = typ;
            fr[2] = len[7:0];
            for (i = 0; i < len; i = i + 1) fr[3 + i] = payload[8 * i +: 8];
            c = 16'hFFFF;
            for (i = 1; i < 3 + len; i = i + 1) c = bench_crc(c, fr[i]);
            fr[3 + len] = c[7:0];
            fr[4 + len] = c[15:8];
            frlen = len + 5;
        end
    endtask

    // ---------------- line ----------------
    reg [31:0] t_start;                // tick when the last start bit began
    real       bit_ns = 8680.6;        // FAST = 0 only

    task bit_time;
        begin
            if (FAST != 0) repeat (DIV) @(negedge clk);
            else #(bit_ns);
        end
    endtask

    task send_byte(input [7:0] b, input stop);
        integer i;
        begin
            rx      = 1'b0;
            t_start = tick;
            bit_time;
            for (i = 0; i < 8; i = i + 1) begin
                rx = b[i];
                bit_time;
            end
            rx = stop;
            bit_time;
            rx = 1'b1;
        end
    endtask

    task send(input integer n);
        integer i;
        for (i = 0; i < n; i = i + 1) send_byte(fr[i], 1'b1);
    endtask

    // ---------------- counting ----------------
    integer    s_log;
    reg [31:0] s_good, s_unk, s_crc, s_frm;

    task snap;
        begin
            s_log  = nlog;
            s_good = msgs_good;
            s_unk  = msgs_unknown;
            s_crc  = err_crc;
            s_frm  = err_frame;
        end
    endtask

    function integer d_stb(input integer dummy);  d_stb  = nlog - s_log;          endfunction
    function integer d_good(input integer dummy); d_good = msgs_good - s_good;    endfunction
    function integer d_unk(input integer dummy);  d_unk  = msgs_unknown - s_unk;  endfunction
    function integer d_crc(input integer dummy);  d_crc  = err_crc - s_crc;       endfunction
    function integer d_frm(input integer dummy);  d_frm  = err_frame - s_frm;     endfunction

    task expect_delta(input integer stb, input integer good, input integer unk,
                      input integer crc, input integer frm, input [255:0] name);
        reg ok;
        begin
            ok = d_stb(0) == stb && d_good(0) == good && d_unk(0) == unk &&
                 d_crc(0) == crc && d_frm(0) == frm;
            tb_rev1_backchan.chk(ok, name);
            if (ok !== 1'b1)
                $display("        %0s: strobes %0d good %0d unknown %0d crc %0d frame %0d",
                         name, d_stb(0), d_good(0), d_unk(0), d_crc(0), d_frm(0));
        end
    endtask

    function last_is(input [7:0] typ, input [63:0] f);
        last_is = nlog > 0 && log_t[nlog - 1] === typ && log_f[nlog - 1] === f;
    endfunction

    function [31:0] last_tick(input integer dummy);
        last_tick = log_k[nlog - 1];
    endfunction

    function all_zero(input integer dummy);
        all_zero = {ack_stb, ack_off, range_stb, range_from, range_to, time_stb,
                    time_unix_s, time_ms, time_tick, link_stb, link_state,
                    msgs_good, msgs_unknown, err_crc, err_frame} === 0;
    endfunction

endmodule
`default_nettype wire
