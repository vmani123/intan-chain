// ============================================================================
// tb_rev1_sd.sv -- does sd_spi_writer put the stream on the card, byte for
// byte, and does it stop cleanly when anything goes wrong?
// ----------------------------------------------------------------------------
// SCALED TIME, REAL BUS. The clock is 96 MHz and INIT_DIV / FAST_DIV keep their
// real values, so the bus runs at 400 kHz and 12 MHz. The DUT is told
// CLK_HZ = 480,000, so each of its "milliseconds" is 480 clocks (5 us): the
// power-up wait, debounce, idle close, busy limit and ACMD41 timeout are all
// 200 times shorter than on the board. SD_BURST_SECTORS is 4.
//
// PADS. As on the board top there is one flip-flop on every output and one on
// the input. Each pad also has 4 ns of delay (clock-to-out, trace), which with
// the model's 14 ns leaves a sample taken at the rising edge inside the unknown
// window at 12 MHz -- the reason the DUT samples at the end of the high phase.
//
// The data source's byte number i is val(i), so a lost, repeated or shifted
// byte anywhere shows as a mismatch against the card's sector store.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_sd;

    parameter integer SEED = 12345;

    localparam integer EXPECTED = 187;
    localparam integer MS       = 480;          // clocks per scaled millisecond
    localparam integer BURST    = 4;
    localparam integer NSECT    = 128;
    localparam real    TCLK     = 10.418;

    integer errors = 0;
    integer checks = 0;

    task automatic chk(input cond, input [8*72-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s", name); end
        end
    endtask

    reg clk = 1'b0;
    always #5.209 clk = ~clk;

    reg rst_n = 1'b0;
    reg [31:0] tick = 32'h00A0_0000;
    always @(posedge clk) tick <= tick + 32'd1;

    // ---- DUT ----
    reg         enable = 1'b1, init_go = 1'b0, sess_start = 1'b0, sess_stop = 1'b0;
    reg         sector_load = 1'b0;
    reg  [31:0] sector_in = 0, s0_off = 0, unix_s = 0;
    reg         cd_n = 1'b0;
    reg         d_valid = 1'b0;
    reg  [7:0]  d_data = 0;
    wire        d_ready, sd_sclk, sd_mosi, sd_cs_n;
    wire        card_present, init_ok, is_sdhc, busy, sess_open;
    wire [7:0]  err_code;
    wire [31:0] next_sector, sectors_written, max_busy_ticks;
    reg         q_miso = 1'b1;

    sd_spi_writer #(.CLK_HZ(480_000), .SD_BURST_SECTORS(BURST)) dut (
        .clk(clk), .rst_n(rst_n),
        .sd_sclk(sd_sclk), .sd_mosi(sd_mosi), .sd_miso(q_miso), .sd_cs_n(sd_cs_n),
        .sd_cd_n(cd_n), .enable(enable), .init_go(init_go),
        .sess_start(sess_start), .sess_stop(sess_stop),
        .sector_load(sector_load), .sector_in(sector_in),
        .sess_s0_off(s0_off), .sess_unix_s(unix_s), .tick(tick),
        .d_valid(d_valid), .d_ready(d_ready), .d_data(d_data),
        .card_present(card_present), .init_ok(init_ok), .is_sdhc(is_sdhc),
        .busy(busy), .sess_open(sess_open), .err_code(err_code),
        .next_sector(next_sector), .sectors_written(sectors_written),
        .max_busy_ticks(max_busy_ticks)
    );

    // ---- pads and card ----
    reg q_sclk = 1'b0, q_mosi = 1'b1, q_cs_n = 1'b1;
    always @(posedge clk) begin
        q_sclk <= sd_sclk; q_mosi <= sd_mosi; q_cs_n <= sd_cs_n;
    end
    wire #4 pin_sclk = q_sclk;
    wire #4 pin_mosi = q_mosi;
    wire #4 pin_cs_n = q_cs_n;
    wire    pin_miso;
    pullup (pin_miso);
    wire #4 miso_late = pin_miso;
    always @(posedge clk) q_miso <= miso_late;

    sd_card_model #(.BASE_SECTOR(2048), .NSECT(NSECT)) card (
        .cs_n(pin_cs_n), .sclk(pin_sclk), .mosi(pin_mosi), .miso(pin_miso));

    // ---- data source ----
    function automatic [7:0] val(input integer i);
        val = 8'(i * 29 + (i >> 8) * 83 + (i >> 16) * 7 + 17);
    endfunction

    reg     src_on = 1'b0, src_gaps = 1'b0;
    integer src_idx = 0, src_limit = 0, gap = 0, seed, r;
    integer nxt;

    always @(posedge clk) begin
        nxt = src_idx;
        if (d_valid && d_ready) begin
            nxt = src_idx + 1;
            src_idx <= nxt;
            if (src_gaps) begin
                r = {$random(seed)} % 1024;
                if (r == 0)      gap = 1 + {$random(seed)} % 10000;   // under the idle close
                else if (r < 64) gap = 1 + {$random(seed)} % 200;
            end
        end
        if (gap > 0) begin
            gap = gap - 1;
            d_valid <= 1'b0;
        end else if (src_on && nxt < src_limit) begin
            d_valid <= 1'b1;
            d_data  <= val(nxt);
        end else begin
            d_valid <= 1'b0;
        end
    end

    // ---- observers ----
    // `stopped` is set from the clock AFTER the stop strobe (or the first clock
    // with enable low): a byte may still move in that clock, never later.
    integer take_b2b = 0, take_after_stop = 0, take_outside = 0, off_edge = 0;
    reg     taken_d = 1'b0, stopped = 1'b0;
    real    t_edge = 0.0;
    always @(posedge clk) begin
        t_edge = $realtime;
        if (rst_n) begin
            if (d_valid && d_ready) begin
                if (taken_d)    take_b2b        = take_b2b + 1;
                if (stopped)    take_after_stop = take_after_stop + 1;
                if (!sess_open) take_outside    = take_outside + 1;
            end
            taken_d <= d_valid && d_ready;
            if (sess_start) stopped <= 1'b0;
            else if (sess_open && (sess_stop || !enable)) stopped <= 1'b1;
        end
    end
    // The testbench moves enable and the strobes on the falling edge, so an
    // output that follows an input through logic would change away from the
    // rising edge.
    always @(d_ready or busy or sess_open or init_ok)
        if (rst_n === 1'b1 && $realtime != t_edge) off_edge = off_edge + 1;

    integer rises = 0, pre_rises = 0;
    reg     counting_pre = 1'b0;
    real    t_last = -1.0, t_init = 0.0, t_first_rise = -1.0;
    real    min_slow = 1.0e18, min_fast = 1.0e18;
    always @(posedge sd_sclk) begin
        rises = rises + 1;
        if (t_first_rise < 0) t_first_rise = $realtime;
        if (counting_pre && sd_cs_n) pre_rises = pre_rises + 1;
        if (t_last >= 0) begin
            if (init_ok) begin if ($realtime - t_last < min_fast) min_fast = $realtime - t_last; end
            else         begin if ($realtime - t_last < min_slow) min_slow = $realtime - t_last; end
        end
        t_last = $realtime;
    end
    always @(negedge sd_cs_n) counting_pre = 1'b0;

    // ---- helpers ----
    task automatic clocks(input integer n);
        repeat (n) @(negedge clk);
    endtask

    task automatic do_init;
        begin
            @(negedge clk); init_go = 1'b1; counting_pre = 1'b1; pre_rises = 0;
            t_init = $realtime; t_first_rise = -1.0;
            @(negedge clk); init_go = 1'b0;
            clocks(2);
            while (busy) @(negedge clk);
            clocks(2);
        end
    endtask

    integer s_first, s_idx, s_count = 0;
    reg [31:0] s_tick, s_s0, s_unix;

    task automatic start_session(input [31:0] s0, input [31:0] ux);
        begin
            @(negedge clk);
            s0_off = s0; unix_s = ux; sess_start = 1'b1;
            s_tick = tick; s_first = next_sector; s_idx = src_idx; s_s0 = s0; s_unix = ux;
            @(negedge clk);
            sess_start = 1'b0;
            s0_off = 32'hDEAD_BEEF; unix_s = 32'hDEAD_BEEF;    // must have been sampled
            s_count = s_count + 1;
        end
    endtask

    task automatic pulse_stop;
        begin
            @(negedge clk); sess_stop = 1'b1;
            @(negedge clk); sess_stop = 1'b0;
        end
    endtask

    task automatic wait_closed;
        begin
            while (sess_open || busy) @(negedge clk);
            clocks(8);
        end
    endtask

    task automatic wait_taken(input integer n);
        while (src_idx - s_idx < n && err_code == 0) @(negedge clk);
    endtask

    // Nothing moves for 3000 clocks and the card is deselected.
    task automatic chk_quiet(input [8*72-1:0] name);
        integer r0;
        begin
            clocks(16);
            r0 = rises;
            clocks(3000);
            chk(rises == r0 && sd_sclk === 1'b0 && sd_cs_n === 1'b1 && pin_cs_n === 1'b1
                && (sess_open || d_ready === 1'b0), name);   // d_ready may wait, in a session
        end
    endtask

    // zlib CRC-32, computed the other way round from the DUT: the unreflected
    // polynomial, MSB first, on bit-reversed bytes.
    reg [31:0] c32;
    task automatic c32_byte(input [7:0] b);
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1)
                c32 = {c32[30:0], 1'b0} ^ ((c32[31] ^ b[k]) ? 32'h04C1_1DB7 : 32'h0);
        end
    endtask
    function automatic [31:0] c32_final(input [31:0] c);
        integer k;
        begin
            for (k = 0; k < 32; k = k + 1) c32_final[k] = ~c[31 - k];
        end
    endfunction

    function automatic [7:0] cbyte(input integer sec, input integer off);
        cbyte = card.store[(sec - 2048) * 512 + off];
    endfunction

    function automatic [31:0] cword(input integer sec, input integer off);
        cword = {cbyte(sec, off+3), cbyte(sec, off+2), cbyte(sec, off+1), cbyte(sec, off)};
    endfunction

    // The session that started last: header, data, padding and sector numbers.
    task automatic check_session(input [8*24-1:0] tag);
        integer n, nd, j, k, p, bad, hbad;
        reg [63:0] magic;
        begin
            n  = src_idx - s_idx;
            nd = (n + 511) / 512;
            magic = "HDEMGSD1";
            hbad = 0;
            for (k = 0; k < 8; k = k + 1)
                if (cbyte(s_first, k) !== magic[8*(7-k) +: 8]) hbad = hbad + 1;
            if (cword(s_first, 8)  !== 32'd1)   hbad = hbad + 1;
            if (cword(s_first, 12) !== s_count) hbad = hbad + 1;
            if (cword(s_first, 16) !== s_s0)    hbad = hbad + 1;
            if (cword(s_first, 20) !== s_tick)  hbad = hbad + 1;
            if (cword(s_first, 24) !== s_unix)  hbad = hbad + 1;
            if (cword(s_first, 28) !== s_first) hbad = hbad + 1;
            for (k = 32; k < 508; k = k + 1) if (cbyte(s_first, k) !== 8'h00) hbad = hbad + 1;
            c32 = 32'hFFFF_FFFF;
            for (k = 0; k < 508; k = k + 1) c32_byte(cbyte(s_first, k));
            if (cword(s_first, 508) !== c32_final(c32)) hbad = hbad + 1;
            chk(hbad == 0, {tag, ": header sector"});

            bad = 0;
            for (j = 0; j < nd; j = j + 1)
                for (k = 0; k < 512; k = k + 1) begin
                    p = j * 512 + k;
                    if (cbyte(s_first + 1 + j, k) !== (p < n ? val(s_idx + p) : 8'h00)) begin
                        bad = bad + 1;
                        if (bad <= 3) $display("    data sector %0d byte %0d: %02h", j, k,
                                               cbyte(s_first + 1 + j, k));
                    end
                end
            chk(bad == 0, {tag, ": data and zero padding"});
            for (j = 0; j <= nd; j = j + 1)
                if (card.nwrites[s_first - 2048 + j] != 1) bad = bad + 1000;
            chk(bad < 1000 && next_sector == s_first + 1 + nd
                && card.nwrites[s_first - 2048 + 1 + nd] == 0,
                {tag, ": sector numbers contiguous, none extra"});
        end
    endtask

    integer m_cmd25, m_stop, m_cmd13, m_c12, sw0, k, t0, frozen;

    // A byte offered in the very clock of the stop (late = 0) or in the next one
    // (late = 1), while the DUT is waiting with d_ready high.
    //   where: 0 inside a sector, 1 between sectors of a run, 2 between runs
    task automatic stop_race(input integer by_enable, input integer late, input integer where);
        integer n, st;
        reg [8*24-1:0] tag;
        begin
            n = (where == 0) ? 100 : 512;
            src_on = 1; src_limit = src_idx + n;
            st = card.n_stop;
            start_session(32'd17, 32'd18);
            wait_taken(n);
            if (where == 2) begin
                while (card.n_stop == st) @(negedge clk);
                clocks(6000);
            end else
                clocks(where == 0 ? 400 : 8000);        // well inside the idle close
            chk(d_ready === 1'b1, "waiting with d_ready high");
            frozen = src_idx;
            if (!late) begin
                @(negedge clk); src_limit = 1 << 30;
                @(negedge clk);                         // d_valid is up
                if (by_enable) enable = 0; else sess_stop = 1;
            end else begin
                @(negedge clk); src_limit = 1 << 30;    // d_valid rises after the next edge
                if (by_enable) enable = 0; else sess_stop = 1;
            end
            @(negedge clk); sess_stop = 0;
            wait_closed();
            chk(src_idx == frozen + (late ? 0 : 1),
                late ? "byte offered one clock after the stop is not taken"
                     : "byte offered in the clock of the stop is taken, only it");
            tag = late ? "late" : "same clock";
            check_session(tag);
            enable = 1;
        end
    endtask

    // A session that must end in the given error, then a restart that works.
    task automatic expect_error(input integer code, input [8*24-1:0] tag);
        integer n0, guard, sec0;
        begin
            guard = 0;
            while (err_code == 0 && guard < 3_000_000) begin @(negedge clk); guard = guard + 1; end
            clocks(4);
            chk(err_code == code, {tag, ": error code"});
            chk(!sess_open && !init_ok && !busy, {tag, ": session and init dropped"});
            chk_quiet({tag, ": deselected, clock stopped, no data taken"});
            n0 = src_idx; sec0 = next_sector;
            @(negedge clk); sess_start = 1'b1; @(negedge clk); sess_start = 1'b0;
            clocks(200);
            chk(!sess_open && src_idx == n0 && err_code == code && next_sector == sec0,
                {tag, ": sticky, sess_start ignored"});
            src_on = 1'b0;
        end
    endtask

    task automatic recover(input [8*24-1:0] tag);
        begin
            do_init();
            chk(init_ok && err_code == 0, {tag, ": init_go recovers"});
        end
    endtask

    task automatic start_fed_session;
        begin
            src_on = 1'b1; src_limit = 1 << 30;
            start_session(32'h100, 32'h200);
        end
    endtask

    initial begin
        seed = SEED;
        $display("\n=== sd_spi_writer, seed %0d ===", SEED);
        card.seed = SEED + 1;

        clocks(8);
        rst_n = 1'b1;
        clocks(4);

        // The CRC routine used for the header, against the published check value.
        c32 = 32'hFFFF_FFFF;
        for (k = 0; k < 9; k = k + 1) c32_byte(8'h31 + k);
        chk(c32_final(c32) == 32'hCBF4_3926, "testbench CRC-32 gives CBF43926 for 123456789");

        chk(next_sector == 2048 && err_code == 0 && !init_ok && !sess_open && !busy
            && sectors_written == 0 && max_busy_ticks == 0 && sd_cs_n && !sd_sclk && sd_mosi,
            "reset state");

        $display("\n=== start-up refusals ===");
        cd_n = 1'b1; clocks(3 * MS);
        t0 = rises; do_init();
        chk(err_code == 1 && !init_ok && !card_present && rises == t0, "no card: err 1, no clocks");
        cd_n = 1'b0; clocks(MS / 2);
        chk(!card_present, "card not reported before the debounce time");
        clocks(2 * MS);
        chk(card_present, "card reported after the debounce time");

        card.power_cycle(); card.kind = 2; do_init();
        chk(err_code == 4 && !init_ok, "version 1 card: err 4");
        card.power_cycle(); card.kind = 1; do_init();
        chk(err_code == 7 && !init_ok && !is_sdhc, "standard capacity card: err 7");
        card.kind = 0;
        card.power_cycle(); card.silent = 1; t0 = card.n_cmd0; do_init();
        chk(err_code == 2 && card.n_cmd0 - t0 == 10, "silent card: err 2 after ten CMD0");
        card.silent = 0;
        card.power_cycle(); card.bad_echo = 1; do_init();
        chk(err_code == 3, "wrong CMD8 echo: err 3");
        card.bad_echo = 0;
        card.power_cycle(); card.ocr_err = 1; do_init();
        chk(err_code == 6, "CMD58 error: err 6");
        card.ocr_err = 0;
        card.power_cycle(); card.acmd41_rounds = 1_000_000; t0 = card.n_acmd41;
        @(negedge clk); init_go = 1; @(negedge clk); init_go = 0;
        while (card.n_acmd41 == t0 && err_code == 0) @(negedge clk);
        t0 = tick;
        clocks(2);
        while (busy) @(negedge clk);
        chk(err_code == 5, "ACMD41 never ready: err 5");
        // Timed from the first ACMD41, one CMD55 after the DUT's timer starts.
        $display("    ACMD41 given up %0d ms after the first one", (tick - t0) / MS);
        chk(tick - t0 > 850 * MS && tick - t0 < 1100 * MS, "ACMD41 given up after about 1000 ms");
        chk_quiet("after a start-up error: deselected, clock stopped");

        // enable dropped during start-up
        card.power_cycle();
        @(negedge clk); init_go = 1; @(negedge clk); init_go = 0;
        clocks(20 * MS);
        enable = 0; clocks(2 * MS);
        chk(!busy && !init_ok && err_code == 0 && sd_cs_n, "enable low abandons start-up without error");
        do_init();
        chk(!busy && !init_ok, "init_go ignored while enable is low");
        enable = 1;

        $display("\n=== start-up, SDHC ===");
        card.power_cycle(); card.acmd41_rounds = 4; t0 = card.n_acmd41;
        min_slow = 1.0e18; t_last = -1.0;
        do_init();
        chk(init_ok && is_sdhc && err_code == 0, "start-up succeeds, init_ok and is_sdhc");
        chk(card.n_acmd41 - t0 == 5, "ACMD41 repeated until ready");
        chk(pre_rises == 80, "80 clocks with chip select high before CMD0");
        chk(t_first_rise - t_init >= MS * TCLK, "1 ms wait before the first clock");
        chk(min_slow > 2499.9 && min_slow < 2510.0, "400 kHz during start-up");
        card.acmd41_rounds = 1;                                   // quicker restarts

        $display("\n=== header only: stop with no data ===");
        src_on = 0;
        start_session(32'h1122_3344, 32'h6789_ABCD);
        pulse_stop();
        wait_closed();
        chk(src_idx == s_idx, "nothing taken");
        check_session("no data");
        chk(min_fast > 83.0 && min_fast < 84.0, "12 MHz after start-up");
        chk(card.n_stop == 1 && card.n_cmd13 == 1 && sectors_written == 1, "one run, closed, status read");
        chk_quiet("closed session: bus idle");

        $display("\n=== long session, gaps and busy ===");
        card.busy_min_ns = 1000; card.busy_max_ns = 1_250_000;     // up to 250 scaled ms
        m_cmd25 = card.n_cmd25; m_stop = card.n_stop; m_cmd13 = card.n_cmd13; sw0 = sectors_written;
        src_gaps = 1; src_on = 1; src_limit = 1 << 30;
        start_session(32'h0000_4000, 32'd1_700_000_000);
        wait_taken(10 * 512 + 3);
        // things that must be ignored while the session is open
        @(negedge clk); sector_load = 1; sector_in = 32'd5000;
        sess_start = 1; init_go = 1;
        @(negedge clk); sector_load = 0; sess_start = 0; init_go = 0;
        clocks(4);
        chk(sess_open && init_ok && next_sector < 3000, "sector_load, sess_start, init_go ignored while open");
        wait_taken(17 * 512 + 188);
        pulse_stop();
        frozen = src_idx;
        wait_closed();
        chk(src_idx == frozen, "no byte taken after sess_stop (mid-sector)");
        check_session("long");
        chk(sectors_written - sw0 == 19, "header and 18 data sectors counted");
        chk(card.n_cmd25 - m_cmd25 == 5 && card.n_stop - m_stop == 5 && card.n_cmd13 - m_cmd13 == 5,
            "19 sectors in runs of 4: five CMD25, stop, CMD13");
        chk(card.max_busy_ns > 500_000, "the card did give long busy times");
        chk(max_busy_ticks >= card.max_busy_ns / TCLK - 2
            && max_busy_ticks <= card.max_busy_ns / TCLK + 200, "max_busy_ticks matches the longest busy");
        src_gaps = 0;
        card.busy_min_ns = 2000; card.busy_max_ns = 20000;

        $display("\n=== stop exactly on a boundary, data still offered ===");
        @(negedge clk); sector_load = 1; sector_in = 32'd2100;
        @(negedge clk); sector_load = 0;
        clocks(2);
        chk(next_sector == 2100, "sector_load honoured when closed");
        start_session(32'd7, 32'd8);
        wait_taken(1024);
        pulse_stop();
        wait_closed();
        chk(src_idx - s_idx == 1024, "exactly two sectors taken");
        check_session("boundary");

        $display("\n=== stop during busy ===");
        card.busy_min_ns = 300_000; card.busy_max_ns = 300_000;
        start_session(32'd9, 32'd10);
        wait_taken(512);
        t0 = card.n_ok;
        while (card.n_ok == t0) @(negedge clk);
        clocks(8000);
        chk(card.busy_now(0), "card is busy when the stop is given");
        pulse_stop();
        wait_closed();
        chk(src_idx - s_idx == 512, "one data sector, nothing more");
        check_session("during busy");
        card.busy_min_ns = 2000; card.busy_max_ns = 20000;

        $display("\n=== idle close at a boundary, not inside a sector ===");
        src_on = 1; src_limit = src_idx + 512;
        start_session(32'd11, 32'd12);
        m_stop = card.n_stop; sw0 = sectors_written;
        while (sectors_written != sw0 + 2) @(negedge clk);
        t0 = tick;
        while (card.n_stop == m_stop) @(negedge clk);
        chk(tick - t0 >= 50 * MS && tick - t0 < 53 * MS, "run closed after about 50 ms with no data");
        clocks(6000);
        chk(sess_open && busy, "session stays open");
        chk_quiet("between runs: deselected, clock stopped");
        m_cmd25 = card.n_cmd25; m_stop = card.n_stop;
        src_limit = s_idx + 812;
        wait_taken(812);
        clocks(2000);
        t0 = rises; sw0 = sectors_written;
        clocks(200 * MS);
        chk(card.n_cmd25 == m_cmd25 + 1 && card.last_cmd25_addr == s_first + 2,
            "data again: new CMD25 at the next sector");
        chk(card.n_stop == m_stop && sectors_written == sw0 && card.wmode == 2,
            "idle inside a sector: no close, no padding");
        chk(rises == t0 && !sd_sclk && !sd_cs_n, "clock stopped with chip select low while waiting");
        src_limit = s_idx + 1536;
        wait_taken(1536);
        pulse_stop();
        wait_closed();
        check_session("idle");

        $display("\n=== a byte offered in the very cycle of the stop ===");
        for (k = 0; k < 12; k = k + 1) stop_race(k % 2, (k / 2) % 2, k / 4);

        $display("\n=== enable dropped during a session ===");
        src_limit = 1 << 30;
        start_session(32'd13, 32'd14);
        wait_taken(700);
        @(negedge clk); enable = 0;
        frozen = src_idx;
        wait_closed();
        chk(src_idx == frozen && !sess_open && init_ok && err_code == 0,
            "enable low: no more data, session closed, init_ok kept");
        check_session("enable");
        chk_quiet("disabled: bus idle");
        @(negedge clk); sess_start = 1; @(negedge clk); sess_start = 0;
        clocks(100);
        chk(!sess_open, "sess_start ignored while disabled");
        enable = 1;

        $display("\n=== card-detect glitch shorter than the debounce ===");
        start_session(32'd15, 32'd16);
        wait_taken(100);
        cd_n = 1; clocks(MS / 2); cd_n = 0;
        wait_taken(600);
        chk(sess_open && err_code == 0 && card_present, "glitch ignored");
        pulse_stop();
        wait_closed();
        check_session("glitch");

        $display("\n=== errors ===");
        @(negedge clk); sector_load = 1; sector_in = 32'd2130;
        @(negedge clk); sector_load = 0;

        card.sticky = 1;                  // from here a missed CMD12 wedges the card
        card.cmd25_err = 1; start_fed_session();
        expect_error(8, "CMD25 refused");
        card.cmd25_err = 0; recover("CMD25 refused");

        card.crc_err_at = card.n_rxblk + 2; sw0 = sectors_written; start_fed_session();
        m_c12 = card.n_cmd12;
        expect_error(9, "CRC rejected");
        chk(card.n_cmd12 == m_c12 + 1, "CRC rejected: CMD12 sent");
        chk(sectors_written == sw0 + 2 && next_sector == s_first + 2, "rejected sector not counted");
        card.crc_err_at = -1; recover("CRC rejected");

        card.wr_err_at = card.n_rxblk + 1; start_fed_session();
        m_c12 = card.n_cmd12;
        expect_error(10, "write error");
        chk(card.n_cmd12 == m_c12 + 1, "write error: CMD12 sent");
        card.wr_err_at = -1; recover("write error");

        card.bad_resp_at = card.n_rxblk + 1; start_fed_session();
        m_c12 = card.n_cmd12;
        expect_error(13, "bad response");
        chk(card.n_cmd12 == m_c12 + 1, "bad response: CMD12 sent");
        card.bad_resp_at = -1; recover("bad response");

        card.stuck12 = 1; card.crc_err_at = card.n_rxblk + 1; start_fed_session();
        while (card.n_rxblk != card.crc_err_at + 1) @(negedge clk);
        t0 = tick;
        expect_error(9, "busy after CMD12");
        chk(tick - t0 >= 500 * MS, "busy after CMD12 given the full limit, then err 9 kept");
        card.stuck12 = 0; card.crc_err_at = -1; card.unstick(); recover("busy after CMD12");

        card.status2 = 8'h04; start_fed_session();
        expect_error(10, "CMD13 status");
        card.status2 = 8'h00; recover("CMD13 status");

        card.stuck_at = card.n_rxblk + 1; start_fed_session();
        wait_taken(512);
        t0 = card.n_rxblk;
        while (card.n_rxblk != card.stuck_at + 1) @(negedge clk);
        t0 = tick;
        expect_error(11, "stuck busy");
        chk(max_busy_ticks >= 500 * MS && max_busy_ticks < 505 * MS, "busy limit is 500 ms");
        card.unstick(); recover("stuck busy");

        start_fed_session();
        wait_taken(700);
        card.inserted = 0; cd_n = 1;
        expect_error(12, "pulled mid-sector");
        card.power_cycle(); card.inserted = 1; cd_n = 0; clocks(3 * MS);
        chk(err_code == 12, "error stays after the card returns");
        recover("pulled mid-sector");

        card.busy_min_ns = 300_000; card.busy_max_ns = 300_000;
        start_fed_session();
        wait_taken(512);
        t0 = card.n_ok;
        while (card.n_ok == t0) @(negedge clk);
        clocks(4000);
        sw0 = sectors_written;
        card.inserted = 0; cd_n = 1;                      // the line now reads "not busy"
        expect_error(12, "pulled while busy");
        chk(sectors_written == sw0, "sector not counted on the word of an empty socket");
        card.power_cycle(); card.inserted = 1; cd_n = 0; clocks(3 * MS);
        card.busy_min_ns = 2000; card.busy_max_ns = 20000;
        recover("pulled while busy");

        card.inserted = 0; cd_n = 1; clocks(3 * MS);
        chk(err_code == 12 && !init_ok, "pulled while idle: err 12, init_ok dropped");
        card.power_cycle(); card.inserted = 1; cd_n = 0; clocks(3 * MS);
        recover("pulled while idle");

        $display("\n=== a session after all that ===");
        @(negedge clk); sector_load = 1; sector_in = 32'd2150;
        @(negedge clk); sector_load = 0;
        src_on = 1; src_limit = 1 << 30;
        start_session(32'hFFFF_FE00, 32'd1);
        wait_taken(1000);
        pulse_stop();
        wait_closed();
        check_session("final");

        chk(take_b2b == 0 && take_outside == 0, "one byte at a time, only inside a session");
        chk(take_after_stop == 0, "nothing taken after the clock of the stop");
        chk(off_edge == 0, "d_ready, busy, sess_open, init_ok change only on the clock edge");
        chk(card.errors == 0, "the card model has no complaints");

        $display("\n=== %0d error(s) over %0d checks (expected %0d) ===", errors, checks, EXPECTED);
        if (errors == 0 && checks == EXPECTED) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end
        $display("THERE WERE FAILURES");
        $fatal(1, "tb_rev1_sd stops here");
    end

    initial begin
        #600_000_000;
        $display("TIMEOUT");
        $display("THERE WERE FAILURES");
        $fatal(1, "tb_rev1_sd stops here");
    end

endmodule

`default_nettype wire
