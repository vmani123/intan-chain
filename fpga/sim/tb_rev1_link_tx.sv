// ============================================================================
// tb_rev1_link_tx.sv -- does every live record either reach the ESP intact or
// get reported as dropped, with backfill behind it and the bus kept legal?
// ----------------------------------------------------------------------------
// Three judges, none sharing code with link_tx:
//
//   esp_hd_model    the bus: framing, timing, clock, who drives the lines
//   this bench      what only a clock-by-clock observer sees: counts, exact
//                   drop points, how many transfers stand ahead of a record,
//                   timeout and divider measurements
//   check_link.py   the contents: every byte of every record on the wire
//                   against what was generated, t_tx, CRC, order, and that
//                   sent and dropped together are all of it
//
// As on the board top there is one flip-flop on every output pad and on the
// ready input; the data lines are tri-state with one enable flop per bit.
//
// Records are version-3 records with random payload. Live ones have offsets
// from 0 and their index as seq; backfill ones have offset bit 31 set.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_link_tx;

    parameter integer SEED     = 20261226;
    parameter integer SOAK_N   = 3200;
    localparam integer EXPECTED = 74;
    localparam real TCLK = 10.416;
    localparam integer MAXL = 8192;
    localparam integer MAXT = 4096;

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
    always #(TCLK/2.0) clk = ~clk;

    reg rst_n = 1'b0;
    integer cycle = 0;
    reg [31:0] tick = 32'h00FF_0000;
    reg [31:0] tick_step = 32'd1;
    reg [31:0] tag = 32'd0;
    always @(posedge clk) begin
        cycle <= cycle + 1;
        tick  <= tick + tick_step;
    end

    // ---- DUT ----
    reg         prs_valid = 1'b0, prs_sop = 1'b0, prs_eop = 1'b0;
    reg  [7:0]  prs_data = 8'h00;
    reg  [10:0] prs_len = 11'd0;
    reg  [31:0] prs_off = 32'd0;
    reg         bf_valid = 1'b0, bf_sop = 1'b0, bf_eop = 1'b0;
    reg  [7:0]  bf_data = 8'h00;
    reg  [10:0] bf_len = 11'd0;
    wire        bf_ready;
    reg         q_ready = 1'b0;
    reg         link_en = 1'b1, enable = 1'b1, xfer_fixed = 1'b0;
    reg  [3:0]  xfer_recs = 4'd5;
    reg  [31:0] xfer_timeout = 32'd0;
    reg  [7:0]  qspi_div = 8'd2;
    wire        sclk, cs_n, dq_oe, live_drop, xfer_pulse, busy;
    wire [3:0]  dq_out;
    wire [31:0] drop_off;
    wire [10:0] drop_len;
    wire [31:0] xfers_sent, recs_live, recs_backfill, live_drops, bytes_sent;

    link_tx dut (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop),
        .prs_eop(prs_eop), .prs_len(prs_len), .prs_off(prs_off),
        .bf_valid(bf_valid), .bf_ready(bf_ready), .bf_data(bf_data),
        .bf_sop(bf_sop), .bf_eop(bf_eop), .bf_len(bf_len),
        .esp_ready(q_ready), .link_en(link_en), .enable(enable),
        .xfer_recs(xfer_recs), .xfer_timeout(xfer_timeout),
        .qspi_div(qspi_div), .xfer_fixed(xfer_fixed),
        .qspi_sclk(sclk), .qspi_cs_n(cs_n), .qspi_dq_out(dq_out), .qspi_dq_oe(dq_oe),
        .live_drop(live_drop), .drop_off(drop_off), .drop_len(drop_len),
        .xfers_sent(xfers_sent), .recs_live(recs_live),
        .recs_backfill(recs_backfill), .live_drops(live_drops),
        .bytes_sent(bytes_sent), .xfer_pulse(xfer_pulse), .busy(busy)
    );

    // ---- pads and ESP ----
    reg       q_sclk = 1'b0, q_cs_n = 1'b1;
    reg [3:0] q_dq = 4'h0, q_oe = 4'h0;
    wire      m_ready;
    always @(posedge clk) begin
        if (!rst_n) begin
            q_sclk <= 1'b0; q_cs_n <= 1'b1; q_dq <= 4'h0; q_oe <= 4'h0; q_ready <= 1'b0;
        end else begin
            q_sclk <= sclk; q_cs_n <= cs_n; q_dq <= dq_out; q_oe <= {4{dq_oe}};
            q_ready <= m_ready;
        end
    end
    wire [3:0] pin_dq;
    assign pin_dq[0] = q_oe[0] ? q_dq[0] : 1'bz;
    assign pin_dq[1] = q_oe[1] ? q_dq[1] : 1'bz;
    assign pin_dq[2] = q_oe[2] ? q_dq[2] : 1'bz;
    assign pin_dq[3] = q_oe[3] ? q_dq[3] : 1'bz;

    esp_hd_model #(.OUTFILE("tb_rev1_link_tx.xfer"), .TCLK(TCLK)) esp (
        .clk(clk), .en(rst_n), .cs_n(q_cs_n), .sclk(q_sclk), .dq(pin_dq),
        .ready(m_ready), .tick(tick), .tick_step(tick_step), .tag(tag), .cyc(cycle));

    // ---- record builder ----
    reg [7:0] lrec [0:511];
    reg [7:0] brec [0:511];
    integer   seed_l, seed_b, seed_m;

    function automatic [31:0] crc_step(input [31:0] c, input [7:0] b);
        integer i;
        reg [31:0] r;
        begin
            r = c ^ {24'd0, b};
            for (i = 0; i < 8; i = i + 1)
                r = r[0] ? (r >> 1) ^ 32'hEDB8_8320 : (r >> 1);
            crc_step = r;
        end
    endfunction

    reg [7:0] hdr [0:23];
    task automatic build_header(input integer len, input [31:0] seq,
                                input [31:0] off, input [31:0] tcap);
        integer plen, i;
        begin
            plen = len - 28;
            for (i = 0; i < 24; i = i + 1) hdr[i] = 8'h00;
            hdr[0] = 8'h5A; hdr[1] = 8'hA5;
            hdr[2] = (len == 284) ? 8'd0 : 8'd2;
            hdr[3] = 8'h02;
            {hdr[7], hdr[6], hdr[5], hdr[4]}     = seq;
            {hdr[11], hdr[10], hdr[9], hdr[8]}   = tcap;
            hdr[16] = 8'd128;
            {hdr[19], hdr[18]} = 16'(plen);
            {hdr[23], hdr[22], hdr[21], hdr[20]} = off;
        end
    endtask

    // ---- files ----
    integer f_live = 0, f_bf = 0, f_drop = 0;
    reg [8*512-1:0] outdir, path;

    task automatic put32(input integer fd, input [31:0] v);
        begin $fwrite(fd, "%c%c%c%c", v[7:0], v[15:8], v[23:16], v[31:24]); end
    endtask

    // ---- live source ----
    integer live_todo = 0;           // records still to send
    integer live_len = 284;          // 0: random mix, 1: mostly small
    integer live_sp_min = 0, live_sp_max = 0;
    integer live_gap_pct = 0;        // chance of a pause before a byte
    integer live_probe_len = 0;      // non-zero: the next record is a probe
    integer live_n = 0;              // index of the next live record
    integer n_b2b = 0, n_gapped = 0;
    reg     live_active = 1'b0;
    reg [31:0] live_off = 32'd0;
    reg [31:0] cur_off = 32'd0;
    integer    cur_len = 0, cur_idx = 0;
    reg        cur_probe = 1'b0, cur_dropped = 1'b0;
    integer    eop_cycle = 0;
    integer    d0_of [0:MAXL-1];
    reg        dropped [0:MAXL-1];
    integer    last_eop_cycle = -10;

    function automatic integer mix_len(input integer r);
        integer v;
        begin
            v = r % 100;
            if      (v < 12) mix_len = 28;
            else if (v < 22) mix_len = 32;
            else if (v < 32) mix_len = 36;
            else if (v < 42) mix_len = 44;
            else if (v < 55) mix_len = 60;
            else if (v < 70) mix_len = 284;
            else             mix_len = 60 + 4 * ((r >> 8) % 57);
        end
    endfunction

    // long idle stretches are waited out in one step, which is much faster in
    // Icarus than a clock at a time; the caller lands on a clock edge again
    function automatic integer small_len(input integer r);
        small_len = (r % 100 < 90) ? 28 + 4 * ((r >> 7) % 12) : mix_len(r >> 3);
    endfunction

    task automatic idle_clks(input integer n);
        begin
            if (n > 4) begin
                #(TCLK * (n - 2) + TCLK / 4.0);   // land between two edges
                @(posedge clk);
                @(posedge clk);
            end else repeat (n) @(posedge clk);
        end
    endtask

    task automatic send_live;
        integer len, i, sp;
        reg [31:0] off, c;
        reg [7:0]  b;
        reg probe;
        begin
            probe = (live_probe_len != 0);
            if (probe)              len = live_probe_len;
            else if (live_len == 0) len = mix_len({$random(seed_l)} % 1000000);
            else if (live_len == 1) len = small_len({$random(seed_l)} % 1000000);
            else                    len = live_len;
            off = probe ? 32'h7000_0000 : live_off;
            build_header(len, 32'(live_n), off, tick);
            c = 32'hFFFF_FFFF;
            for (i = 0; i < len - 4; i = i + 1) begin
                b = (i < 24) ? hdr[i] : 8'($random(seed_l));
                lrec[i] = b;
                c = crc_step(c, (i >= 12 && i < 16) ? 8'h00 : b);
            end
            c = ~c;
            for (i = 0; i < 4; i = i + 1) lrec[len - 4 + i] = c[8*i +: 8];
            cur_off = off; cur_len = len; cur_idx = live_n;
            cur_probe = probe; cur_dropped = 1'b0;
            for (i = 0; i < len && rst_n; i = i + 1) begin
                while (({$random(seed_l)} % 100) < live_gap_pct) begin
                    prs_valid <= 1'b0; prs_sop <= 1'b0; prs_eop <= 1'b0;
                    if (i > 0) n_gapped = n_gapped + 1;
                    @(posedge clk);
                end
                prs_valid <= 1'b1;
                prs_data  <= lrec[i];
                prs_sop   <= (i == 0);
                prs_eop   <= (i == len - 1);
                prs_len   <= 11'(len);
                prs_off   <= off;
                @(posedge clk);
                if (i == 0 && cycle == last_eop_cycle + 1) n_b2b = n_b2b + 1;
            end
            last_eop_cycle = cycle;
            eop_cycle = cycle;
            prs_valid <= 1'b0; prs_sop <= 1'b0; prs_eop <= 1'b0;
            if (probe) begin
                live_probe_len = 0;
            end else begin
                d0_of[live_n] = esp.done_count;
                put32(f_live, 32'(cycle)); put32(f_live, 32'(len));
                for (i = 0; i < len; i = i + 1) $fwrite(f_live, "%c", lrec[i]);
                live_off = live_off + 32'(len);
                live_n = live_n + 1;
            end
            sp = live_sp_min;
            if (live_sp_max > live_sp_min)
                sp = live_sp_min + {$random(seed_l)} % (live_sp_max - live_sp_min + 1);
            if (({$random(seed_l)} % 100) < 30 && live_len < 2) sp = 0;
            idle_clks(sp);
        end
    endtask

    initial begin : live_thread
        @(posedge clk);
        forever begin
            if (live_todo > 0 && rst_n) begin
                live_active = 1'b1;
                send_live;
                live_todo = live_todo - 1;
                live_active = 1'b0;
            end else begin
                wait (live_todo > 0 && rst_n);
                @(posedge clk);
            end
        end
    end

    // ---- backfill source ----
    integer bf_todo = 0;
    integer bf_len_sel = 284;        // 0: random mix
    integer bf_pause_pct = 0;
    integer bf_n = 0;
    reg     bf_active = 1'b0;
    reg [31:0] bf_off = 32'h8000_0000;

    task automatic send_bf;
        integer len, i, j, start;
        reg [31:0] c;
        reg [7:0]  b;
        begin
            len = (bf_len_sel == 0) ? mix_len({$random(seed_b)} % 1000000) : bf_len_sel;
            build_header(len, 32'(bf_n), bf_off, tick);
            c = 32'hFFFF_FFFF;
            for (i = 0; i < len - 4; i = i + 1) begin
                b = (i < 24) ? hdr[i] : 8'($random(seed_b));
                brec[i] = b;
                c = crc_step(c, (i >= 12 && i < 16) ? 8'h00 : b);
            end
            c = ~c;
            for (i = 0; i < 4; i = i + 1) brec[len - 4 + i] = c[8*i +: 8];
            start = 0;
            for (i = 0; i < len && rst_n; i = i + 1) begin
                if (i > 0 && ({$random(seed_b)} % 1000) < bf_pause_pct * 10) begin
                    bf_valid <= 1'b0;
                    repeat (1 + {$random(seed_b)} % 60) @(posedge clk);
                end
                bf_valid <= 1'b1;
                bf_data  <= brec[i];
                bf_sop   <= (i == 0);
                bf_eop   <= (i == len - 1);
                bf_len   <= 11'(len);
                @(posedge clk);
                while (rst_n && bf_ready !== 1'b1) @(posedge clk);
                if (i == 0) start = cycle;
            end
            bf_valid <= 1'b0; bf_sop <= 1'b0; bf_eop <= 1'b0;
            if (rst_n) begin
                put32(f_bf, 32'(start)); put32(f_bf, 32'(len));
                for (i = 0; i < len; i = i + 1) $fwrite(f_bf, "%c", brec[i]);
                bf_off = bf_off + 32'(len);
                bf_n = bf_n + 1;
            end
        end
    endtask

    initial begin : bf_thread
        @(posedge clk);
        forever begin
            if (bf_todo > 0 && rst_n) begin
                bf_active = 1'b1;
                send_bf;
                bf_todo = bf_todo - 1;
                bf_active = 1'b0;
            end else begin
                wait (bf_todo > 0 && rst_n);
                @(posedge clk);
            end
        end
    end

    // ---- observers ----
    integer n_drops = 0, n_probe_drops = 0, bad_drop = 0;
    integer n_bfready = 0, n_pulses = 0, n_oe = 0;
    always @(posedge clk) if (rst_n) begin
        if (live_drop === 1'b1) begin
            if (drop_off !== cur_off || drop_len !== 11'(cur_len) || cur_dropped || !live_active)
                bad_drop = bad_drop + 1;
            cur_dropped = 1'b1;
            if (cur_probe) n_probe_drops = n_probe_drops + 1;
            else begin
                n_drops = n_drops + 1;
                dropped[cur_idx] = 1'b1;
                $fwrite(f_drop, "D %0d %h %0d\n", cycle, drop_off, drop_len);
            end
        end
        if (bf_ready === 1'b1) n_bfready = n_bfready + 1;
        if (xfer_pulse === 1'b1) n_pulses = n_pulses + 1;
    end

    // what the model received, since the last reset
    integer m_xfers = 0, m_live = 0, m_bf = 0, m_bytes = 0;
    integer last_len = 0, last_nrec = 0;
    integer n_full = 0, min_len = 99999, max_len = 0, max_ahead = 0, last_live_ahead = -1;
    integer max_bf_ahead = 0;               // of those ahead, the ones holding backfill
    integer bf_upto [0:MAXT-1];             // transfers with backfill among the first n
    integer last_live_idx = -1, bad_parse = 0;
    always @(esp.done_count) if (esp.done_count > 0) begin : parse_seg
        integer pos, len, plen, idx, ahead, had_bf, j;
        #0;
        pos = 0;
        last_nrec = 0;
        had_bf = 0;
        last_len = esp.seg_len;
        m_xfers = m_xfers + 1;
        if (last_len == 1420) n_full = n_full + 1;
        if (last_len < min_len) min_len = last_len;
        if (last_len > max_len) max_len = last_len;
        while (pos + 28 <= esp.seg_len && esp.seg[pos] === 8'h5A && esp.seg[pos+1] === 8'hA5) begin
            plen = {esp.seg[pos+19], esp.seg[pos+18]};
            len  = 28 + ((plen + 3) / 4) * 4;
            idx  = {esp.seg[pos+7], esp.seg[pos+6], esp.seg[pos+5], esp.seg[pos+4]};
            if (esp.seg[pos+23][7]) begin m_bf = m_bf + 1; had_bf = 1; end
            else begin
                m_live = m_live + 1;
                if (idx >= 0 && idx < MAXL) begin
                    ahead = esp.done_count - 1 - d0_of[idx];
                    if (ahead > max_ahead) max_ahead = ahead;
                    if (esp.done_count < MAXT) begin
                        j = bf_upto[esp.done_count-1] - bf_upto[d0_of[idx]];
                        if (j > max_bf_ahead) max_bf_ahead = j;
                    end
                    last_live_ahead = ahead;
                    last_live_idx = idx;
                end
            end
            m_bytes = m_bytes + len;
            last_nrec = last_nrec + 1;
            pos = pos + len;
        end
        if (pos > esp.seg_len || last_nrec == 0) bad_parse = bad_parse + 1;
        if (esp.done_count < MAXT)
            bf_upto[esp.done_count] = bf_upto[esp.done_count-1] + had_bf;
    end

    // ---- helpers ----
    task automatic wait_clks(input integer n);
        idle_clks(n);
    endtask

    task automatic wait_live;
        begin
            wait (live_todo == 0 && !live_active);
            @(posedge clk);
        end
    endtask

    task automatic wait_bf;
        begin
            wait (bf_todo == 0 && !bf_active);
            @(posedge clk);
        end
    endtask

    task automatic wait_quiet;
        integer q, waited;
        begin
            q = 0;
            waited = 0;
            while (q < 3000) begin
                @(posedge clk);
                waited = waited + 1;
                if (waited > 2_000_000) begin
                    $display("FAIL the link never went quiet");
                    $fatal(1, "tb_rev1_link_tx stops here");
                end
                if (busy === 1'b0 && live_todo == 0 && !live_active && bf_todo == 0 &&
                    !bf_active && cs_n === 1'b1 && esp.is_idle(0)) q = q + 1;
                else q = 0;
            end
        end
    endtask

    task automatic counts_line;
        $fwrite(f_drop, "C %0d %0d %0d %0d %0d %0d\n", cycle, recs_live, recs_backfill,
                live_drops - n_probe_drops, bytes_sent, xfers_sent);
    endtask

    integer probe_base = 0;          // probe drops before the last reset

    // let everything out, then the counters must agree with the model
    task automatic drain;
        begin
            live_todo = 0;
            esp.hold_low = 1'b0;
            link_en = 1'b1;
            enable = 1'b1;
            xfer_timeout = 32'd2000;
            wait_bf;
            wait_quiet;
            chk(xfers_sent === 32'(m_xfers) && recs_live === 32'(m_live) &&
                recs_backfill === 32'(m_bf) && bytes_sent === 32'(m_bytes) &&
                n_pulses == m_xfers,
                "counters equal what the model received");
            counts_line;
        end
    endtask

    task automatic live(input integer n, input integer len, input integer spmin,
                        input integer spmax);
        begin
            live_len = len; live_sp_min = spmin; live_sp_max = spmax;
            live_todo = n;
        end
    endtask

    // wait for the data pulse of a transfer to be under way
    task automatic wait_mid(input integer n);
        integer f;
        begin
            f = esp.cs_falls;
            while (esp.cs_falls == f) @(posedge clk);
            wait_clks(n);
        end
    endtask

    integer cs_fall_cycle = 0;
    always @(negedge q_cs_n) cs_fall_cycle = cycle;

    integer div_list [0:5];
    integer d0, x0, f0, i, k, n0, drops0, bfr0, e1, bfn0, soak0, soak_bf0, soak_dr0, soak_x0;
    integer lo, held_live, ln0, bad;

    // a broken design should not take minutes to say so
    always @(esp.errors) if (esp.errors >= 5) begin
        $display("FAIL the ESP model reported %0d breaches; giving up", esp.errors);
        $fatal(1, "tb_rev1_link_tx stops here");
    end

    // a passing run takes about 6.1 million clocks
    initial begin : watchdog
        #(TCLK * 12_000_000.0);
        $display("FAIL global timeout");
        $fatal(1, "tb_rev1_link_tx stops here");
    end

    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        $sformat(path, "%0s/tb_rev1_link_tx.live", outdir); f_live = $fopen(path, "wb");
        $sformat(path, "%0s/tb_rev1_link_tx.bf", outdir);   f_bf = $fopen(path, "wb");
        $sformat(path, "%0s/tb_rev1_link_tx.drop", outdir); f_drop = $fopen(path, "w");
        seed_l = SEED; seed_b = SEED + 1; seed_m = SEED + 2;
        $display("seed %0d", SEED);
        for (i = 0; i < MAXT; i = i + 1) bf_upto[i] = 0;
        for (i = 0; i < MAXL; i = i + 1) begin d0_of[i] = 0; dropped[i] = 1'b0; end

        // ---- 0: reset and the ready line ----
        $display("phase 0: reset");
        esp.hold_low = 1'b1;
        wait_clks(20);
        chk(cs_n === 1'b1 && sclk === 1'b0 && dq_oe === 1'b0 && bf_ready === 1'b0,
            "in reset: chip select high, clock low, lines released");
        rst_n = 1'b1;
        wait_clks(200);
        chk(dq_oe === 1'b0 && pin_dq === 4'bzzzz, "ready low and idle: lines released");
        esp.hold_low = 1'b0;
        wait_clks(20);
        chk(pin_dq === 4'h0 && q_cs_n === 1'b1, "ready high and idle: lines held low");

        // ---- 1: five RAW16 records per transfer at 2 kS/s ----
        $display("phase 1: xfer_recs 5 at 2 kS/s");
        live(15, 284, 47716, 47716);
        wait_live;
        wait_quiet;
        chk(m_xfers == 3 && n_full == 3 && min_len == 1420 && last_nrec == 5,
            "three transfers of exactly 1420 bytes, five records");
        chk(n_drops == 0, "no drops");
        drain;

        // ---- 2: one record per transfer ----
        $display("phase 2: xfer_recs 1 and 0");
        xfer_recs = 4'd1; xfer_timeout = 0;
        x0 = m_xfers; min_len = 99999; max_len = 0;
        live(10, 284, 16000, 16000);
        wait_live; wait_quiet;
        chk(m_xfers == x0 + 10 && min_len == 284 && max_len == 284,
            "xfer_recs 1: one record per transfer");
        xfer_recs = 4'd0;
        x0 = m_xfers;
        live(4, 60, 6000, 6000);
        wait_live; wait_quiet;
        chk(m_xfers == x0 + 4 && last_len == 60, "xfer_recs 0 is treated as 1");
        drain;

        // ---- 3: mixed sizes, with and without gaps ----
        $display("phase 3: mixed sizes");
        xfer_recs = 4'd15; xfer_timeout = 0;
        n0 = m_live; drops0 = n_drops; max_len = 0; n_b2b = 0; n_gapped = 0;
        live(150, 0, 800, 2500);
        wait_live;
        live_gap_pct = 20;
        live(150, 0, 800, 2500);
        wait_live;
        live_gap_pct = 0;
        drain;
        chk(n_drops == drops0 && m_live == n0 + 300, "300 mixed records, none dropped");
        chk(n_b2b > 40, "records did follow each other with no gap");
        chk(n_gapped > 500, "records did arrive with gaps inside");
        chk(max_len <= 1420 && max_len > 1136, "transfers filled and never over 1420");

        // ---- 4: timeout ----
        $display("phase 4: timeout");
        xfer_recs = 4'd5; xfer_timeout = 0;
        x0 = m_xfers;
        live(2, 284, 100, 100);
        wait_live;
        wait_clks(60000);
        chk(m_xfers == x0 && busy === 1'b1, "timeout 0: a part-filled transfer waits");
        xfer_timeout = 32'd100;
        wait_quiet;
        chk(m_xfers == x0 + 1 && last_len == 568, "then goes when a timeout is set");
        xfer_timeout = 32'd20000;
        f0 = esp.cs_falls;
        live(1, 284, 0, 0);
        wait_live;
        e1 = eop_cycle;
        wait_clks(10000);
        live(1, 284, 0, 0);
        wait_live;
        while (esp.cs_falls == f0) @(posedge clk);
        $display("  timeout 20000: chip select fell %0d clocks after the first record",
                 cs_fall_cycle - e1);
        chk(cs_fall_cycle - e1 >= 20000 && cs_fall_cycle - e1 <= 20030,
            "timeout counts from the first record, measured");
        wait_quiet;
        chk(last_len == 568 && last_nrec == 2, "both records in the timed-out transfer");
        drain;

        // ---- 5: backfill ----
        $display("phase 5: backfill");
        xfer_recs = 4'd5; xfer_timeout = 32'd2000;
        x0 = m_xfers; n0 = m_bf; bfn0 = bf_n;
        bf_len_sel = 0; bf_pause_pct = 2; bf_todo = 60;
        wait_bf; wait_quiet;
        chk(m_bf == n0 + 60 && bf_n == bfn0 + 60, "backfill alone arrives");

        // ready low: backfill may fill only two slots, then live goes next
        esp.hold_low = 1'b1;
        wait_clks(100);
        bfn0 = bf_n; bf_len_sel = 284; bf_pause_pct = 0; bf_todo = 100000;
        wait_clks(40000);
        chk(bf_n == bfn0 + 10, "backfill stops after two finished transfers");
        live(1, 284, 0, 0);
        wait_live;
        wait_clks(2000);
        k = live_n - 1;
        d0 = esp.done_count;
        max_ahead = 0; last_live_idx = -1;
        esp.hold_low = 1'b0;
        while (last_live_idx != k) @(posedge clk);
        $display("  transfers ahead of the live record: %0d", last_live_ahead);
        chk(last_live_ahead == 2, "the live record leaves in the third transfer");

        // continuous backfill, live arriving now and then
        // A live record may also wait for a transfer holding earlier live records
        // (closed by its timeout), so what is bounded is the transfers with backfill.
        bf_pause_pct = 1; max_ahead = 0; max_bf_ahead = 0; n0 = m_bf;
        xfer_recs = 4'd1;
        live(12, 284, 9000, 25000);
        wait_live;
        xfer_recs = 4'd5; xfer_timeout = 32'd3000;
        live(12, 0, 9000, 25000);
        wait_live;
        wait_clks(60000);
        $display("  most transfers ahead of a live record: %0d, holding backfill: %0d",
                 max_ahead, max_bf_ahead);
        chk(max_bf_ahead == 2, "live overtakes backfill: at most two transfers with backfill ahead");
        chk(m_bf > n0 + 50, "backfill kept flowing meanwhile");
        bf_todo = 1;
        drain;

        // ---- 6: ready low for long ----
        $display("phase 6: ready low, drops counted exactly");
        xfer_recs = 4'd5; xfer_timeout = 0;
        esp.hold_low = 1'b1;
        wait_clks(100);
        drops0 = n_drops; f0 = esp.cs_falls; n0 = live_n; x0 = m_live;
        live(30, 284, 3000, 3000);
        wait_live;
        wait_clks(100);
        chk(n_drops == drops0 + 3 && dropped[n0+27] && dropped[n0+28] && dropped[n0+29] &&
            !dropped[n0+26], "4 slots and the FIFO hold 27; the last 3 are dropped");
        chk(live_drops === 32'(n_drops + n_probe_drops - probe_base), "live_drops counts them");
        // 2048 - 7 * 284 = 60 bytes are left
        live_probe_len = 61;
        live(1, 284, 100, 100);
        wait_live;
        chk(n_probe_drops == 1, "one byte more than is free is refused");
        live(1, 60, 100, 100);
        wait_live;
        chk(n_drops == drops0 + 3, "a record that exactly fits is taken");
        live(1, 28, 100, 100);
        wait_live;
        chk(n_drops == drops0 + 4, "then nothing fits");
        chk(esp.cs_falls == f0 && dq_oe === 1'b0 && busy === 1'b1,
            "nothing sent and lines released while ready is low");
        esp.hold_low = 1'b0;
        xfer_timeout = 32'd2000;
        wait_quiet;
        chk(m_live == x0 + 28, "everything held goes out when ready returns");
        drain;

        // ---- 7: ready drops in mid-transfer ----
        $display("phase 7: ready dropped in mid-transfer");
        xfer_recs = 4'd5;
        xfer_timeout = 0;
        x0 = m_xfers; k = esp.drops_done;
        esp.drop_clks = 40000; esp.drop_at = 200;
        live(15, 284, 2000, 2000);
        wait_live; wait_quiet;
        chk(esp.drops_done == k + 1 && m_xfers == x0 + 3 && esp.max_low_run > 20000,
            "the transfer completes and the next waits for ready");
        esp.drop_clks = 3000; esp.drop_at = 1400;
        live(10, 284, 2000, 2000);
        wait_live; wait_quiet;
        chk(esp.drops_done == k + 2 && m_xfers == x0 + 5, "also near the end of a transfer");
        drain;

        // ---- 8: link_en and enable ----
        $display("phase 8: link_en low, enable low");
        xfer_recs = 4'd5; xfer_timeout = 0;
        link_en = 1'b0;
        wait_clks(20);
        drops0 = n_drops; f0 = esp.cs_falls; n0 = live_n; x0 = m_live;
        bfr0 = n_bfready; bfn0 = bf_n; ln0 = m_bf;
        bf_len_sel = 284; bf_pause_pct = 0; bf_todo = 5;
        live(30, 284, 3000, 3000);
        wait_live;
        wait_clks(100);
        chk(n_drops == drops0 + 3 && dropped[n0+27] && !dropped[n0+26],
            "link_en low: held until full, then dropped and reported");
        chk(esp.cs_falls == f0, "link_en low: no transfer starts");
        chk(n_bfready == bfr0 && bf_n == bfn0, "link_en low: no backfill taken");
        link_en = 1'b1; xfer_timeout = 32'd2000;
        wait_bf; wait_quiet;
        chk(m_live == x0 + 27 && m_bf == ln0 + 5, "all held records and the backfill go out");
        drain;

        xfer_timeout = 0;
        link_en = 1'b0;
        x0 = m_live;
        live(7, 284, 500, 500);
        wait_live;
        wait_clks(2000);
        enable = 1'b0; link_en = 1'b1;
        f0 = esp.cs_falls; drops0 = n_drops; bfr0 = n_bfready; n0 = live_n; ln0 = m_bf;
        bf_todo = 2;
        wait_clks(20000);
        chk(esp.cs_falls == f0, "enable low: no transfer starts");
        live(4, 284, 500, 500);
        wait_live;
        wait_clks(100);
        chk(n_drops == drops0 + 4 && dropped[n0] && dropped[n0+3],
            "enable low: every live record is dropped and reported");
        chk(n_bfready == bfr0, "enable low: no backfill taken");
        enable = 1'b1; xfer_timeout = 32'd2000;
        wait_bf; wait_quiet;
        chk(m_live == x0 + 7 && m_bf == ln0 + 2, "what was held before goes out");

        xfer_timeout = 0;
        x0 = m_xfers;
        live(5, 284, 100, 100);
        wait_mid(3000);
        link_en = 1'b0; enable = 1'b0;
        wait_clks(30000);
        chk(m_xfers == x0 + 1 && last_len == 1420,
            "a transfer that has begun is finished, link_en and enable low");
        drain;

        // ---- 9: xfer_fixed ----
        $display("phase 9: xfer_fixed");
        xfer_fixed = 1'b1; tag = 1; xfer_recs = 4'd2; xfer_timeout = 32'd2000;
        x0 = m_xfers; min_len = 99999; max_len = 0;
        live(20, 0, 2000, 12000);
        bf_len_sel = 0; bf_todo = 8;
        wait_live; wait_bf;
        drain;
        chk(m_xfers > x0 + 5 && min_len == 1420 && max_len == 1420,
            "every transfer padded to 1420 bytes");
        xfer_fixed = 1'b0; tag = 0;

        // ---- 10: qspi_div ----
        $display("phase 10: qspi_div");
        div_list[0] = 2; div_list[1] = 3; div_list[2] = 6;
        div_list[3] = 12; div_list[4] = 0; div_list[5] = 1;
        xfer_recs = 4'd5; xfer_timeout = 0;
        for (i = 0; i < 6; i = i + 1) begin
            qspi_div = 8'(div_list[i]);
            x0 = m_xfers;
            live(5, 284, 100, 100);
            wait_live; wait_quiet;
            $display("  qspi_div %0d: bus period %0d clocks", div_list[i], esp.period_clks);
            chk(m_xfers == x0 + 1 &&
                esp.period_clks == 2 * (div_list[i] < 2 ? 2 : div_list[i]),
                "bus clock follows qspi_div, at least 2");
        end
        qspi_div = 8'd3;
        live(10, 284, 100, 100);
        wait_mid(3000);
        qspi_div = 8'd12;
        x0 = m_xfers;
        while (m_xfers == x0) @(posedge clk);
        chk(esp.period_clks == 6, "a change does not disturb the transfer running");
        wait_live; wait_quiet;
        chk(esp.period_clks == 24, "and applies to the next one");
        qspi_div = 8'd2;
        drain;

        // ---- 11: t_tx with a tick whose bytes all move ----
        $display("phase 11: tick steps by 0x01010101");
        xfer_recs = 4'd5; xfer_timeout = 0;
        tick_step = 32'h0101_0101;
        x0 = m_xfers;
        live(30, 284, 2000, 2000);
        wait_live; wait_quiet;
        chk(m_xfers == x0 + 6, "six transfers for the t_tx check");
        tick_step = 32'd1;
        drain;

        // ---- 12: reset in mid-transfer ----
        $display("phase 12: reset in mid-transfer");
        xfer_recs = 4'd5; xfer_timeout = 0;
        lo = live_n; x0 = m_live;
        live(8, 284, 100, 100);
        wait_mid(4000);
        wait_live;
        chk(cs_n === 1'b0 && busy === 1'b1, "reset strikes inside a transfer");
        counts_line;
        held_live = live_n;
        rst_n = 1'b0;
        wait_clks(3);
        chk(q_cs_n === 1'b1 && q_sclk === 1'b0 && pin_dq === 4'bzzzz && dq_oe === 1'b0,
            "bus idle and released in reset");
        wait_clks(30);
        esp.mark_reset;
        $fwrite(f_drop, "R %0d %0d %0d\n", cycle, lo, held_live);
        m_xfers = 0; m_live = 0; m_bf = 0; m_bytes = 0; n_pulses = 0;
        probe_base = n_probe_drops; n_probe_drops = 0;
        rst_n = 1'b1;
        wait_clks(10);
        chk(xfers_sent === 0 && recs_live === 0 && recs_backfill === 0 &&
            live_drops === 0 && bytes_sent === 0 && busy === 1'b0,
            "counters and busy cleared");
        xfer_timeout = 32'd20000;
        live(12, 284, 3000, 3000);
        wait_live; wait_quiet;
        chk(m_live == 12 && m_xfers == 3 && recs_live === 32'd12,
            "clean operation after reset, nothing stale");
        drain;

        // ---- 13: soak ----
        $display("phase 13: random soak, seed %0d", SEED + 2);
        tag = 2;
        soak0 = live_n; soak_bf0 = bf_n; soak_dr0 = n_drops; soak_x0 = m_xfers;
        bf_len_sel = 0; bf_pause_pct = 1; live_gap_pct = 3;
        live(SOAK_N, 1, 0, 2200);
        k = 0;
        while (live_todo > 0) begin
            wait_clks(2000 + {$random(seed_m)} % 16000);
            // whatever blocked the link lasts one such interval
            link_en = 1'b1; esp.hold_low = 1'b0; enable = 1'b1;
            k = k + 1;
            case ({$random(seed_m)} % 10)
                0: xfer_recs = ({$random(seed_m)} % 4 == 0)
                               ? 4'({$random(seed_m)} % 2) : 4'(5 + {$random(seed_m)} % 11);
                1: xfer_timeout = ({$random(seed_m)} % 4 == 0) ? 32'd0
                                  : 32'(1000 + {$random(seed_m)} % 20000);
                2: qspi_div = ({$random(seed_m)} % 8 == 0) ? 8'd4
                              : 8'({$random(seed_m)} % 4);
                3: xfer_fixed = ({$random(seed_m)} % 4 == 0);
                4: link_en = 1'b0;
                5: esp.hold_low = 1'b1;
                6: esp.rearm_clks = 10 + {$random(seed_m)} % 4000;
                7: begin
                       esp.drop_clks = 100 + {$random(seed_m)} % 20000;
                       esp.drop_at = 4 * (1 + {$random(seed_m)} % 60);
                   end
                8: bf_todo = bf_todo + {$random(seed_m)} % 20;
                default: enable = ({$random(seed_m)} % 3 != 0);
            endcase
        end
        live_gap_pct = 0;
        qspi_div = 8'd2; xfer_fixed = 1'b0; xfer_recs = 4'd5; esp.rearm_clks = 200;
        esp.drop_at = -1;
        drain;
        $display("  most transfers with backfill ahead of a live record: %0d", max_bf_ahead);
        chk(max_bf_ahead <= 2, "soak: at most two transfers with backfill ahead");
        $display("  soak: %0d live, %0d dropped, %0d backfill, %0d transfers",
                 live_n - soak0, n_drops - soak_dr0, bf_n - soak_bf0, m_xfers - soak_x0);
        chk(live_n - soak0 >= 3000, "soak: at least 3,000 records");
        chk(n_drops - soak_dr0 > 20 && n_drops - soak_dr0 < (live_n - soak0) * 3 / 4,
            "soak: both drops and deliveries happened");
        chk(bf_n - soak_bf0 > 100, "soak: backfill happened");

        // ---- the end ----
        chk(bad_drop == 0, "every drop report named the record being offered, once");
        chk(bad_parse == 0, "every transfer began with whole records");
        chk(esp.errors == 0, "the ESP model saw no breach");
        chk(busy === 1'b0, "idle at the end");

        $fclose(f_live); $fclose(f_bf); $fclose(f_drop);
        esp.close_file;

        $display("%0d checks, %0d errors, %0d model errors, %0d clocks",
                 checks, errors, esp.errors, cycle);
        if (errors != 0 || checks != EXPECTED) begin
            $display("FAILED (%0d checks expected)", EXPECTED);
            $fatal(1, "tb_rev1_link_tx stops here");
        end else begin
            $display("ALL CHECKS PASSED");
            $finish;
        end
    end

endmodule

`default_nettype wire
