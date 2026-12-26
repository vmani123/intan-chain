`timescale 1ns/1ps
// ============================================================================
// tb_rev1_regs.sv -- the Rev1 register block, every register over the UART.
// ----------------------------------------------------------------------------
// A real ctrl_regs (bus on, Rev1 parameters) behind a UART, with rev1_regs as
// the responder. The DUT instance and the list of registers come from
// tb_rev1_regs_walk.svh, which the generator writes from the same table as the
// map, so the bench cannot fall behind it. The expectations of the g_ checks
// are written by hand and do NOT come from the table, so that a wrong table
// fails too.
//
// The setting ports are gathered in pv, the strobe ports in sv and the status
// ports are fed from drv, one 32-bit word per address. Every write is followed
// by a compare of all of pv, so a write that moves the wrong port fails, and by
// a read of the address, so that a stored strobe bit is seen after the all-ones
// write. Random status values alone would miss a stuck or swapped status bit,
// so every status word also gets fixed patterns that tell any two of its bits
// apart. Monitors watch the bus and the strobes on every clock.
// ============================================================================

`default_nettype none

module tb_rev1_regs;

    localparam real BIT_NS = 200.0;                 // 5 Mbaud
    localparam [31:0] FRAMES = 32'h5EAF_0123;       // what ctrl_regs' register 10 shows

    reg clk = 1'b0;
    always #12.5 clk = ~clk;                        // 40 MHz

    reg  rst_n = 1'b0;
    reg  rx    = 1'b1;
    wire tx;

    // ---------------------------------------------- the chain under test
    wire [7:0]  rx_data, tx_data;
    wire        rx_valid, tx_send, tx_ready;
    wire        ext_wr, ext_rd, ext_ack;
    wire [7:0]  ext_addr;
    wire [31:0] ext_wdata, ext_rdata;

    uart_rx #(.CLK_HZ(40_000_000), .BAUD(5_000_000)) u_rx (
        .clk(clk), .rst(!rst_n), .rx(rx), .data(rx_data), .valid(rx_valid));

    ctrl_regs #(.EXT_EN(1'b1), .ID_VALUE(32'h1C10_0003),
                .SPI_DIV_RESET(3), .SPI_DIV_MIN(1)) u_regs (
        .clk(clk), .rst(!rst_n), .rx_data(rx_data), .rx_valid(rx_valid),
        .tx_data(tx_data), .tx_send(tx_send), .tx_ready(tx_ready),
        .ctrl(), .sample_period(), .phase_select(), .mode(), .spi_div(),
        .clear_counters_stb(), .diag_ptr(), .diag_len(), .diag_cmd_we(),
        .diag_cmd_wdata(), .diag_go_stb(),
        .frames(FRAMES), .dgrams(32'd0), .fifo_high(32'd0), .overruns(32'd0),
        .stalls(32'd0), .spi_cycles(32'd0), .link_checks(32'd0),
        .link_err0(32'd0), .link_err1(32'd0), .link_last0(32'd0),
        .link_last1(32'd0), .miso_stat(32'd0), .miso_edges0(32'd0),
        .miso_edges1(32'd0), .caps(32'd0), .diag_status(3'd0),
        .diag_cmd_rd(16'd0), .diag_res0(32'd0), .diag_res1(32'd0),
        .diag_raw0(78'd0), .diag_raw1(78'd0),
        .ext_wr(ext_wr), .ext_rd(ext_rd), .ext_addr(ext_addr),
        .ext_wdata(ext_wdata), .ext_ack(ext_ack), .ext_rdata(ext_rdata));

    uart_tx #(.CLK_HZ(40_000_000), .BAUD(5_000_000)) u_tx (
        .clk(clk), .rst(!rst_n), .data(tx_data), .send(tx_send),
        .busy(), .ready(tx_ready), .tx(tx));

    wire [2047:0] pv;               // setting ports
    wire [2047:0] sv;               // strobe ports
    reg  [2047:0] drv = 2048'd0;    // what the status ports are fed

    `include "tb_rev1_regs_walk.svh"

    // ---------------------------------------------- model and checking
    reg [2047:0] ex;                // what pv should show
    reg [2047:0] pmask, smask;

    integer checks = 0, errors = 0;

    task chk(input ok, input [511:0] name);
        begin
            checks = checks + 1;
            if (ok !== 1'b1) begin
                errors = errors + 1;
                if (errors <= 40) $display("FAIL: %0s (t=%0t)", name, $time);
            end
        end
    endtask

    // ---------------------------------------------- monitors
    integer mon_clks = 0;
    integer bad_ack = 0, bad_stb = 0;
    integer n_stb_clks = 0, n_bus = 0;
    integer exp_stb_clks = 0, exp_bus = 0;
    reg     prev_any = 1'b0, prev_wr = 1'b0, prev_stb = 1'b0;

    // Collected over one transaction.
    reg [2047:0] seen;
    integer      seen_clks = 0, same_bad = 0;

    wire [2047:0] stb_now = sv & smask;

    always @(negedge clk) begin
        mon_clks = mon_clks + 1;
        if (mon_clks > 2) begin
            if (ext_ack !== 1'b0 && !(ext_ack === 1'b1 && prev_any)) bad_ack = bad_ack + 1;
            if (stb_now !== 2048'd0) begin
                if (!prev_wr || prev_stb) bad_stb = bad_stb + 1;
                n_stb_clks = n_stb_clks + 1;
                seen       = seen | stb_now;
                seen_clks  = seen_clks + 1;
                if ((pv & pmask) !== ex) same_bad = same_bad + 1;
            end
            if (ext_wr === 1'b1) n_bus = n_bus + 1;
            if (ext_rd === 1'b1) n_bus = n_bus + 1;
        end
        prev_any = (ext_wr === 1'b1) || (ext_rd === 1'b1);
        prev_wr  = (ext_wr === 1'b1);
        prev_stb = (stb_now !== 2048'd0);
    end

    // g_pt: the pass-through ports in the clock of pt_go
    integer    pt_n = 0;
    reg        pt_s_read, pt_s_dev;
    reg [7:0]  pt_s_reg, pt_s_wdata;

    always @(negedge clk) begin
        if (u_dut.pt_go === 1'b1) begin
            pt_n       = pt_n + 1;
            pt_s_read  = u_dut.pt_read;
            pt_s_dev   = u_dut.pt_dev;
            pt_s_reg   = u_dut.pt_reg;
            pt_s_wdata = u_dut.pt_wdata;
        end
    end

    // ro_live: a status word that is new on every clock
    reg        live_on = 1'b0;
    integer    live_i = 0;
    reg [31:0] live_val;
    integer    seed = 32'h1C10;

    reg [31:0] live_new;
    always @(negedge clk) begin
        if (live_on) begin
            live_new = $random(seed);
            if ((live_new & walk_romask(live_i[5:0]))
                    == (drv[32*live_i +: 32] & walk_romask(live_i[5:0])))
                live_new = ~drv[32*live_i +: 32];
            drv[32*live_i +: 32] = live_new;
        end
    end
    // drv moves only on falling edges, so this is what the DUT samples.
    always @(posedge clk)
        if (live_on && ext_rd === 1'b1)
            live_val <= drv[32*live_i +: 32] & walk_romask(live_i[5:0]);

    // ---------------------------------------------- serial wires
    task send_char(input [7:0] b);
        integer k;
        begin
            rx = 1'b0;
            #(BIT_NS);
            for (k = 0; k < 8; k = k + 1) begin
                rx = b[k];                              // LSB first
                #(BIT_NS);
            end
            rx = 1'b1;
            #(BIT_NS);
        end
    endtask

    // A right-aligned string; the zero bytes above it are not sent.
    task send_line(input [127:0] s);
        integer k;
        begin
            for (k = 15; k >= 0; k = k - 1)
                if (s[8*k +: 8] != 8'd0) send_char(s[8*k +: 8]);
            send_char(8'h0A);
        end
    endtask

    // The receiver runs beside the sender: a reply can start before the last
    // stop bit has ended.
    reg [127:0] line, acc = 128'd0;
    integer     n_lines = 0;
    reg [7:0]   rb;
    integer     rk;

    always begin
        @(negedge tx);
        #(BIT_NS * 1.5);
        for (rk = 0; rk < 8; rk = rk + 1) begin
            rb[rk] = tx;
            #(BIT_NS);
        end
        if (rb == 8'h0A) begin
            line    = acc;
            acc     = 128'd0;
            n_lines = n_lines + 1;
        end else begin
            acc = {acc[119:0], rb};
        end
    end

    reg [127:0] reply;
    task transact(input [127:0] cmd);
        integer n0;
        begin
            n0 = n_lines;
            send_line(cmd);
            wait (n_lines != n0);
            reply = line;
            #(BIT_NS * 2);
        end
    endtask

    // ---------------------------------------------- lines
    function [7:0] hexc(input [3:0] n);
        hexc = (n < 4'd10) ? (8'h30 + n) : (8'h61 + n - 8'd10);
    endfunction

    function [15:0] hex2(input [7:0] v);
        hex2 = {hexc(v[7:4]), hexc(v[3:0])};
    endfunction

    function [63:0] hex8(input [31:0] v);
        hex8 = {hex2(v[31:24]), hex2(v[23:16]), hex2(v[15:8]), hex2(v[7:0])};
    endfunction

    function [127:0] rline(input [7:0] a);
        rline = {"R ", hex2(a)};
    endfunction

    function [127:0] wline(input [7:0] a, input [31:0] d);
        wline = {"W ", hex2(a), " ", hex8(d)};
    endfunction

    function [127:0] rreply(input [7:0] a, input [31:0] v);
        rreply = {hex2(a), "=", hex8(v)};
    endfunction

    // ---------------------------------------------- bus transactions
    task expect_line(input [127:0] cmd, input [127:0] want, input [511:0] name);
        begin
            transact(cmd);
            if (reply !== want && errors < 40)
                $display("    sent [%0s] want [%0s] got [%0s]", cmd, want, reply);
            chk(reply === want, name);
        end
    endtask

    // A line to 40..7F.
    task ext_line(input [127:0] cmd, input [127:0] want, input [511:0] name);
        begin
            exp_bus = exp_bus + 1;
            expect_line(cmd, want, name);
        end
    endtask

    // Write d to address a, updating the model first. One check: the reply.
    task ext_write(input [7:0] a, input [31:0] d, input [511:0] name);
        reg [5:0] i;
        begin
            i = a[5:0];
            if (walk_kind(i) == 2'd1) ex[32*i +: 32] = walk_store(i, d);
            if ((d & walk_stbmask(i)) != 32'd0) exp_stb_clks = exp_stb_clks + 1;
            seen      = 2048'd0;
            seen_clks = 0;
            same_bad  = 0;
            ext_line(wline(a, d), (walk_kind(i) == 2'd1) ? "ok" : "err", name);
        end
    endtask

    task new_status;
        integer k;
        begin
            @(negedge clk);
            for (k = 0; k < 64; k = k + 1) drv[32*k +: 32] = $random(seed);
        end
    endtask

    // What a read of word i should answer now.
    function [127:0] read_want(input [5:0] i);
        case (walk_kind(i))
            2'd1:    read_want = rreply({2'b01, i}, ex[32*i +: 32]);
            2'd2:    read_want = rreply({2'b01, i}, drv[32*i +: 32] & walk_romask(i));
            default: read_want = "err";
        endcase
    endfunction

    task model_reset;
        integer k;
        begin
            for (k = 0; k < 64; k = k + 1) ex[32*k +: 32] = walk_reset(k[5:0]);
        end
    endtask

    // ro_pat: patterns 0 to 4 put bit n of the bit number into each bit, so
    // any two bits differ in one of them; 5 to 9 are their complements.
    function [31:0] bit_pat(input integer p);
        reg [31:0] v;
        begin
            case (p % 5)
                0:       v = 32'hAAAA_AAAA;
                1:       v = 32'hCCCC_CCCC;
                2:       v = 32'hF0F0_F0F0;
                3:       v = 32'hFF00_FF00;
                default: v = 32'hFFFF_0000;
            endcase
            bit_pat = (p < 5) ? v : ~v;
        end
    endfunction

    // ---------------------------------------------- the run
    localparam integer EXPECTED_CHECKS =
          4                             // g_count
        + 27                            // g_reset
        + 64                            // w_reset
        + 9 + 4 + 1                     // g_addr, g_pt, g_err
        + 64 * 4 * 5                    // the four writes per address
        + 64 * 4                        // w_read
        + 2 * WALK_N_STB                // w_one
        + 10 * WALK_N_RO                // ro_pat
        + WALK_N_RO                     // ro_live
        + 13 + 6                        // o_regs, o_err
        + WALK_N_RW + 4                 // r_all
        + 3 * WALK_N_RW                 // r_wr
        + 4;                            // monitors

    integer        i, j, n, b;
    reg [31:0]     d;
    reg [2047:0]   want_stb;
    integer        bus_before, lines_before, ack_seen, pv_bad;
    reg            all_changed;

    initial begin
        seen = 2048'd0;
        for (i = 0; i < 64; i = i + 1) begin
            pmask[32*i +: 32] = walk_rwmask(i[5:0]);
            smask[32*i +: 32] = walk_stbmask(i[5:0]);
        end
        model_reset;

        repeat (8) @(posedge clk);
        @(negedge clk) rst_n = 1'b1;
        repeat (5) @(posedge clk);
        @(negedge clk);

        // ---- 5.3, written by hand -----------------------------------------
        chk(WALK_N_MAPPED == 58, "g_count mapped");
        chk(WALK_N_RW == 17, "g_count rw");
        chk(WALK_N_RO == 41, "g_count ro");
        chk(WALK_N_STB == 7, "g_count strobes");

        chk(u_dut.psram_rd_phase === 4'd3, "g_reset psram_rd_phase");
        chk(u_dut.psram_fast === 1'b0, "g_reset psram_fast");
        chk(u_dut.key_interval === 16'd256, "g_reset key_interval");
        chk(u_dut.codec_en === 1'b0, "g_reset codec_en");
        chk(u_dut.qspi_div === 8'd6, "g_reset qspi_div");
        chk(u_dut.xfer_recs === 4'd5, "g_reset xfer_recs");
        chk(u_dut.xfer_fixed === 1'b0, "g_reset xfer_fixed");
        chk(u_dut.xfer_timeout === 32'd480_000, "g_reset xfer_timeout");
        chk(u_dut.sens_wd_ticks === 32'd4_800_000, "g_reset sens_wd_ticks");
        chk(u_dut.sd_mode === 2'd0, "g_reset sd_mode");
        chk(u_dut.status_period === 32'd0, "g_reset status_period");
        chk(u_dut.link_src === 2'd0, "g_reset link_src");
        chk(u_dut.link_pin_inv === 1'b0, "g_reset link_pin_inv");
        chk(u_dut.spill_ticks === 32'd96_000_000, "g_reset spill_ticks");
        chk(u_dut.sd_sector_in === 32'd2048, "g_reset sd_sector_in");
        chk(u_dut.ring_ovr === 2'd3, "g_reset ring_ovr");
        chk(u_dut.stream_en === 1'b0, "g_reset stream_en");
        chk(u_dut.bc_en === 1'b0, "g_reset bc_en");
        chk(u_dut.port_ovr_en === 1'b0, "g_reset port_ovr_en");
        chk(u_dut.ring_ovr_en === 1'b0, "g_reset ring_ovr_en");
        chk(u_dut.sd_enable === 1'b0, "g_reset sd_enable");
        chk(u_dut.sd_cd_inv === 1'b0, "g_reset sd_cd_inv");
        chk(u_dut.imu_en === 1'b0, "g_reset imu_en");
        chk(u_dut.mag_en === 1'b0, "g_reset mag_en");
        chk(u_dut.imu_clkin_en === 1'b0, "g_reset imu_clkin_en");
        chk(u_dut.imu_period === 32'd0, "g_reset imu_period");
        chk(u_dut.mag_period === 32'd0, "g_reset mag_period");

        // ---- every address reads its reset value --------------------------
        for (i = 0; i < 64; i = i + 1) begin
            new_status;
            ext_line(rline(8'h40 + i), read_want(i[5:0]), "w_reset");
        end

        // ---- by hand again -------------------------------------------------
        ext_line("R 48", "48=00003030", "g_addr R 48");
        ext_line("R 54", "54=00000605", "g_addr R 54");
        ext_line("R 69", "69=00493e00", "g_addr R 69");
        ext_write(8'h54, 32'h0000_0000, "g_addr W 54 0");
        ext_line("R 54", "54=00000201", "g_addr minimums");
        // one below the qspi_div minimum; 54 ends as it was
        ext_write(8'h54, 32'h0000_0101, "g_addr W 54 101");
        ext_line("R 54", "54=00000201", "g_addr qspi_div 1");
        ext_write(8'h48, 32'h0000_0071, "g_addr W 48");
        chk(u_dut.psram_fast === 1'b1 && u_dut.psram_rd_phase === 4'd7, "g_addr ports");

        pt_n = 0;
        ext_write(8'h6A, 32'h0102_7600, "g_pt first write");
        chk(pt_n == 1 && pt_s_read === 1'b1 && pt_s_dev === 1'b0
                && pt_s_reg === 8'h76 && pt_s_wdata === 8'h00, "g_pt read of IMU 76");
        pt_n = 0;
        ext_write(8'h6A, 32'h0101_5A3C, "g_pt second write");
        chk(pt_n == 1 && pt_s_read === 1'b0 && pt_s_dev === 1'b1
                && pt_s_reg === 8'h5A && pt_s_wdata === 8'h3C, "g_pt write of mag 5a");

        @(negedge clk);
        drv = 2048'd0;
        drv[32*('h61 - 'h40) + 8 +: 8] = 8'd11;
        ext_line("R 61", "61=00000b00", "g_err sd_err_code");

        // ---- the walk -------------------------------------------------------
        for (i = 0; i < 64; i = i + 1) begin
            for (j = 0; j < 4; j = j + 1) begin
                d = (j == 0) ? 32'hFFFF_FFFF : (j == 1) ? 32'd0 : $random(seed);
                ext_write(8'h40 + i, d, "w_write");
                chk((pv & pmask) === ex, "w_ports");
                want_stb = 2048'd0;
                want_stb[32*i +: 32] = d & walk_stbmask(i[5:0]);
                chk(seen === want_stb, "w_which");
                chk(seen_clks == ((want_stb != 2048'd0) ? 1 : 0), "w_once");
                chk(same_bad == 0, "w_same");
                // After every write: the all-ones one shows a stored strobe.
                new_status;
                ext_line(rline(8'h40 + i), read_want(i[5:0]), "w_read");
            end
        end

        // ---- every strobe bit on its own, twice ----------------------------
        for (i = 0; i < 64; i = i + 1) begin
            for (b = 0; b < 32; b = b + 1) begin
                d = walk_stbmask(i[5:0]);
                if (d[b]) begin
                    for (n = 0; n < 2; n = n + 1) begin
                        d = ex[32*i +: 32] | (32'd1 << b);
                        seen = 2048'd0;
                        seen_clks = 0;
                        exp_stb_clks = exp_stb_clks + 1;
                        exp_bus = exp_bus + 1;
                        transact(wline(8'h40 + i, d));
                        want_stb = 2048'd0;
                        want_stb[32*i + b] = 1'b1;
                        chk(reply === "ok" && seen === want_stb && seen_clks == 1
                                && (pv & pmask) === ex, "w_one");
                    end
                end
            end
        end

        // ---- every status bit, both ways, and apart from every other --------
        for (i = 0; i < 64; i = i + 1) begin
            if (walk_kind(i[5:0]) == 2'd2) begin
                for (n = 0; n < 10; n = n + 1) begin
                    new_status;                     // the other words stay random
                    drv[32*i +: 32] = bit_pat(n);
                    ext_line(rline(8'h40 + i), read_want(i[5:0]), "ro_pat");
                end
            end
        end

        // ---- status that changes on every clock ----------------------------
        for (i = 0; i < 64; i = i + 1) begin
            if (walk_kind(i[5:0]) == 2'd2) begin
                live_i  = i;
                live_on = 1'b1;
                exp_bus = exp_bus + 1;
                transact(rline(8'h40 + i));
                live_on = 1'b0;
                chk(reply === rreply(8'h40 + i, live_val), "ro_live");
            end
        end

        // ---- the old registers ----------------------------------------------
        expect_line("R 1f", "1f=1c100003", "o_regs ID");
        expect_line("R 04", "04=00000003", "o_regs SPI_DIV");
        expect_line("W 04 00000000", "ok", "o_regs W 04");
        expect_line("R 04", "04=00000001", "o_regs SPI_DIV floor");
        expect_line("W 01 00012345", "ok", "o_regs W 01");
        expect_line("R 01", "01=00012345", "o_regs R 01");
        expect_line("W 02 00000063", "ok", "o_regs W 02");
        expect_line("R 02", "02=0000000f", "o_regs R 02");
        expect_line("R 10", rreply(8'h10, FRAMES), "o_regs frames");
        expect_line("W 10 00000001", "err", "o_regs W 10");
        expect_line("W 22 00000003", "ok", "o_regs W 22");
        expect_line("R 22", "22=00000003", "o_regs R 22");
        expect_line("R 2b", "2b=00000000", "o_regs R 2b");

        bus_before = n_bus;
        expect_line("R 3f", "err", "o_err 3f");
        expect_line("R 80", "err", "o_err 80");
        expect_line("R c8", "err", "o_err c8");
        expect_line("W 48 12", "err", "o_err short write");
        expect_line("R 4g", "err", "o_err bad hex");
        chk(n_bus == bus_before, "o_err no bus pulse");

        // ---- reset with every setting changed -------------------------------
        for (i = 0; i < 64; i = i + 1)
            if (walk_kind(i[5:0]) == 2'd1)
                ext_write(8'h40 + i, ~walk_reset(i[5:0]) & walk_rwmask(i[5:0]), "r_all write");
        all_changed = 1'b1;
        for (i = 0; i < 64; i = i + 1)
            if (walk_kind(i[5:0]) == 2'd1
                    && (pv[32*i +: 32] & walk_rwmask(i[5:0])) === walk_reset(i[5:0]))
                all_changed = 1'b0;
        chk(all_changed && (pv & pmask) === ex, "r_all every setting changed");
        seen_clks = 0;
        @(negedge clk) rst_n = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk) rst_n = 1'b1;
        model_reset;
        repeat (4) @(posedge clk);
        chk((pv & pmask) === ex, "r_all reset values");
        chk(seen_clks == 0, "r_all no strobe");
        ext_line("R 48", "48=00003030", "r_all R 48");

        // ---- reset in the clock of ext_wr: nothing stored, no answer --------
        for (i = 0; i < 64; i = i + 1) begin
            if (walk_kind(i[5:0]) == 2'd1) begin
                seen_clks    = 0;
                ack_seen     = 0;
                pv_bad       = 0;
                lines_before = n_lines;
                exp_bus      = exp_bus + 1;
                fork
                    send_line(wline(8'h40 + i, 32'hFFFF_FFFF));
                    begin
                        @(posedge ext_wr);
                        @(negedge clk) rst_n = 1'b0;        // sampled at E1
                        repeat (4) begin
                            @(negedge clk);
                            if (ext_ack !== 1'b0) ack_seen = ack_seen + 1;
                            // from the first clock of reset on
                            if ((pv & pmask) !== ex) pv_bad = pv_bad + 1;
                        end
                        rst_n = 1'b1;
                    end
                join
                #(BIT_NS * 40);
                chk((pv & pmask) === ex && seen_clks == 0, "r_wr nothing stored, no strobe");
                chk(ack_seen == 0 && n_lines == lines_before, "r_wr no answer");
                chk(pv_bad == 0, "r_wr reset value on every clock");
            end
        end

        // ---- monitors -------------------------------------------------------
        repeat (8) @(posedge clk);
        chk(bad_ack == 0, "m_ack");
        chk(bad_stb == 0, "m_stb_when");
        chk(n_stb_clks == exp_stb_clks, "m_stb_sum");
        chk(n_bus == exp_bus, "m_bus");

        $display("%0d checks, %0d failed, %0d expected; %0d bus accesses, %0d strobe clocks",
                 checks, errors, EXPECTED_CHECKS, n_bus, n_stb_clks);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $fatal(1, "tb_rev1_regs failed");
        end
    end

    initial begin
        #100_000_000;
        $display("FAIL: timeout after %0d checks, %0d failed", checks, errors);
        $fatal(1, "tb_rev1_regs timed out");
    end

endmodule

`default_nettype wire
