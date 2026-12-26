// ============================================================================
// tb_rev1_core.sv -- rev1_core end to end, against a model of every device.
// ----------------------------------------------------------------------------
// The core runs with one flip-flop on every pad signal, as in the board top,
// against two emulated RHD2164s, two PSRAM models, the ESP receiver model,
// the card model and both sensor models. The bench drives it only the way a
// host and an ESP can: the UART text protocol, the ready line, the link pin
// and back-channel frames.
//
// The bench judges registers and pins itself. What arrived is written to
// files and judged by tools/rev1/check_e2e.py (run by the manifest), which
// computes the expected samples without looking at the design:
//   tb_rev1_core_<SCEN>.xfer   every transfer the ESP model took
//   tb_rev1_core_<SCEN>.ev     what the bench did, and the final registers
//   tb_rev1_core_<SCEN>.card   the card store (SCEN 4 and 5)
//
// One scenario per run, one manifest per scenario:
//   0 raw streaming from the emulators; every register group; port override;
//     the diagnostic list, run while stopped and refused while sampling
//   1 codec on, off and on in mid-stream
//   2 ready held low for less than the ring holds
//   3 ready held low for longer than the ring holds
//   4 card records everything, both sensors, codec, STATUS
//   5 TIME, ACK, RANGE, spill to card while ready is low, LINK, card pulled
//   6 delay from sample capture to transfer
//
// Waits are shortened through parameters (baud rates, PSRAM start-up, the
// millisecond scales, a 32 kB ring). Only scenario 0 runs the 192 MHz clock
// of the emulators, which is a fifth of the simulation's work.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_core #(
    parameter int SCEN = 0
);

    localparam int EXPECTED_CHECKS = (SCEN == 0) ? 26 : (SCEN == 5) ? 8 : 7;

    localparam int BAUD    = 6_000_000;
    localparam int BC_BAUD = 3_000_000;
    localparam real BITP   = 1.0e9 / BAUD;
    localparam real BCBITP = 1.0e9 / BC_BAUD;
    localparam int CHIP_AW = 14;                    // 16 kB a chip, a 32 kB ring

    integer checks = 0, errors = 0;

    task chk(input cond, input [8*48-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s  at %0t", name, $time); end
        end
    endtask

    // ---------------- clocks ----------------
    // 95.97 MHz. With the emulators running, the 192 MHz clock is its source.
    reg clk = 1'b0, clk192 = 1'b0, rst_n = 1'b0;
    initial begin
        if (SCEN == 0) forever #2.605 clk192 = ~clk192;
        else           forever #5.21  clk = ~clk;
    end
    always @(posedge clk192) clk <= ~clk;

    reg [31:0] cyc = 32'd0;
    always @(posedge clk) cyc <= cyc + 32'd1;

    // ---------------- the core ----------------
    reg         uart_line = 1'b1;
    wire        uart_tx_o;
    wire        spi_cs_n, spi_sclk, spi_mosi;
    reg         miso0 = 1'b0, miso1 = 1'b0;
    wire        port_ovr_en;
    wire [1:0]  port_ovr;
    reg  [1:0]  active_port = 2'd0;
    wire        qspi_sclk, qspi_cs_n, qspi_dq_oe;
    wire [3:0]  qspi_dq_out;
    wire        esp_ready_pin;
    reg         esp_ready = 1'b0;
    reg  [3:1]  sdio_d = 3'b001;                    // back channel idle high, link pin low = up
    reg  [3:1]  sdio_p = 3'b001;
    wire        buf_sclk, buf_dq_oe;
    wire [1:0]  buf_cs_n;
    wire [3:0]  buf_dq_out;
    reg  [3:0]  buf_dq_in = 4'h0;
    wire        sd_sclk, sd_mosi, sd_cs_n, sd_oe;
    reg         sd_miso = 1'b1;
    wire        sens_sclk, sens_mosi, imu_cs_n, mag_cs_n, imu_sync_o, imu_sync_oe;
    reg         imu_miso = 1'b0, mag_miso = 1'b0, imu_int1 = 1'b0, mag_int = 1'b0;
    wire        xfer_pulse;

    rev1_core #(
        .BAUD(BAUD), .BC_BAUD(BC_BAUD), .CHIP_AW(CHIP_AW), .RING_IDX_SHIFT(10),
        .RING_GUARD(512), .PSRAM_WAIT_PU(2000), .PSRAM_WAIT_RST(500),
        .SC_CLK_HZ(96_000), .SC_TAIL_CLKS(20_000), .SD_MS_HZ(960_000),
        .SD_FAST_DIV(2), .SENS_US_DIV(4)
    ) dut (
        .clk(clk), .rst_n(rst_n), .uart_rx_i(uart_line), .uart_tx_o(uart_tx_o),
        .spi_cs_n(spi_cs_n), .spi_sclk(spi_sclk), .spi_mosi(spi_mosi),
        .miso0(miso0), .miso1(miso1),
        .port_ovr_en(port_ovr_en), .port_ovr(port_ovr), .active_port(active_port),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n), .qspi_dq_out(qspi_dq_out),
        .qspi_dq_oe(qspi_dq_oe), .esp_ready(esp_ready), .sdio_d(sdio_p),
        .buf_sclk(buf_sclk), .buf_cs_n(buf_cs_n), .buf_dq_out(buf_dq_out),
        .buf_dq_oe(buf_dq_oe), .buf_dq_in(buf_dq_in),
        .sd_sclk(sd_sclk), .sd_mosi(sd_mosi), .sd_cs_n(sd_cs_n), .sd_oe(sd_oe),
        .sd_miso(sd_miso), .sd_cd_n(1'b0),
        .sens_sclk(sens_sclk), .sens_mosi(sens_mosi), .imu_cs_n(imu_cs_n),
        .mag_cs_n(mag_cs_n), .imu_miso(imu_miso), .mag_miso(mag_miso),
        .imu_int1(imu_int1), .mag_int(mag_int), .imu_sync_o(imu_sync_o),
        .imu_sync_oe(imu_sync_oe),
        .run_o(), .link_fail(), .xfer_pulse(xfer_pulse), .mode_o());

    // ---------------- pad flip-flops ----------------
    reg       p_spi_cs = 1'b1, p_spi_sclk = 1'b0, p_spi_mosi = 1'b0;
    reg       p_qcs = 1'b1, p_qsclk = 1'b0, p_qoe = 1'b0;
    reg [3:0] p_qdq = 4'h0;
    reg       p_bclk = 1'b0, p_boe = 1'b0;
    reg [1:0] p_bcs = 2'b11;
    reg [3:0] p_bdq = 4'h0;
    reg       p_sdclk = 1'b0, p_sdmosi = 1'b1, p_sdcs = 1'b1;
    reg       p_ssclk = 1'b1, p_smosi = 1'b0, p_imucs = 1'b1, p_magcs = 1'b1;
    reg       p_sync = 1'b0, p_sync_t = 1'b1;

    wire [3:0] qdq = p_qoe ? p_qdq : 4'bzzzz;       // the ESP bus
    wire [3:0] bio = p_boe ? p_bdq : 4'bzzzz;       // the PSRAM bus
    pullup (bio[0]); pullup (bio[1]); pullup (bio[2]); pullup (bio[3]);
    tri1 card_miso;
    tri0 w_imu_miso, w_mag_miso, w_imu_int, w_mag_int;
    wire e0, e1;
    reg  e0_r = 1'b0, e1_r = 1'b0;

    always @(posedge clk192) begin e0_r <= e0; e1_r <= e1; end

    always @(posedge clk) begin
        p_spi_cs <= spi_cs_n; p_spi_sclk <= spi_sclk; p_spi_mosi <= spi_mosi;
        miso0 <= e0_r; miso1 <= e1_r;
        p_qcs <= qspi_cs_n; p_qsclk <= qspi_sclk; p_qdq <= qspi_dq_out; p_qoe <= qspi_dq_oe;
        esp_ready <= esp_ready_pin;
        sdio_p <= sdio_d;
        p_bclk <= buf_sclk; p_bcs <= buf_cs_n; p_bdq <= buf_dq_out; p_boe <= buf_dq_oe;
        buf_dq_in <= bio;
        p_sdclk  <= sd_sclk;
        p_sdmosi <= sd_oe ? sd_mosi : 1'b1;         // released: the board pulls them up
        p_sdcs   <= sd_oe ? sd_cs_n : 1'b1;
        sd_miso  <= card_miso;
        p_ssclk <= sens_sclk; p_smosi <= sens_mosi; p_imucs <= imu_cs_n; p_magcs <= mag_cs_n;
        imu_miso <= w_imu_miso; mag_miso <= w_mag_miso;
        imu_int1 <= w_imu_int; mag_int <= w_mag_int;
        p_sync <= imu_sync_o; p_sync_t <= ~imu_sync_oe;
    end

    // ---------------- the devices ----------------
    localparam MEM = "fpga/upstream/rhd2164-emulator-mem/";
    rhd2164_emulator #(.MEM_A_FILE({MEM, "chip0_A.mem"}), .MEM_B_FILE({MEM, "chip0_B.mem"}))
        chip0 (.clk(clk192), .rst_n(rst_n), .cs(p_spi_cs), .sclk(p_spi_sclk),
               .mosi(p_spi_mosi), .miso(e0));
    rhd2164_emulator #(.MEM_A_FILE({MEM, "chip1_A.mem"}), .MEM_B_FILE({MEM, "chip1_B.mem"}))
        chip1 (.clk(clk192), .rst_n(rst_n), .cs(p_spi_cs), .sclk(p_spi_sclk),
               .mosi(p_spi_mosi), .miso(e1));

    psram_model #(.MEM_AW(CHIP_AW), .T_PU_NS(15000.0))
        pm0 (.ce_n(p_bcs[0]), .clk(p_bclk), .sio(bio), .other_ce_n(p_bcs[1]));
    psram_model #(.MEM_AW(CHIP_AW), .T_PU_NS(15000.0), .ID2(8'h81))
        pm1 (.ce_n(p_bcs[1]), .clk(p_bclk), .sio(bio), .other_ce_n(p_bcs[0]));

    localparam NAME = (SCEN == 0) ? "tb_rev1_core_0" : (SCEN == 1) ? "tb_rev1_core_1"
                    : (SCEN == 2) ? "tb_rev1_core_2" : (SCEN == 3) ? "tb_rev1_core_3"
                    : (SCEN == 4) ? "tb_rev1_core_4" : (SCEN == 5) ? "tb_rev1_core_5"
                    :               "tb_rev1_core_6";

    esp_hd_model #(.OUTFILE({NAME, ".xfer"}), .TCLK(10.42)) mon (
        .clk(clk), .en(rst_n), .cs_n(p_qcs), .sclk(p_qsclk), .dq(qdq),
        .ready(esp_ready_pin), .tick(dut.tick), .tick_step(32'd1), .tag(32'd0), .cyc(cyc));

    sd_card_model #(.NSECT(1024)) card (
        .cs_n(p_sdcs), .sclk(p_sdclk), .mosi(p_sdmosi), .miso(card_miso));

    icm42688_model #(.TSCALE(4.0/96.0)) imu (
        .sclk(p_ssclk), .mosi(p_smosi), .cs_n(p_imucs), .other_cs_n(p_magcs),
        .miso(w_imu_miso), .int1(w_imu_int), .sync_in(p_sync_t ? 1'bz : p_sync));
    mmc5983_model #(.TSCALE(4.0/96.0)) mag (
        .sclk(p_ssclk), .mosi(p_smosi), .cs_n(p_magcs), .other_cs_n(p_imucs),
        .miso(w_mag_miso), .int_o(w_mag_int));

    // ---------------- monitors ----------------
    reg     streamed = 1'b0;           // stream_en has been set at least once
    integer early_edges = 0, pulses = 0;
    always @(p_qcs) if (rst_n && !streamed) early_edges = early_edges + 1;
    always @(posedge clk) if (rst_n && xfer_pulse) pulses = pulses + 1;

    // CS cycles on the pin since reset, counted outside the design
    integer cs_falls = 0;
    always @(negedge p_spi_cs) if (rst_n) cs_falls = cs_falls + 1;

    // ready gaps (scenario 0)
    reg     gaps_on = 1'b0;
    integer seed = 11;
    initial forever begin
        wait (gaps_on);
        #(20_000 + ($random(seed) & 32'h3FFFF));
        if (gaps_on) mon.hold_low = 1'b1;
        #(1_000 + ($random(seed) & 32'h1FFFF));
        if (gaps_on) mon.hold_low = 1'b0;
    end

    // ---------------- event file ----------------
    integer evfd;
    reg [8*512-1:0] outdir, path;

    // when each sensor's interrupt line rose: the checker holds t_cap to it.
    // Before the set-up the IMU's line is junk and means nothing.
    always @(posedge w_imu_int) if (dut.sens_init_done === 1'b1)
        $fwrite(evfd, "INT %0d 0\n", dut.tick);
    always @(posedge w_mag_int) if (dut.sens_init_done === 1'b1)
        $fwrite(evfd, "INT %0d 1\n", dut.tick);

    // ---------------- UART ----------------
    reg [7:0] rxline [0:31];
    integer   rxn = 0;
    reg       rxdone = 1'b0;
    reg [7:0] rxbyte;
    integer   rxi;
    always begin
        @(negedge uart_tx_o);
        #(BITP * 1.5);
        for (rxi = 0; rxi < 8; rxi = rxi + 1) begin rxbyte[rxi] = uart_tx_o; #(BITP); end
        if (rxbyte == 8'h0A) rxdone = 1'b1;
        else if (rxn < 32) begin rxline[rxn] = rxbyte; rxn = rxn + 1; end
    end

    task uput(input [7:0] b);
        integer i;
        begin
            uart_line = 1'b0; #(BITP);
            for (i = 0; i < 8; i = i + 1) begin uart_line = b[i]; #(BITP); end
            uart_line = 1'b1; #(BITP);
        end
    endtask

    task uhex(input [31:0] v, input integer n);
        integer i;
        reg [3:0] d;
        for (i = n - 1; i >= 0; i = i - 1) begin
            d = v[4*i +: 4];
            uput(d < 4'd10 ? 8'h30 + d : 8'h57 + d);
        end
    endtask

    task reply;
        begin
            wait (rxdone);
            #200;
        end
    endtask

    integer write_bad = 0;

    // one write; `answered` is what the first letter of the reply was
    reg [7:0] answered;
    task wr_any(input [7:0] a, input [31:0] v);
        begin
            rxn = 0; rxdone = 1'b0;
            uput("W"); uput(" "); uhex({24'd0, a}, 2); uput(" "); uhex(v, 8); uput(8'h0A);
            reply;
            answered = rxline[0];
        end
    endtask

    task wr(input [7:0] a, input [31:0] v);
        begin
            wr_any(a, v);
            if (answered !== "o") begin
                write_bad = write_bad + 1;
                $display("  write %02h %08h refused", a, v);
            end
        end
    endtask

    reg [31:0] q;
    task rd(input [7:0] a);
        integer j;
        reg [7:0] c;
        begin
            rxn = 0; rxdone = 1'b0;
            uput("R"); uput(" "); uhex({24'd0, a}, 2); uput(8'h0A);
            reply;
            answered = rxline[0];
            q = 32'hxxxx_xxxx;
            if (rxn == 11) begin
                q = 32'd0;
                for (j = 3; j < 11; j = j + 1) begin
                    c = rxline[j];
                    q = {q[27:0], (c <= 8'h39) ? c[3:0] : c[3:0] + 4'd9};
                end
            end
        end
    endtask

    // read `a` until the bits of `mask` equal `want`
    task poll(input [7:0] a, input [31:0] mask, input [31:0] want, input integer tries);
        integer n;
        begin
            n = 0;
            rd(a);
            while ((q & mask) !== want && n < tries) begin
                #50_000;
                rd(a);
                n = n + 1;
            end
            if ((q & mask) !== want)
                $display("  register %02h stays %08h", a, q);
        end
    endtask

    // ---------------- what the bench does, with a line in the event file -----
    reg stream_on = 1'b0;

    task core_ctrl(input [31:0] v);          // register 40
        reg [31:0] done_off;
        begin
            rd(8'h4C); done_off = q;
            if (v[0]) streamed = 1'b1;
            wr(8'h40, v);
            if (v[0] != stream_on) $fwrite(evfd, "STREAM %0d %0d %08h\n", dut.tick, v[0], done_off);
            stream_on = v[0];
        end
    endtask

    task run_set(input on);
        begin
            wr(8'h00, {31'd0, on});
            $fwrite(evfd, "RUN %0d %0d\n", dut.tick, on);
        end
    endtask

    task codec_set(input on, input [15:0] key);
        begin
            wr(8'h41, {key, 15'd0, on});
            $fwrite(evfd, "CODEC %0d %0d\n", dut.tick, on);
        end
    endtask

    task hold(input low);
        begin
            mon.hold_low = low;
            $fwrite(evfd, "HOLD %0d %0d\n", dut.tick, low);
        end
    endtask

    // wait until n more EMG records have started
    task samples(input integer n);
        reg [31:0] target;
        begin
            target = dut.emg_seq + n;
            while (dut.emg_seq < target) @(posedge clk);
        end
    endtask

    // ---------------- messages from the ESP ----------------
    reg [15:0] bc_crc;
    task bput(input [7:0] b, input in_crc);
        integer i;
        begin
            if (in_crc) begin
                bc_crc = bc_crc ^ {b, 8'h00};
                for (i = 0; i < 8; i = i + 1)
                    bc_crc = bc_crc[15] ? {bc_crc[14:0], 1'b0} ^ 16'h1021 : {bc_crc[14:0], 1'b0};
            end
            sdio_d[1] = 1'b0; #(BCBITP);
            for (i = 0; i < 8; i = i + 1) begin sdio_d[1] = b[i]; #(BCBITP); end
            sdio_d[1] = 1'b1; #(BCBITP);
        end
    endtask

    reg [15:0] bc_sent;                      // the CRC of the last frame
    task msg(input [7:0] type_, input integer n, input [63:0] payload);
        integer i;
        begin
            bc_crc = 16'hFFFF;
            bput(8'hC3, 1'b0);
            bput(type_, 1'b1);
            bput(n[7:0], 1'b1);
            for (i = 0; i < n; i = i + 1) bput(payload[8*i +: 8], 1'b1);
            bc_sent = bc_crc;
            bput(bc_sent[7:0], 1'b0);
            bput(bc_sent[15:8], 1'b0);
            #2000;
        end
    endtask

    // the offset of the first record of the next transfer the ESP takes
    reg [31:0] seen_off;
    task next_xfer_off;
        integer n;
        begin
            n = mon.done_count;
            wait (mon.done_count != n);
            seen_off = {mon.seg[23], mon.seg[22], mon.seg[21], mon.seg[20]};
        end
    endtask

    // ---------------- register checks (scenario 0) ----------------
    reg ok;
    task expect_reg(input [7:0] a, input [31:0] want);
        begin
            rd(a);
            if (q !== want) begin
                ok = 1'b0;
                $display("  register %02h reads %08h, expected %08h", a, q, want);
            end
        end
    endtask

    task rw_reg(input [7:0] a, input [31:0] v);
        reg [31:0] old;
        begin
            rd(a); old = q;
            wr(a, v);
            expect_reg(a, v);
            wr(a, old);
            expect_reg(a, old);
        end
    endtask

    task check_registers;
        integer k;
        begin
            ok = 1'b1;
            expect_reg(8'h40, 32'h0000_0000); expect_reg(8'h41, 32'h0100_0000);
            expect_reg(8'h48, 32'h0000_3030); expect_reg(8'h54, 32'h0000_0605);
            expect_reg(8'h55, 32'h0007_5300); expect_reg(8'h5F, 32'h0000_0000);
            expect_reg(8'h60, 32'h0000_0800); expect_reg(8'h66, 32'h0000_0000);
            expect_reg(8'h69, 32'h0049_3E00); expect_reg(8'h70, 32'h0000_0000);
            expect_reg(8'h71, 32'h05B8_D800); expect_reg(8'h72, 32'h0000_0000);
            chk(ok, "registers: reset values");

            ok = 1'b1;
            expect_reg(8'h4A, 32'h0080_5D9D);
            expect_reg(8'h4B, 32'h0081_5D9D);
            expect_reg(8'h1E, 32'h004E_0006);
            wr(8'h54, 32'h0000_0805);
            expect_reg(8'h1E, 32'h004E_0008);
            wr(8'h54, 32'h0000_0605);
            chk(ok, "registers: identities and caps");

            ok = 1'b1;
            rw_reg(8'h41, 32'h0011_0001);
            rw_reg(8'h55, 32'h0001_2345);
            rw_reg(8'h60, 32'h0000_1000);
            rw_reg(8'h67, 32'h0000_5000);
            rw_reg(8'h73, 32'hDEAD_BEE0);
            rw_reg(8'h74, 32'h1234_5678);
            chk(ok, "registers: one of each group written");

            rd(8'h47);
            ok = answered === "e";
            wr_any(8'h46, 32'd0);
            chk(ok && answered === "e", "registers: refused");

            // served only once the set-up has run (no sensor enabled here)
            wr(8'h66, 32'h0000_0100);
            poll(8'h6B, 32'h0400_0000, 32'h0400_0000, 40);
            wr(8'h6A, 32'h0102_7500);        // read IMU register 75h
            poll(8'h6B, 32'h0800_0000, 32'd0, 20);
            chk(q[23:16] === 8'h47, "registers: sensor pass-through");

            ok = 1'b1;
            for (k = 0; k < 4; k = k + 1) begin
                active_port = k[1:0];
                sdio_d[2] = k[0];
                #500;
                rd(8'h42);
                if (q[1:0] !== k[1:0] || q[4] !== k[0]) ok = 1'b0;
            end
            active_port = 2'd0;
            sdio_d[2] = 1'b0;
            chk(ok, "registers: active port and link pin");
        end
    endtask

    task check_override;
        integer k;
        begin
            ok = 1'b1;
            for (k = 0; k < 4; k = k + 1) begin
                core_ctrl(32'h0000_0011 + 32'h20 * k);
                if (port_ovr_en !== 1'b1 || port_ovr !== k[1:0]) ok = 1'b0;
            end
            core_ctrl(32'd0);
            chk(ok && port_ovr_en === 1'b0, "registers: port override");
        end
    endtask

    // ---------------- the diagnostic list (scenario 0) ----------------
    // The list and the chip's answers are those of tb_rx_top.sv, part (e).
    function [15:0] cmd_read(input [5:0] r);
        cmd_read = {2'b11, r, 8'h00};
    endfunction

    // cycle i carries the answer to command i - 2, on both chips:
    // {module B, module A}
    task diag_answers;
        integer k;
        reg [31:0] want;
        begin
            for (k = 2; k < 6; k = k + 1) begin
                case (k)
                    2:       want = 32'h0049_0049;    // READ(40): 'I'
                    3:       want = 32'h003A_0035;    // READ(59): B 58, A 53
                    4:       want = 32'hFFA5_FFA5;    // WRITE(12): the echo
                    default: want = 32'h00A5_00A5;    // READ(12): what was written
                endcase
                wr(8'h20, k);
                expect_reg(8'h24, want);
                expect_reg(8'h25, want);
            end
        end
    endtask

    task check_diag_list;
        begin
            wr(8'h20, 32'd0);
            wr(8'h21, {16'd0, cmd_read(6'd40)});
            wr(8'h21, {16'd0, cmd_read(6'd59)});
            wr(8'h21, {16'd0, 2'b10, 6'd12, 8'hA5});  // WRITE(12, A5)
            wr(8'h21, {16'd0, cmd_read(6'd12)});
            wr(8'h21, {16'd0, cmd_read(6'd63)});
            wr(8'h21, {16'd0, cmd_read(6'd63)});
            wr(8'h22, 32'd6);
            wr(8'h23, 32'd1);
            poll(8'h23, 32'h3, 32'h2, 4);
            chk(q === 32'd2, "diag list: done, not busy, not rejected");
            ok = 1'b1;
            diag_answers;
            chk(ok, "diag list: the chips' answers");

            // entry 0 changes, so a list that ran again would show in cycle 2
            wr(8'h20, 32'd0);
            wr(8'h21, {16'd0, cmd_read(6'd41)});
        end
    endtask

    // ---------------- the headstage link check (scenario 0) ----------------
    // Registers 15 to 1D, with the emulators as the source. The expected values
    // and the reasoning are those of tb_rx_top.sv, part (e).
    reg [31:0] mid_cycles, mid_checks, mid_edges0, mid_edges1;

    task sample_link_counts;                 // while sweeps run
        begin
            rd(8'h15); mid_cycles = q;
            rd(8'h16); mid_checks = q;
            rd(8'h1C); mid_edges0 = q;
            rd(8'h1D); mid_edges1 = q;
        end
    endtask

    // once sampling has stopped, and before anything clears the counters: what
    // ran since reset is the diagnostic list of six and then whole sweeps
    task check_link;
        reg [31:0] cycles, checked, edges0, edges1;
        begin
            rd(8'h15); cycles  = q;
            rd(8'h16); checked = q;
            rd(8'h1C); edges0  = q;
            rd(8'h1D); edges1  = q;
            $display("  SPI_CYCLES %0d then %0d, LINK_CHECKS %0d then %0d, CS falls %0d",
                     mid_cycles, cycles, mid_checks, checked, cs_falls);
            chk(mid_cycles > 32'd0 && cycles > mid_cycles &&
                mid_checks > 32'd0 && checked > mid_checks,
                "link: SPI_CYCLES and LINK_CHECKS climb");
            // 35 commands a sweep, one check a sweep
            chk(cycles === cs_falls && cycles === 32'd35 * checked + 32'd6,
                "link: SPI_CYCLES counts every CS cycle");

            ok = 1'b1;
            expect_reg(8'h17, 32'd0);
            expect_reg(8'h18, 32'd0);
            chk(ok && checked > 32'd0, "link: no LINK_ERR at this phase");

            // READ(59), the A/B marker: module B 003A, module A 0035
            ok = 1'b1;
            expect_reg(8'h19, 32'h003A_0035);
            expect_reg(8'h1A, 32'h003A_0035);
            chk(ok, "link: LINK_LAST0/1 read the A/B marker");

            // bits 5:4 are the levels right now; no loopback, so bit 8 is 0
            rd(8'h1B);
            chk((q & ~32'h0000_0030) === 32'h0000_000F,
                "miso: both lines seen low and high");

            chk(mid_edges0 > 32'd0 && edges0 > mid_edges0 &&
                mid_edges1 > 32'd0 && edges1 > mid_edges1,
                "miso: MISO_EDGES0/1 climb");
        end
    endtask

    // ---------------- the scenarios ----------------
    task scen_raw;
        reg [31:0] frames, over;
        begin
            wr(8'h02, 32'd2);                // PHASE_SELECT for these pads
            check_registers;
            check_diag_list;                 // before anything samples

            wr(8'h01, 32'd6000);             // shorter than one sweep
            run_set(1'b1);
            wr(8'h23, 32'd1);                // a go while sampling
            #100_000;                        // a held list would have played
            rd(8'h23);
            chk(q === 32'd4, "diag go while running: rejected, not done");
            sample_link_counts;
            #400_000;
            run_set(1'b0);
            rd(8'h13);
            chk(q > 32'd0, "overdue: missed starts counted");
            #200_000;
            ok = 1'b1;
            expect_reg(8'h23, 32'd4);        // stopping does not start it either
            diag_answers;
            chk(ok, "diag go while running: nothing ran");
            check_link;
            wr(8'h00, 32'd2);                // CTRL bit 1
            #10_000;
            rd(8'h10); frames = q;
            rd(8'h13); over = q;
            chk(frames === 32'd0 && over === 32'd0, "cleared: FRAMES and OVERRUNS");

            check_override;

            core_ctrl(32'd1);
            wr(8'h54, 32'h0000_0305);
            wr(8'h01, 32'd12000);
            gaps_on = 1'b1;
            run_set(1'b1);
            samples(40);
            run_set(1'b0);
            gaps_on = 1'b0;
            #300_000;
        end
    endtask

    task scen_codec;
        begin
            core_ctrl(32'd1);
            wr(8'h54, 32'h0000_0205);
            wr(8'h55, 32'd96000);
            wr(8'h01, 32'd12000);
            wr(8'h03, 32'd5);
            $fwrite(evfd, "KEY 8\n");
            run_set(1'b1);
            samples(12);
            codec_set(1'b1, 16'd8);
            samples(30);
            codec_set(1'b0, 16'd8);
            samples(6);
            codec_set(1'b1, 16'd8);
            samples(12);
            run_set(1'b0);
        end
    endtask

    task scen_outage(input integer low_ns);
        begin
            core_ctrl(32'd1);
            wr(8'h03, 32'd5);
            wr(8'h54, 32'h0000_0205);
            wr(8'h01, 32'd6000);
            wr(8'h55, 32'd96000);
            wr(8'h72, 32'd50000);            // STATUS, to report the drops and the loss
            $fwrite(evfd, "PERIOD 50000\n");
            run_set(1'b1);
            #1_000_000;
            hold(1'b1);
            #(low_ns);
            hold(1'b0);
            #6_000_000;
            run_set(1'b0);
        end
    endtask

    task sensors_on(input [1:0] mask);      // bit 0 the IMU, bit 1 the magnetometer
        begin
            wr(8'h66, {30'd0, mask});
            $fwrite(evfd, "SENSOR_EN %0d %0d\n", dut.tick, mask);
        end
    endtask

    task scen_card;
        begin
            wr(8'h5F, 32'h0000_0101);        // card on, start it
            poll(8'h61, 32'h2, 32'h2, 200);
            wr(8'h70, 32'h0000_0010);        // record everything
            core_ctrl(32'd1);
            wr(8'h66, 32'h0000_0103);        // both sensors
            poll(8'h6B, 32'h0400_0000, 32'h0400_0000, 200);
            wr(8'h03, 32'd5);
            wr(8'h54, 32'h0000_0205);
            wr(8'h01, 32'd12000);
            wr(8'h55, 32'd96000);
            codec_set(1'b1, 16'd256);
            wr(8'h72, 32'd50000);
            $fwrite(evfd, "PERIOD 50000\n");
            run_set(1'b1);
            #8_000_000;
            sensors_on(2'b01);               // one sensor at a time
            #1_500_000;
            sensors_on(2'b10);
            #1_500_000;
            run_set(1'b0);
        end
    endtask

    integer cardfd;
    task dump_card;
        integer k;
        begin
            $sformat(path, "%0s/%0s.card", outdir, NAME);
            cardfd = $fopen(path, "wb");
            for (k = 0; k < 1024 * 512; k = k + 1) $fwrite(cardfd, "%c", card.store[k]);
            $fclose(cardfd);
        end
    endtask

    task scen_spill;
        reg [31:0] from_off, to_off;
        begin
            core_ctrl(32'd3);                // stream and listen
            wr(8'h5F, 32'h0000_0101);
            poll(8'h61, 32'h2, 32'h2, 200);
            wr(8'h03, 32'd5);
            wr(8'h54, 32'h0000_0205);
            // 2 kS/s: the card, at 24 MHz here, catches up within the outage
            wr(8'h01, 32'd48000);
            wr(8'h55, 32'd96000);
            wr(8'h71, 32'd48000);            // SPILL_TICKS
            wr(8'h72, 32'd100000);
            $fwrite(evfd, "PERIOD 100000\n");
            $fwrite(evfd, "SECOND 96000\n");    // ticks per wall-clock second here (SC_CLK_HZ)
            wr(8'h70, 32'h0000_0020);        // spill
            run_set(1'b1);
            #1_000_000;
            msg(8'd3, 6, {16'd0, 16'd999, 32'h6A4F_1C80});
            $fwrite(evfd, "TIME %0d %0d 999\n", dut.tick, 32'h6A4F_1C80);
            #500_000;

            // ACK and RANGE for a stretch the ESP already has
            next_xfer_off;
            next_xfer_off;                   // not the first records: offset 0 proves nothing
            next_xfer_off; from_off = seen_off;
            next_xfer_off;
            next_xfer_off; to_off = seen_off;
            msg(8'd1, 4, {32'd0, from_off});
            $fwrite(evfd, "ACK %0d %0d\n", dut.tick, from_off);
            msg(8'd2, 8, {to_off, from_off});
            $fwrite(evfd, "RANGE %0d %0d %0d\n", dut.tick, from_off, to_off);
            #1_500_000;

            hold(1'b1);
            #3_500_000;
            hold(1'b0);
            #2_000_000;
            poll(8'h61, 32'h10, 32'd0, 100);     // the session is closed
            dump_card;

            // the link message
            wr(8'h70, 32'h0000_0001);        // link from LINK messages, card off
            msg(8'd4, 1, 64'd0);
            $fwrite(evfd, "LINK %0d 0\n", dut.tick);
            #1_000_000;
            msg(8'd4, 1, 64'd1);
            $fwrite(evfd, "LINK %0d 1\n", dut.tick);
            #1_000_000;

            // pull the card in mid-session: reader B must not be left hanging
            wr(8'h70, 32'h0000_0021);
            msg(8'd4, 1, 64'd0);
            poll(8'h61, 32'h10, 32'h10, 100);
            #1_000_000;
            card.inserted = 1'b0;
            #1_000_000;
            msg(8'd4, 1, 64'd1);
            #1_000_000;
            poll(8'h49, 32'h0020_0000, 32'd0, 40);
            ok = q[21] === 1'b0;
            rd(8'h61);
            chk(ok && q[4] === 1'b0, "card pulled: reader B and the session end");
            run_set(1'b0);
        end
    endtask

    task scen_latency;
        integer phase;
        begin
            core_ctrl(32'd1);
            wr(8'h03, 32'd5);
            wr(8'h01, 32'd48000);            // 2 kS/s
            for (phase = 0; phase < 4; phase = phase + 1) begin
                wr(8'h54, (phase < 2) ? 32'h0000_0601 : 32'h0000_0605);
                codec_set(phase[0], 16'd256);
                case (phase)
                    0: $fwrite(evfd, "MARK %0d raw1\n", dut.tick);
                    1: $fwrite(evfd, "MARK %0d coded1\n", dut.tick);
                    2: $fwrite(evfd, "MARK %0d raw5\n", dut.tick);
                    default: $fwrite(evfd, "MARK %0d coded5\n", dut.tick);
                endcase
                run_set(1'b1);
                samples((phase < 2) ? 10 : 15);
                run_set(1'b0);
                #1_000_000;
            end
        end
    endtask

    // ---------------- the end of every scenario ----------------
    reg drained;
    task finish_stream;
        integer n, quiet;
        reg [31:0] last_off;
        reg idle;
        begin
            run_set(1'b0);
            wr(8'h72, 32'd0);
            wr(8'h66, 32'd0);
            mon.hold_low = 1'b0;
            quiet = 0;
            last_off = 32'hFFFF_FFFF;
            for (n = 0; n < 300 && quiet < 3; n = n + 1) begin
                #50_000;
                rd(8'h42); idle = q[5] === 1'b0;
                rd(8'h49); idle = idle && q[20] === 1'b0;
                rd(8'h4C); idle = idle && q === last_off;
                last_off = q;
                quiet = idle ? quiet + 1 : 0;
            end
            drained = quiet >= 3;
        end
    endtask

    reg [31:0] r13, r43, r56, r5d, r6e;
    task log_reg(input [7:0] a);
        begin
            rd(a);
            $fwrite(evfd, "REG %02h %08h\n", a, q);
            if (a == 8'h13) r13 = q;
            if (a == 8'h43) r43 = q;
            if (a == 8'h56) r56 = q;
            if (a == 8'h5D) r5d = q;
            if (a == 8'h6E) r6e = q;
        end
    endtask

    integer k;
    initial begin
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        $sformat(path, "%0s/%0s.ev", outdir, NAME);
        evfd = $fopen(path, "w");
        $fwrite(evfd, "SCEN %0d\n", SCEN);
        #100;
        for (k = 0; k < 1024 * 512; k = k + 1) card.store[k] = 8'h00;
        #100 rst_n = 1'b1;
        imu.armed = 1'b1; mag.armed = 1'b1;
        imu.speedup = 4; mag.speedup = 25;
        #100_000;

        $display("\n=== scenario %0d ===", SCEN);
        rd(8'h1F);
        ok = q === 32'h1C10_0003;
        poll(8'h49, 32'h2, 32'h2, 20);
        chk(ok && q === 32'h0000_F0FB, "alive: ID and ring status");

        case (SCEN)
            0: scen_raw;
            1: scen_codec;
            2: scen_outage(4_500_000);
            3: scen_outage(14_000_000);
            4: scen_card;
            5: scen_spill;
            default: scen_latency;
        endcase

        finish_stream;
        $fwrite(evfd, "SENS %0d %0d\n", imu.rq_n, mag.rq_n);
        log_reg(8'h03);
        log_reg(8'h10); log_reg(8'h11); log_reg(8'h13); log_reg(8'h14); log_reg(8'h16);
        log_reg(8'h17); log_reg(8'h18); log_reg(8'h43); log_reg(8'h44); log_reg(8'h46);
        log_reg(8'h4C); log_reg(8'h4D); log_reg(8'h4E); log_reg(8'h50); log_reg(8'h52);
        log_reg(8'h56); log_reg(8'h57); log_reg(8'h58); log_reg(8'h59); log_reg(8'h5A);
        log_reg(8'h5B); log_reg(8'h5C); log_reg(8'h5D); log_reg(8'h61); log_reg(8'h62);
        log_reg(8'h6C); log_reg(8'h6D); log_reg(8'h6E); log_reg(8'h75); log_reg(8'h76);
        log_reg(8'h7B); log_reg(8'h7C); log_reg(8'h7D); log_reg(8'h7E);
        log_reg(8'h45); log_reg(8'h6B);
        rd(8'h4C);
        $fwrite(evfd, "CARDSTOP %08h\n", q);
        core_ctrl(32'd0);
        if (SCEN == 4) begin
            poll(8'h61, 32'h10, 32'd0, 200);
            drained = drained && q[4] === 1'b0;
            // the card's figures once the session is closed
            log_reg(8'h51); log_reg(8'h62); log_reg(8'h63); log_reg(8'h64);
            dump_card;
        end
        #200_000;
        $fwrite(evfd, "END\n");
        $fclose(evfd);

        chk(early_edges == 0, "quiet: no transfer before stream_en");
        $display("    model errors: esp %0d card %0d imu %0d mag %0d psram %0d %0d",
                 mon.errors, card.errors, imu.errors, mag.errors,
                 pm0.err_total(), pm1.err_total());
        chk(mon.errors == 0 && card.errors == 0 && imu.errors == 0 && mag.errors == 0 &&
            pm0.err_total() == 0 && pm1.err_total() == 0, "models: no rule broken");
        chk(write_bad == 0, "writes: every one answered ok");
        chk(drained, "drained: the end was reached");
        chk(r13 === 32'd0 && r43 === 32'd0 && r6e === 32'd0 && r5d === 32'd0,
            "overruns: none");
        $display("    transfers: pulses %0d, XFERS_SENT %0d, model %0d",
                 pulses, r56, mon.done_count);
        chk(pulses == r56 && pulses == mon.done_count && pulses > 0, "pulses: one per transfer");
        mon.close_file;

        $display("\n=== %0d error(s) over %0d checks, %0.1f ms ===",
                 errors, checks, $realtime / 1.0e6);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("errors = %0d, checks = %0d of %0d", errors, checks, EXPECTED_CHECKS);
            $fatal(1, "checks failed");
        end
    end

    // the CRC of the bench's own frames, against a known one (LINK 0)
    initial begin : crc_self_test
        reg [15:0] c;
        integer i, j;
        reg [23:0] body_;
        body_ = 24'h00_01_04;                // type 04, length 01, state 00
        c = 16'hFFFF;
        for (j = 0; j < 3; j = j + 1) begin
            c = c ^ {body_[8*j +: 8], 8'h00};
            for (i = 0; i < 8; i = i + 1)
                c = c[15] ? {c[14:0], 1'b0} ^ 16'h1021 : {c[14:0], 1'b0};
        end
        if (c !== 16'h236D) begin $display("bench CRC wrong: %04h", c); $fatal(1, "bench CRC wrong"); end
    end

    initial begin
        #80_000_000;
        $display("TIMEOUT at %0t", $time);
        $fatal(1, "timeout");
    end

endmodule

`default_nettype wire
