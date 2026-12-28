// ============================================================================
// tb_rev1_top.sv -- the Rev1 board top, from the pins.
// ----------------------------------------------------------------------------
// hdemg_rev1_top runs whole, with unisim_stubs.sv for the vendor cells. One
// pair of emulated RHD2164s is "plugged into" port `chip_port`; the MISO pairs
// of the other three ports carry the complement of the real data, so listening
// to the wrong port cannot pass. The ESP is qspi_hd_monitor. Every shared pin
// has a weak pull: a pin that follows it both ways is released, one that reads
// 0 against a pull-up is driven. PSRAM, sensor and card models sit on the pins
// and are switched in after the idle-pin checks, which need the pins undriven.
// Streaming is enabled with XFER_TIMEOUT 0, so every transfer is 5 records.
//
//  (a) idle pins at time 0, in reset and after it; reset waits for MMCM lock;
//      every input pad reaches its core net
//  (b) ID and SPI_DIV registers over the UART; nothing is sent before
//      streaming is enabled; both PSRAM chips answer
//  (c) each of the four ports: data, link check, the other three idle
//  (d) switch: two on, none on, moved while sampling
//  (e) ESP data lines, esp_ready, QSPI clock; the other pads of the core:
//      sensors, back channel, card (pins, then a start-up), imu_sync, port
//      override
//  (f) lamps
//  (g) the reset button during a transfer and a sweep; it stops the clock
//  (h) the always-on monitors
//  (i) a second board with WITH_EMU = 1
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_top;

    localparam int EXPECTED_CHECKS = 89;

    localparam int N_CH        = 128;
    localparam int FPD         = 5;
    localparam int HDR_BYTES   = 24;                        // record version 3
    localparam int FRAME_BYTES = HDR_BYTES + N_CH * 2 + 4;  // 284, with the CRC
    localparam int DATA_BYTES  = FPD * FRAME_BYTES;         // 1420
    localparam int MEM_SAMPLES = 256;
    localparam int MEM_DEPTH   = MEM_SAMPLES * 32;

    localparam int  BAUD    = 6_000_000;
    localparam real BITP    = 1.0e9 / BAUD;
    localparam int  LED_SEC = 96_000;                        // one "second" is 1 ms
    localparam real T96     = 10.416;                        // the stub's period
    localparam real WIRE_NS = 2.0;
    localparam int  EMU_PHASE = 1;     // on-chip emulator: +scan shows 1 and 2 clean

    integer checks = 0;
    integer errors = 0;

    task automatic chk(input bit cond, input string name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %s", name);
            else begin errors = errors + 1; $display("  FAIL  %s  at %0t", name, $time); end
        end
    endtask

    function automatic integer zeros4(input [3:0] v);
        zeros4 = (v[0] === 1'b0) + (v[1] === 1'b0) + (v[2] === 1'b0) + (v[3] === 1'b0);
    endfunction

    // ---------------- the board ----------------
    reg clk_100m = 1'b0;  always #5.0 clk_100m = ~clk_100m;
    reg clk192   = 1'b0;  always #2.6 clk192 = ~clk192;       // the chips' clock

    reg        rst_btn  = 1'b1;
    reg  [3:0] conn_sel = 4'h1;
    reg        esp_ready = 1'b0;
    reg  [3:1] sdio_d   = 3'b000;
    reg        sd_cd_n  = 1'b1, imu_miso = 1'b0, mag_miso = 1'b0;
    reg        imu_int1 = 1'b0, mag_int = 1'b0;
    reg        uart_line = 1'b1;
    reg        sel_emu  = 1'b0;            // step (i): talk to the second board

    // The board between the FPGA's pins (d_...) and the cable (w_...): some
    // pairs have plus and minus crossed. Swapped here as wires, as on the board.
`include "afe_polarity.svh"
    wire [3:0]  d_csn_p, d_csn_n, d_sclk_p, d_sclk_n, d_mosi_p, d_mosi_n;
    wire [3:0]  d_miso1_p, d_miso1_n, d_miso2_p, d_miso2_n;

    // As the headstage cable has them (w_...): z where the driver is off. The
    // checks below read an open line as idle, so "idle" means "nothing moves"
    // whether the port is driven or off; port_on and port_off tell the two apart.
    wire [3:0]  w_csn_p, w_csn_n, w_sclk_p, w_sclk_n, w_mosi_p, w_mosi_n;
    wire [3:0]  csn_p, csn_n, sclk_p, sclk_n, mosi_p, mosi_n;
    wire [3:0]  miso1_p, miso2_p;
    wire [3:0]  port_on, port_off;           // all six lines driven / all six open
    for (genvar k = 0; k < 4; k++) begin : g_board
        assign {w_csn_p[k],  w_csn_n[k]}  = AFE_INV_CSN[k]  ? {d_csn_n[k],  d_csn_p[k]}  : {d_csn_p[k],  d_csn_n[k]};
        assign {w_sclk_p[k], w_sclk_n[k]} = AFE_INV_SCLK[k] ? {d_sclk_n[k], d_sclk_p[k]} : {d_sclk_p[k], d_sclk_n[k]};
        assign {w_mosi_p[k], w_mosi_n[k]} = AFE_INV_MOSI[k] ? {d_mosi_n[k], d_mosi_p[k]} : {d_mosi_p[k], d_mosi_n[k]};
        assign {d_miso1_p[k], d_miso1_n[k]} = AFE_INV_MISO1[k] ? {~miso1_p[k], miso1_p[k]} : {miso1_p[k], ~miso1_p[k]};
        assign {d_miso2_p[k], d_miso2_n[k]} = AFE_INV_MISO2[k] ? {~miso2_p[k], miso2_p[k]} : {miso2_p[k], ~miso2_p[k]};
    end
    for (genvar k = 0; k < 4; k++) begin : g_line
        wire [5:0] w = {w_csn_p[k], w_csn_n[k], w_sclk_p[k], w_sclk_n[k], w_mosi_p[k], w_mosi_n[k]};
        assign csn_p[k]  = w_csn_p[k]  === 1'bz ? 1'b1 : w_csn_p[k];
        assign csn_n[k]  = w_csn_n[k]  === 1'bz ? 1'b0 : w_csn_n[k];
        assign sclk_p[k] = w_sclk_p[k] === 1'bz ? 1'b0 : w_sclk_p[k];
        assign sclk_n[k] = w_sclk_n[k] === 1'bz ? 1'b1 : w_sclk_n[k];
        assign mosi_p[k] = w_mosi_p[k] === 1'bz ? 1'b0 : w_mosi_p[k];
        assign mosi_n[k] = w_mosi_n[k] === 1'bz ? 1'b1 : w_mosi_n[k];
        assign port_off[k] = w === 6'bzzzzzz;
        assign port_on[k]  = (^w) !== 1'bx;
    end
    wire        qspi_sclk, qspi_cs_n;
    wire [3:0]  qspi_dq, buf_io, sd_dat;
    wire        buf_clk, sd_clk, sd_cmd, imu_sync;
    wire [1:0]  buf_cs_n;
    wire        sens_sclk, sens_mosi, imu_cs_n, mag_cs_n, uart_tx;
    wire [2:0]  led;
    wire [25:0] gpio;

    reg  mem_on = 1'b0, sens_on = 1'b0;           // the models on the pins, below
    wire s_imu_miso, s_mag_miso, s_imu_int, s_mag_int;

    hdemg_rev1_top #(.BAUD(BAUD), .LED_SEC(LED_SEC)) dut (
        .clk_100m(clk_100m), .rst_btn(rst_btn),
        .afe_csn_p(d_csn_p), .afe_csn_n(d_csn_n),
        .afe_sclk_p(d_sclk_p), .afe_sclk_n(d_sclk_n),
        .afe_mosi_p(d_mosi_p), .afe_mosi_n(d_mosi_n),
        .afe_miso1_p(d_miso1_p), .afe_miso1_n(d_miso1_n),
        .afe_miso2_p(d_miso2_p), .afe_miso2_n(d_miso2_n),
        .conn_sel(conn_sel),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n), .qspi_dq(qspi_dq),
        .esp_ready(esp_ready), .sdio_d(sdio_d),
        .buf_clk(buf_clk), .buf_cs_n(buf_cs_n), .buf_io(buf_io),
        .sd_clk(sd_clk), .sd_cmd(sd_cmd), .sd_dat(sd_dat), .sd_cd_n(sd_cd_n),
        .sens_sclk(sens_sclk), .sens_mosi(sens_mosi),
        .imu_cs_n(imu_cs_n), .mag_cs_n(mag_cs_n),
        .imu_miso(sens_on ? s_imu_miso : imu_miso),
        .mag_miso(sens_on ? s_mag_miso : mag_miso),
        .imu_int1(imu_int1), .mag_int(mag_int), .imu_sync(imu_sync),
        .uart_rx(sel_emu ? 1'b1 : uart_line), .uart_tx(uart_tx),
        .led(led), .gpio(gpio));

    // Outputs the stub does not need at full speed.
    defparam dut.u_mmcm.CLKOUT2_DIVIDE = 128;
    defparam dut.u_mmcm.CLKOUT3_DIVIDE = 128;
    defparam dut.u_mmcm.CLKOUT4_DIVIDE = 128;
    defparam dut.u_mmcm.CLKOUT5_DIVIDE = 128;
    defparam dut.u_mmcm.CLKOUT6_DIVIDE = 128;

    // ---------------- outside drivers for the input-pad walk ----------------
    reg       drv = 1'b0;
    reg [3:0] drv_buf = 4'h0, drv_sd = 4'h0;
    reg       drv_cmd = 1'b0;
    assign buf_io = drv ? drv_buf : 4'bzzzz;
    assign sd_dat = drv ? drv_sd  : 4'bzzzz;
    assign sd_cmd = drv ? drv_cmd : 1'bz;

    // ---------------- devices on the pins ----------------
    // Off during (a): an attached model would drive pins that must be released.
    psram_model #(.ADDR_ALIAS(1'b1)) pm0 (
        .ce_n(mem_on ? buf_cs_n[0] : 1'b1), .clk(mem_on ? buf_clk : 1'b0), .sio(buf_io),
        .other_ce_n(mem_on ? buf_cs_n[1] : 1'b1));
    psram_model #(.ADDR_ALIAS(1'b1), .ID2(8'h81)) pm1 (
        .ce_n(mem_on ? buf_cs_n[1] : 1'b1), .clk(mem_on ? buf_clk : 1'b0), .sio(buf_io),
        .other_ce_n(mem_on ? buf_cs_n[0] : 1'b1));

    wire s_sclk  = sens_on ? sens_sclk : 1'b1;
    wire s_mosi  = sens_on ? sens_mosi : 1'b0;
    wire s_imucs = sens_on ? imu_cs_n : 1'b1;
    wire s_magcs = sens_on ? mag_cs_n : 1'b1;
    icm42688_model imu_chip (
        .sclk(s_sclk), .mosi(s_mosi), .cs_n(s_imucs), .other_cs_n(s_magcs),
        .miso(s_imu_miso), .int1(s_imu_int),
        // what the pad drives, without the bench's weak pull
        .sync_in(dut.pad_imu_sync_t ? 1'bz : dut.pad_imu_sync));
    mmc5983_model mag_chip (
        .sclk(s_sclk), .mosi(s_mosi), .cs_n(s_magcs), .other_cs_n(s_imucs),
        .miso(s_mag_miso), .int_o(s_mag_int));

    // The card, on the pins of the SPI mode: sd_clk, sd_cmd (data in),
    // sd_dat[0] (data out), sd_dat[3] (chip select).
    reg  card_on = 1'b0;
    wire card_miso;
    assign sd_dat[0] = card_on ? card_miso : 1'bz;
    sd_card_model #(.NSECT(1)) card (
        .cs_n(card_on ? sd_dat[3] : 1'b1), .sclk(card_on ? sd_clk : 1'b0),
        .mosi(card_on ? sd_cmd : 1'b1), .miso(card_miso));

    // The stub rounds half a period of the 96 MHz clock to 5.208 ns, which
    // puts the card's start-up clock 0.16 ns under the 2,500 ns that the card
    // model (rightly) insists on. 5.209 ns is 95.99 MHz, inside every other
    // tolerance here.
    defparam dut.u_mmcm.CLKOUT0_DIVIDE_F = 10.002;

    // ---------------- pulls on the shared pins ----------------
    reg pull = 1'b1;
    assign (weak1, weak0) qspi_dq = {4{pull}}, buf_io = {4{pull}},
                          sd_dat = {4{pull}}, gpio = {26{pull}};
    assign (weak1, weak0) sd_cmd = pull, imu_sync = pull;

    // ---------------- the headstage ----------------
    integer chip_port = 0;
    reg     emu_rst_n = 1'b0;
    wire    e_cs, e_sclk, e_mosi, e_miso0, e_miso1;
    reg     e_miso0_r = 1'b0, e_miso1_r = 1'b0;
    wire    w_miso0, w_miso1;

    assign #(WIRE_NS) e_cs   = csn_p[chip_port];
    assign #(WIRE_NS) e_sclk = sclk_p[chip_port];
    assign #(WIRE_NS) e_mosi = mosi_p[chip_port];
    assign #(WIRE_NS) w_miso0 = e_miso0_r;
    assign #(WIRE_NS) w_miso1 = e_miso1_r;

    always @(posedge clk192) begin
        e_miso0_r <= e_miso0;
        e_miso1_r <= e_miso1;
    end

    rhd2164_emulator #(
        .MEM_A_FILE("fpga/upstream/rhd2164-emulator-mem/chip0_A.mem"),
        .MEM_B_FILE("fpga/upstream/rhd2164-emulator-mem/chip0_B.mem")
    ) u_chip0 (.clk(clk192), .rst_n(emu_rst_n),
               .cs(e_cs), .sclk(e_sclk), .mosi(e_mosi), .miso(e_miso0));

    rhd2164_emulator #(
        .MEM_A_FILE("fpga/upstream/rhd2164-emulator-mem/chip1_A.mem"),
        .MEM_B_FILE("fpga/upstream/rhd2164-emulator-mem/chip1_B.mem")
    ) u_chip1 (.clk(clk192), .rst_n(emu_rst_n),
               .cs(e_cs), .sclk(e_sclk), .mosi(e_mosi), .miso(e_miso1));

    for (genvar k = 0; k < 4; k++) begin : g_miso
        assign miso1_p[k] = (chip_port == k) ? w_miso0 : ~w_miso0;
        assign miso2_p[k] = (chip_port == k) ? w_miso1 : ~w_miso1;
    end

    // ---------------- the ESP ----------------
    reg mon_en = 1'b0;
    qspi_hd_monitor #(.EXP_BYTES(DATA_BYTES)) mon (
        .en(mon_en), .cs_n(qspi_cs_n), .sclk(qspi_sclk), .dq(qspi_dq));

    // ---------------- the second board (WITH_EMU = 1) ----------------
    reg         rst_btn_e = 1'b1;
    wire [3:0]  ecsn_p, ecsn_n, esclk_p, esclk_n, emosi_p, emosi_n;
    wire        eqspi_sclk, eqspi_cs_n, euart_tx;
    wire [3:0]  eqspi_dq;
    wire [2:0]  eled;

    hdemg_rev1_top #(
        .BAUD(BAUD), .LED_SEC(LED_SEC), .WITH_EMU(1'b1),
        .MEM_C0A("fpga/upstream/rhd2164-emulator-mem/chip0_A.mem"),
        .MEM_C0B("fpga/upstream/rhd2164-emulator-mem/chip0_B.mem"),
        .MEM_C1A("fpga/upstream/rhd2164-emulator-mem/chip1_A.mem"),
        .MEM_C1B("fpga/upstream/rhd2164-emulator-mem/chip1_B.mem")
    ) dut_e (
        .clk_100m(clk_100m), .rst_btn(rst_btn_e),
        .afe_csn_p(ecsn_p), .afe_csn_n(ecsn_n),
        .afe_sclk_p(esclk_p), .afe_sclk_n(esclk_n),
        .afe_mosi_p(emosi_p), .afe_mosi_n(emosi_n),
        .afe_miso1_p(4'h0), .afe_miso1_n(4'hF),
        .afe_miso2_p(4'h0), .afe_miso2_n(4'hF),
        .conn_sel(4'h0),
        .qspi_sclk(eqspi_sclk), .qspi_cs_n(eqspi_cs_n), .qspi_dq(eqspi_dq),
        .esp_ready(1'b1), .sdio_d(3'b000),
        .buf_clk(), .buf_cs_n(), .buf_io(),
        .sd_clk(), .sd_cmd(), .sd_dat(), .sd_cd_n(1'b1),
        .sens_sclk(), .sens_mosi(), .imu_cs_n(), .mag_cs_n(),
        .imu_miso(1'b0), .mag_miso(1'b0), .imu_int1(1'b0), .mag_int(1'b0),
        .imu_sync(),
        .uart_rx(sel_emu ? uart_line : 1'b1), .uart_tx(euart_tx),
        .led(eled), .gpio());

    defparam dut_e.u_mmcm.CLKOUT2_DIVIDE = 128;
    defparam dut_e.u_mmcm.CLKOUT3_DIVIDE = 128;
    defparam dut_e.u_mmcm.CLKOUT4_DIVIDE = 128;
    defparam dut_e.u_mmcm.CLKOUT5_DIVIDE = 128;
    defparam dut_e.u_mmcm.CLKOUT6_DIVIDE = 128;

    reg mon_e_en = 1'b0;
    qspi_hd_monitor #(.EXP_BYTES(DATA_BYTES)) mon_e (
        .en(mon_e_en), .cs_n(eqspi_cs_n), .sclk(eqspi_sclk), .dq(eqspi_dq));

    // ---------------- edge counters ----------------
    integer cs_falls [0:3];
    integer line_edges [0:3];                // any change on csn, sclk or mosi
    integer qcs_edges = 0, qsclk_edges = 0;
    integer emu_port_edges = 0;

    for (genvar k = 0; k < 4; k++) begin : g_count
        initial begin cs_falls[k] = 0; line_edges[k] = 0; end
        always @(negedge csn_p[k]) cs_falls[k] = cs_falls[k] + 1;
        always @(csn_p[k] or sclk_p[k] or mosi_p[k]) line_edges[k] = line_edges[k] + 1;
    end
    always @(qspi_cs_n) qcs_edges = qcs_edges + 1;
    always @(qspi_sclk) qsclk_edges = qsclk_edges + 1;
    always @(ecsn_p or esclk_p or emosi_p) emu_port_edges = emu_port_edges + 1;

    // ---------------- drivers going on and off ----------------
    integer lead_bad = 0, cut_bad = 0, ons_seen = 0;
    for (genvar k = 0; k < 4; k++) begin : g_drv
        real t_on = 0.0;
        reg  last = 1'b1;                    // chip select when last driven
        always @(posedge port_on[k]) begin t_on = $realtime; ons_seen = ons_seen + 1; end
        // at least one clock of idle before the first command
        always @(negedge csn_p[k]) if ($realtime - t_on < 10.4) lead_bad = lead_bad + 1;
        always @(w_csn_p[k]) if (w_csn_p[k] === 1'bz) begin
            if (last !== 1'b1) cut_bad = cut_bad + 1;
        end else last = w_csn_p[k];
    end

    // ---------------- always-on monitors (off while the button is held) ----
    integer multi_bad = 0, pair_bad = 0, cmd_bad = 0, width_bad = 0;
    integer before_bad = 0, gap_bad = 0, cmds_seen = 0;

    always @(csn_p) if (mon_en && zeros4(csn_p) > 1) multi_bad = multi_bad + 1;

    always @(csn_p or csn_n or sclk_p or sclk_n or mosi_p or mosi_n) begin
        #1;
        if (mon_en && (csn_n !== ~csn_p || sclk_n !== ~sclk_p || mosi_n !== ~mosi_p))
            pair_bad = pair_bad + 1;
    end

    for (genvar k = 0; k < 4; k++) begin : g_cmd
        integer rises = 0;
        real    t_fall = 0.0;
        bit     open = 1'b0;
        always @(negedge csn_p[k]) if (mon_en) begin
            rises = 0; t_fall = $realtime; open = 1'b1;
        end
        always @(posedge sclk_p[k]) rises = rises + 1;
        always @(posedge csn_p[k]) begin
            if (mon_en && open) begin
                cmds_seen = cmds_seen + 1;
                if (rises != 16) cmd_bad = cmd_bad + 1;
                if ($realtime - t_fall < 2749.0 || $realtime - t_fall > 2751.0)
                    width_bad = width_bad + 1;
            end
            open = 1'b0;
        end
        always @(negedge mon_en) open = 1'b0;
    end

    wire [3:0] #15 dq_late = qspi_dq;

    always @(negedge qspi_cs_n) if (mon_en && dq_late !== 4'h0) before_bad = before_bad + 1;

    // Only after the FIRST chip-select pulse of a transfer: after the second,
    // link_tx releases the lines at once if the ESP is not ready (DESIGN 5.4).
    reg gap_next = 1'b0;                     // 1: the next rise ends a second pulse
    always @(negedge mon_en) gap_next = 1'b0;
    always @(posedge qspi_cs_n) if (mon_en) begin
        gap_next = ~gap_next;
        if (gap_next) begin
            #40;
            if (mon_en && qspi_dq !== 4'h0) gap_bad = gap_bad + 1;
        end
    end

    // The logic may leave reset only with the MMCM locked.
    integer unlocked_run = 0;
    always @(posedge dut.clk96)
        if (dut.mmcm_locked !== 1'b1 && dut.rst_n !== 1'b0)
            unlocked_run = unlocked_run + 1;

    integer clk96_edges = 0;
    always @(dut.clk96) clk96_edges = clk96_edges + 1;

    // QSPI clock period inside a transaction.
    real t_rise = -1.0, sclk_min = 1.0e9, sclk_max = 0.0;
    always @(negedge qspi_cs_n) t_rise = -1.0;
    always @(posedge qspi_sclk) if (mon_en && !qspi_cs_n) begin
        if (t_rise >= 0.0) begin
            if ($realtime - t_rise < sclk_min) sclk_min = $realtime - t_rise;
            if ($realtime - t_rise > sclk_max) sclk_max = $realtime - t_rise;
        end
        t_rise = $realtime;
    end

    // Lamp edges.
    integer led0_edges = 0, led2_rises = 0, led2_falls = 0;
    real    led0_t = 0.0, led0_per = 0.0, led1_t = 0.0, led1_per = 0.0;
    real    qcs_up_t = 0.0, led2_tail = 0.0;      // last chip select to lamp out
    real    tail_min = 1.0e9, tail_max = 0.0;
    always @(posedge qspi_cs_n) qcs_up_t = $realtime;
    always @(negedge led[2]) if (mon_en) begin
        led2_tail = $realtime - qcs_up_t;
        if (led2_tail < tail_min) tail_min = led2_tail;
        if (led2_tail > tail_max) tail_max = led2_tail;
    end
    always @(led[0]) led0_edges = led0_edges + 1;
    always @(posedge led[0]) begin led0_per = $realtime - led0_t; led0_t = $realtime; end
    always @(posedge led[1]) begin led1_per = $realtime - led1_t; led1_t = $realtime; end
    always @(posedge led[2]) led2_rises = led2_rises + 1;
    always @(negedge led[2]) led2_falls = led2_falls + 1;

    // ---------------- datagrams ----------------
    function automatic integer dg_count(input bit emu);
        dg_count = emu ? mon_e.dg_seen : mon.dg_seen;
    endfunction

    task automatic wait_dgram(output bit ok);
        integer start, guard;
        begin
            start = dg_count(sel_emu);
            ok = 1'b0;
            for (guard = 0; guard < 20000 && !ok; guard = guard + 1) begin
                #100;
                if (dg_count(sel_emu) != start) ok = 1'b1;
            end
            if (!ok) $display("    no datagram within 2 ms");
        end
    endtask

    function automatic [7:0] gbyte(input integer off);
        gbyte = sel_emu ? mon_e.dgcopy[off] : mon.dgcopy[off];
    endfunction

    function automatic [15:0] g16(input integer off);
        g16 = {gbyte(off+1), gbyte(off)};
    endfunction

    // ---------------- UART ----------------
    wire uart_out = sel_emu ? euart_tx : uart_tx;

    task automatic uart_put(input [7:0] b);
        integer i;
        begin
            uart_line = 1'b0; #(BITP);
            for (i = 0; i < 8; i = i + 1) begin uart_line = b[i]; #(BITP); end
            uart_line = 1'b1; #(BITP);
        end
    endtask

    task automatic uart_puts(input string s);
        integer i;
        for (i = 0; i < s.len(); i = i + 1) uart_put(s[i]);
    endtask

    task automatic uart_getline(output string s);
        logic [7:0] b;
        logic       fin;
        integer     i;
        begin
            s = ""; fin = 1'b0;
            while (!fin) begin
                @(negedge uart_out);
                #(BITP * 1.5);
                for (i = 0; i < 8; i = i + 1) begin b[i] = uart_out; #(BITP); end
                if (b == 8'h0A) fin = 1'b1;
                else s = {s, string'(b)};
            end
        end
    endtask

    string reply;

    task automatic cmd(input string c);
        fork
            uart_puts(c);
            uart_getline(reply);
        join
    endtask

    task automatic cmd_ok(input string c);
        begin
            cmd(c);
            if (reply != "ok") begin
                errors = errors + 1;
                $display("  FAIL  [%s] -- board replied [%s]", c, reply);
            end
        end
    endtask

    function automatic [31:0] hex32(input string s, input integer from);
        integer i;
        logic [7:0] c;
        begin
            hex32 = 32'd0;
            for (i = from; i < s.len(); i = i + 1) begin
                c = s[i];
                if (c >= "0" && c <= "9")      hex32 = (hex32 << 4) | (c - "0");
                else if (c >= "a" && c <= "f") hex32 = (hex32 << 4) | (c - 8'h57);
            end
        end
    endfunction

    task automatic reg_rd(input string addr, output [31:0] v);
        begin
            cmd({"R ", addr, "\n"});
            v = (reply.len() == 11) ? hex32(reply, 3) : 32'hxxxx_xxxx;
        end
    endtask

    // ---------------- golden data ----------------
    reg [15:0] m0a [0:MEM_DEPTH-1];
    reg [15:0] m0b [0:MEM_DEPTH-1];
    reg [15:0] m1a [0:MEM_DEPTH-1];
    reg [15:0] m1b [0:MEM_DEPTH-1];

    function automatic [15:0] mem_at(input integer c, input integer sptr);
        integer a;
        begin
            a = sptr * 32 + (c % 32);
            if      (c < 32)  mem_at = m0a[a];
            else if (c < 64)  mem_at = m0b[a];
            else if (c < 96)  mem_at = m1a[a];
            else              mem_at = m1b[a];
        end
    endfunction

    // The playback offset at which all 128 channels of frame f agree, or -1.
    task automatic frame_offset(input integer f, output integer off);
        integer o, c, p;
        bit     all;
        begin
            o   = f * FRAME_BYTES;
            off = -1;
            for (p = 0; p < MEM_SAMPLES && off < 0; p = p + 1) begin
                if (g16(o + HDR_BYTES) === m0a[p*32]) begin
                    all = 1'b1;
                    for (c = 0; c < N_CH; c = c + 1)
                        if (g16(o + HDR_BYTES + 2*c) !== mem_at(c, p)) all = 1'b0;
                    if (all) off = p;
                end
            end
        end
    endtask

    // Start sampling, drop the first datagram, check `n` more, stop, drain.
    integer r_frames_bad, r_data_bad, r_step_bad, r_missing;

    task automatic run_and_check(input integer n);
        integer d, f, off, first;
        bit     ok;
        begin
            r_frames_bad = 0; r_data_bad = 0; r_step_bad = 0; r_missing = 0;
            first = -1;
            cmd_ok("W 00 00000001\n");
            wait_dgram(ok);                  // may hold frames from the last port
            if (!ok) r_missing = r_missing + 1;
            for (d = 0; d < n; d = d + 1) begin
                wait_dgram(ok);
                if (!ok) r_missing = r_missing + 1;
                for (f = 0; f < FPD; f = f + 1) begin
                    if (g16(f*FRAME_BYTES) !== 16'hA55A ||
                        g16(f*FRAME_BYTES + 16) !== 16'd128)
                        r_frames_bad = r_frames_bad + 1;
                    frame_offset(f, off);
                    if (off < 0) r_data_bad = r_data_bad + 1;
                    else if (first < 0) first = (off - (d*FPD + f) + MEM_SAMPLES) % MEM_SAMPLES;
                    else if (off != (first + d*FPD + f) % MEM_SAMPLES)
                        r_step_bad = r_step_bad + 1;
                end
            end
            cmd_ok("W 00 00000000\n");
            #1_000_000;
        end
    endtask

    // ---------------- idle pins ----------------
    function automatic bit follows(input bit dummy);
        follows = qspi_dq === {4{pull}} && buf_io === {4{pull}} &&
                  sd_cmd === pull && sd_dat === {4{pull}} && gpio === {26{pull}} &&
                  imu_sync === pull;                     // released, DESIGN 6
    endfunction

    task automatic check_idle(output bit ok);
        integer i;
        begin
            ok = csn_p === 4'hF && csn_n === 4'h0 &&
                 sclk_p === 4'h0 && sclk_n === 4'hF &&
                 mosi_p === 4'h0 && mosi_n === 4'hF &&
                 qspi_cs_n === 1'b1 && qspi_sclk === 1'b0 &&
                 buf_clk === 1'b0 && buf_cs_n === 2'b11 && sd_clk === 1'b0 &&
                 sens_sclk === 1'b1 && sens_mosi === 1'b0 &&
                 imu_cs_n === 1'b1 && mag_cs_n === 1'b1 && uart_tx === 1'b1;
            for (i = 0; i < 2; i = i + 1) begin
                pull = i[0];
                #2;
                ok = ok && follows(0);
            end
            pull = 1'b1;
            #2;
        end
    endtask

    // The input pads that are not part of another check, against the ports of
    // the core itself (the card's three spare inputs have only their nets).
    wire [17:0] core_pins = {dut.u_core.sdio_d, dut.u_core.sd_cd_n, dut.u_core.imu_miso,
                             dut.u_core.mag_miso, dut.u_core.imu_int1, dut.u_core.mag_int,
                             dut.u_core.buf_dq_in,
                             dut.core_sd_dat_in[3:1], dut.u_core.sd_miso,
                             dut.core_sd_cmd_in, dut.u_core.esp_ready};

    task automatic walk_inputs(output bit ok);
        integer k, inv;
        reg [17:0] pat;
        begin
            ok = 1'b1;
            drv = 1'b1;
            for (inv = 0; inv < 2; inv = inv + 1)
                for (k = 0; k < 18; k = k + 1) begin
                    pat = (18'd1 << k) ^ {18{inv[0]}};
                    {sdio_d, sd_cd_n, imu_miso, mag_miso, imu_int1, mag_int,
                     drv_buf, drv_sd, drv_cmd, esp_ready} = pat;
                    #50;
                    if (core_pins !== pat) begin
                        ok = 1'b0;
                        $display("    input walk: pins %05h, core %05h", pat, core_pins);
                    end
                end
            drv = 1'b0;
            {sdio_d, sd_cd_n, imu_miso, mag_miso, imu_int1, mag_int, esp_ready} =
                {3'b000, 1'b1, 4'b0000, 1'b0};
            #50;
        end
    endtask

    function automatic bit released(input bit dummy);
        released = qspi_dq === {4{pull}};
    endfunction

    task automatic check_released(output bit ok);
        begin
            pull = 1'b0; #2; ok = released(0);
            pull = 1'b1; #2; ok = ok && released(0);
        end
    endtask

    // ---------------- pieces of the new checks ----------------
    // one back-channel byte at 115,200 baud
    task automatic bc_put(input [7:0] b);
        integer k;
        begin
            sdio_d[1] = 1'b0; #8680.6;
            for (k = 0; k < 8; k = k + 1) begin sdio_d[1] = b[k]; #8680.6; end
            sdio_d[1] = 1'b1; #8680.6;
        end
    endtask

    // one register of one sensor through the pass-through; the byte read is
    // in sens_status[23:16]
    reg [31:0] sens_status;
    reg [7:0]  who_imu, who_mag;
    task automatic pass_read(input [31:0] word);
        integer k;
        begin
            cmd_ok($sformatf("W 6A %08h\n", word));
            sens_status = 32'h0800_0000;
            for (k = 0; k < 20 && sens_status[27] !== 1'b0; k = k + 1) reg_rd("6B", sens_status);
        end
    endtask

    // the card pins: released both ways, or driven with chip select high
    task automatic card_pins(input bit on, output bit ok);
        integer k;
        reg     first;
        begin
            ok = 1'b1;
            for (k = 0; k < 2; k = k + 1) begin
                pull = k[0];
                #100;
                if (k == 0) first = sd_cmd;
                // driven: the pull makes no difference
                if (on) ok = ok && sd_dat[3] === 1'b1 && sd_cmd === first && first !== 1'bz;
                else    ok = ok && sd_dat[3] === pull && sd_cmd === pull;
                ok = ok && sd_dat[2:0] === {3{pull}};
            end
            pull = 1'b1;
            #100;
        end
    endtask

    // ---------------- the run ----------------
    integer i, p, q, n, f, off, first, base_falls, base_qcs, base_qsclk;
    integer base_edges [0:3];
    integer base_cs [0:3];
    integer moves_low, ports_used, dg0, rises0, falls0, edges0;
    integer lo_seen;
    bit     ok, ok2, others_ok;
    reg [31:0] v, v2, v3, v4;
    string s;

    task automatic note_ports;
        integer k;
        for (k = 0; k < 4; k = k + 1) begin
            base_edges[k] = line_edges[k];
            base_cs[k]    = cs_falls[k];
        end
    endtask

    // No edge at all on the ports other than `sel`, and they sit at idle.
    function automatic bit others_idle(input integer sel);
        integer k;
        begin
            others_idle = 1'b1;
            for (k = 0; k < 4; k = k + 1)
                if (k != sel &&
                    (line_edges[k] != base_edges[k] || csn_p[k] !== 1'b1 ||
                     sclk_p[k] !== 1'b0 || mosi_p[k] !== 1'b0))
                    others_idle = 1'b0;
        end
    endfunction

    initial begin
        $readmemh("fpga/upstream/rhd2164-emulator-mem/chip0_A.mem", m0a);
        $readmemh("fpga/upstream/rhd2164-emulator-mem/chip0_B.mem", m0b);
        $readmemh("fpga/upstream/rhd2164-emulator-mem/chip1_A.mem", m1a);
        $readmemh("fpga/upstream/rhd2164-emulator-mem/chip1_B.mem", m1b);

        // ============================================================
        $display("\n=== (a) reset and idle ===");
        #1 check_idle(ok);
        chk(ok, "idle at time 0");
        #500 check_idle(ok);
        chk(ok, "idle in reset");
        chk(port_on === 4'hF, "in reset all four ports are driven");
        chk(led === 3'b000, "lamps dark in reset");
        // Released early: the MMCM locks 1000 ns later, and until then only
        // the lock holds reset.
        rst_btn = 1'b0;
        #500;
        chk(dut.mmcm_locked === 1'b0 && dut.rst_n === 1'b0 && clk96_edges > 20,
            "still in reset while the MMCM is unlocked");
        #2500;
        chk(dut.mmcm_locked === 1'b1 && dut.rst_n === 1'b1, "out of reset once locked");
        emu_rst_n = 1'b1;
        #1000 check_idle(ok);
        chk(ok, "idle after reset");
        chk(port_on === 4'b0001 && port_off === 4'b1110, "then only port A is on");
        ok = 1'b1;
        for (i = 0; i < 32; i = i + 1) begin
            {sdio_d, imu_miso, mag_miso, imu_int1, mag_int, sd_cd_n} = 8'($urandom);
            #37 check_idle(ok2);
            ok = ok && ok2;
        end
        chk(ok, "idle whatever the inputs do");
        walk_inputs(ok);
        chk(ok, "every input pad reaches its core net");
        mon_en = 1'b1;

        // ============================================================
        $display("\n=== (b) registers ===");
        reg_rd("1f", v);
        chk(v === 32'h1C10_0003, "ID reads 1C100003");
        reg_rd("04", v);
        chk(v === 32'd3, "SPI_DIV reads 3 after reset");
        cmd_ok("W 04 00000000\n");
        reg_rd("04", v);
        chk(v === 32'd1, "SPI_DIV 0 reads back 1");
        cmd_ok("W 04 00000003\n");

        // the PSRAM models join before the start-up sequence reaches them
        mem_on  = 1'b1;
        sens_on = 1'b1;
        #100;
        imu_chip.armed = 1'b1;              // the models answer only while armed
        mag_chip.armed = 1'b1;

        esp_ready = 1'b1;
        cmd_ok("W 01 00003000\n");
        base_qcs = qcs_edges;
        cmd_ok("W 00 00000001\n");
        #1_000_000;
        chk(qcs_edges == base_qcs && qspi_dq === 4'h0 && pull === 1'b1,
            "nothing sent before streaming is enabled");
        cmd_ok("W 00 00000000\n");
        v = 32'd0;
        for (i = 0; i < 50 && v[1] !== 1'b1; i = i + 1) reg_rd("49", v);
        reg_rd("4A", v2);
        reg_rd("4B", v3);
        chk(v[1] === 1'b1 && v2 === 32'h0080_5D9D && v3 === 32'h0081_5D9D &&
            pm0.err_total() == 0 && pm1.err_total() == 0, "both PSRAM chips answer");

        // ============================================================
        $display("\n=== (c) four ports ===");
        cmd_ok("W 55 00000000\n");            // no timeout: whole transfers only
        cmd_ok("W 40 00000001\n");            // stream
        cmd_ok("W 02 00000002\n");
        for (p = 0; p < 4; p = p + 1) begin
            conn_sel  = 4'(1 << p);
            chip_port = p;
            #1000;
            note_ports;
            cmd_ok("W 00 00000002\n");
            run_and_check(2);
            chk(r_missing == 0 && r_frames_bad == 0, $sformatf("port %0d: frames whole", p));
            chk(r_missing == 0 && r_data_bad == 0, $sformatf("port %0d: all 128 channels", p));
            chk(r_missing == 0 && r_data_bad == 0 && r_step_bad == 0,
                $sformatf("port %0d: one sample per frame", p));
            reg_rd("16", v);
            reg_rd("17", v2);
            reg_rd("18", v3);
            chk(v > 0 && v2 === 32'd0 && v3 === 32'd0,
                $sformatf("port %0d: link errors zero", p));
            reg_rd("13", v);
            chk(v === 32'd0, $sformatf("port %0d: no overruns", p));
            n = cs_falls[p] - base_cs[p];
            chk(n > 0 && (n % 35) == 0, $sformatf("port %0d: carried the traffic", p));
            chk(others_idle(p), $sformatf("port %0d: the others idle", p));
            chk(port_on === 4'(1 << p) && port_off === ~4'(1 << p),
                $sformatf("port %0d: the others switched off", p));
        end

        // ============================================================
        $display("\n=== (d) switch ===");
        conn_sel  = 4'b1100;
        chip_port = 2;
        #1000;
        note_ports;
        run_and_check(1);
        chk(r_missing == 0 && r_data_bad == 0 && cs_falls[2] > base_cs[2] && others_idle(2),
            "two switches on: the lower port");

        conn_sel  = 4'b0000;
        chip_port = 0;
        #1000;
        note_ports;
        run_and_check(1);
        chk(r_missing == 0 && r_data_bad == 0 && cs_falls[0] > base_cs[0] && others_idle(0),
            "no switch on: port A");

        note_ports;
        cmd_ok("W 00 00000001\n");
        moves_low = 0;
        for (i = 0; i < 8; i = i + 1) begin
            #(150_000 + 13_777 * i);
            if (i[0] == 1'b0 || i == 7) begin
                wait (csn_p === 4'hF);
                wait (csn_p !== 4'hF);
                #(300 + 211 * i);
            end
            if (csn_p !== 4'hF) moves_low = moves_low + 1;
            conn_sel = 4'(1 << ((i + 1) % 4));
        end
        #300_000;
        cmd_ok("W 00 00000000\n");
        #1_000_000;
        ports_used = 0;
        for (i = 0; i < 4; i = i + 1)
            if (cs_falls[i] > base_cs[i]) ports_used = ports_used + 1;
        $display("    %0d moves with chip select low, %0d ports used", moves_low, ports_used);
        chk(ports_used >= 2 && moves_low >= 4, "switch moved while sampling");

        conn_sel  = 4'b0001;
        chip_port = 0;
        #1000;

        // ============================================================
        $display("\n=== (e) ESP lines ===");
        chk(qspi_dq === 4'h0 && pull === 1'b1, "held low between transfers while ready");
        esp_ready = 1'b0;
        #1000 check_released(ok);
        chk(ok, "released when not ready");

        esp_ready = 1'b1;
        cmd_ok("W 00 00000002\n");
        cmd_ok("W 00 00000001\n");
        @(negedge qspi_cs_n);
        #1000;
        dg0 = mon.dg_seen;
        esp_ready = 1'b0;
        wait_dgram(ok);
        chk(ok && mon.dg_seen == dg0 + 1 && mon.seg_bytes == DATA_BYTES,
            "ready drops mid-transfer: finished");
        #1000 check_released(ok);
        chk(ok, "released after it");

        base_qcs = qcs_edges; base_qsclk = qsclk_edges;
        #2_000_000;
        reg_rd("14", v);
        chk(qcs_edges == base_qcs && qsclk_edges == base_qsclk && v > 0 &&
            qspi_cs_n === 1'b1 && qspi_sclk === 1'b0, "no transfer while not ready");

        dg0 = mon.dg_seen;
        esp_ready = 1'b1;
        #11 esp_ready = 1'b0;
        #1_000_000;
        chk(mon.dg_seen == dg0 + 1, "one short ready pulse: one transfer");

        esp_ready = 1'b1;
        wait_dgram(ok);
        wait_dgram(ok2);
        chk(ok && ok2, "runs again when ready returns");
        $display("    QSPI SCLK period %0.1f .. %0.1f ns", sclk_min, sclk_max);
        chk(sclk_min > 124.0 && sclk_max < 126.0, "QSPI clock is 8 MHz");
        cmd_ok("W 00 00000000\n");
        #2_000_000;

        // ---- sensors: each model answers on its own data pin
        // The pass-through is served once the set-up has run; with no sensor
        // enabled that is the 4 ms of the IMU's prologue.
        cmd_ok("W 66 00000100\n");
        #4_500_000;
        v = 32'd0;
        for (i = 0; i < 100 && v[26] !== 1'b1; i = i + 1) begin
            reg_rd("6B", v);
            #20_000;
        end
        pass_read(32'h0102_7500);               // IMU WHO_AM_I
        who_imu = sens_status[23:16];
        pass_read(32'h0103_2F00);               // magnetometer product ID
        who_mag = sens_status[23:16];
        $display("    set-up %08h; IMU 75h %02h, magnetometer 2Fh %02h, model errors %0d %0d",
                 v, who_imu, who_mag, imu_chip.errors, mag_chip.errors);
        chk(who_imu === 8'h47 && who_mag === 8'h30 && imu_chip.errors == 0 &&
            mag_chip.errors == 0, "sensor pins");
        imu_chip.armed = 1'b0;              // what follows forces pin 9 and resets
        mag_chip.armed = 1'b0;

        // ---- back channel and link pin
        sdio_d = 3'b001;
        cmd_ok("W 40 00000003\n");
        #200_000;
        bc_put(8'hC3); bc_put(8'h04); bc_put(8'h01); bc_put(8'h00); bc_put(8'h6D); bc_put(8'h23);
        #200_000;
        reg_rd("5B", v);
        reg_rd("42", v2);
        sdio_d[2] = 1'b1;
        #1000;
        reg_rd("42", v3);
        chk(v === 32'd1 && v2[4] === 1'b0 && v3[4] === 1'b1, "back-channel pins");
        sdio_d = 3'b000;
        cmd_ok("W 40 00000001\n");

        // ---- card pins and card detect
        card_pins(1'b0, ok);
        cmd_ok("W 5F 00000001\n");
        card_pins(1'b1, ok2);
        ok = ok && ok2;
        sd_cd_n = 1'b0;                        // a card goes in
        #1_200_000;
        reg_rd("61", v);
        sd_cd_n = 1'b1;
        #1_200_000;
        reg_rd("61", v2);
        cmd_ok("W 5F 00000003\n");            // the other polarity
        #1_200_000;
        reg_rd("61", v3);
        cmd_ok("W 5F 00000000\n");
        card_pins(1'b0, ok2);
        chk(ok && ok2 && v[0] === 1'b1 && v2[0] === 1'b0 && v3[0] === 1'b1,
            "card pins released until enabled, then driven");

        // ---- a card starts through the pins: clock, data both ways, select
        card_on = 1'b1;
        sd_cd_n = 1'b0;
        cmd_ok("W 5F 00000001\n");
        #1_200_000;                             // the card-detect debounce
        cmd_ok("W 5F 00000101\n");
        v = 32'd0;
        for (i = 0; i < 200 && v[1] !== 1'b1 && v[15:8] === 8'd0; i = i + 1) begin
            #100_000;
            reg_rd("61", v);
        end
        $display("    SD_STAT %08h, model errors %0d", v, card.errors);
        chk(v[1] === 1'b1 && v[2] === 1'b1 && v[15:8] === 8'd0 && card.errors == 0 &&
            card.n_cmd0 > 0, "card starts through the pins");
        card_on = 1'b0;                         // before the pins are released
        cmd_ok("W 5F 00000000\n");
        sd_cd_n = 1'b1;
        #1_200_000;

        // ---- imu_sync through its pad, from where the core makes it
        force dut.u_core.u_sens.imu_sync_oe = 1'b1;
        force dut.u_core.u_sens.imu_sync_o = 1'b0;
        #40;
        ok = imu_sync === 1'b0;
        force dut.u_core.u_sens.imu_sync_o = 1'b1;
        pull = 1'b0;
        #40;
        ok = ok && imu_sync === 1'b1;
        force dut.u_core.u_sens.imu_sync_oe = 1'b0;
        #40;
        ok = ok && imu_sync === 1'b0;           // released: follows the pull
        pull = 1'b1;
        release dut.u_core.u_sens.imu_sync_oe;
        release dut.u_core.u_sens.imu_sync_o;
        chk(ok, "imu_sync pad");

        // ---- the register replaces the switch
        conn_sel  = 4'b0001;
        chip_port = 2;
        cmd_ok("W 40 00000051\n");            // port C
        #2000;
        note_ports;
        run_and_check(1);
        chk(r_missing == 0 && r_data_bad == 0 && cs_falls[2] > base_cs[2] && others_idle(2),
            "port override from the register");
        chip_port = 0;
        cmd_ok("W 40 00000001\n");
        #1000;

        // ============================================================
        $display("\n=== (f) lamps ===");
        @(posedge led[1]);
        @(posedge led[1]);
        #1;
        $display("    heartbeat period %0.0f ns", led1_per);
        chk(led1_per > 999_000.0 && led1_per < 1_001_000.0, "heartbeat 1 Hz");

        cmd_ok("W 00 00000001\n");
        #300_000;
        edges0 = led0_edges;
        #600_000;
        chk(led[0] === 1'b1 && led0_edges == edges0, "run lamp solid, link good");

        conn_sel = 4'b0010;              // no chips on port B
        #300_000;
        @(posedge led[0]);
        @(posedge led[0]);
        #1;
        $display("    blink period %0.0f ns", led0_per);
        chk(led0_per > 249_750.0 && led0_per < 250_250.0, "run lamp blinks, link bad");

        cmd_ok("W 03 00000004\n");
        #300_000;
        edges0 = led0_edges;
        #600_000;
        chk(led[0] === 1'b1 && led0_edges == edges0, "run lamp solid in pattern mode");

        cmd_ok("W 00 00000000\n");
        #10_000;
        edges0 = led0_edges;
        #600_000;
        chk(led[0] === 1'b0 && led0_edges == edges0, "run lamp dark when stopped");

        #1_500_000;
        cmd_ok("W 00 00000001\n");
        wait_dgram(ok);
        #150_000;
        ok = led[2] === 1'b0;
        rises0 = led2_rises; falls0 = led2_falls; dg0 = mon.dg_seen;
        for (i = 0; i < 3; i = i + 1) wait_dgram(ok2);
        #150_000;
        chk(ok && ok2 && mon.dg_seen - dg0 == 3 && led2_rises - rises0 == 3 &&
            led2_falls - falls0 == 3 && led[2] === 1'b0, "one lamp pulse per transfer");
        // LED_SEC / 20 = 4800 clocks = 50 us after the last chip select.
        $display("    lamp stays lit %0.0f .. %0.0f ns after chip select", tail_min, tail_max);
        chk(tail_min > 49_900.0 && tail_max < 50_100.0, "lamp pulse stretched by 50 ms");
        cmd_ok("W 00 00000000\n");
        #2_000_000;

        // ============================================================
        $display("\n=== (g) button ===");
        conn_sel = 4'b0001;
        chip_port = 0;
        cmd_ok("W 03 00000000\n");
        cmd_ok("W 00 00000001\n");
        wait_dgram(ok);
        @(negedge qspi_cs_n);
        #5000;
        @(negedge csn_p[0]);
        #1000;
        ok = qspi_cs_n === 1'b0 && csn_p[0] === 1'b0;    // both are really busy
        mon_en  = 1'b0;
        rst_btn = 1'b1;
        #20 check_idle(ok2);
        ok = ok && ok2;
        #2000 check_idle(ok2);
        chk(ok && ok2, "button: pads idle at once");
        chk(port_on === 4'hF, "button: all four ports driven");
        chk(led === 3'b000, "button: lamps dark");
        base_falls = clk96_edges;
        #1000;
        chk(dut.mmcm_locked === 1'b0 && clk96_edges == base_falls,
            "button: MMCM reset, clock stopped");
        rst_btn = 1'b0;
        #3000;
        mon_en = 1'b1;
        reg_rd("1f", v);
        reg_rd("04", v2);
        reg_rd("00", v3);
        chk(v === 32'h1C10_0003 && v2 === 32'd3 && v3 === 32'd0, "button: starts clean");

        // ============================================================
        $display("\n=== (h) monitors ===");
        chk(unlocked_run == 0, "never out of reset without MMCM lock");
        chk(multi_bad == 0, "only one port selected");
        chk(lead_bad == 0 && ons_seen > 8, "a port is driven before its first command");
        chk(cut_bad == 0, "no port switched off inside a command");
        chk(pair_bad == 0, "pairs are complementary");
        chk(cmd_bad == 0 && cmds_seen > 1000, "whole commands only");
        chk(width_bad == 0 && cmds_seen > 1000, "chip select low for 66 ticks");
        chk(before_bad == 0, "data lines driven before chip select");
        chk(gap_bad == 0, "data lines driven in the gap");
        $display("    proto_err %0d bad_len %0d missing_done %0d orphan_done %0d",
                 mon.proto_err, mon.bad_len, mon.missing_done, mon.orphan_done);
        chk(mon.proto_err == 0 && mon.bad_len == 0 && mon.missing_done == 0 &&
            mon.orphan_done == 0 && mon.dg_seen > 10, "ESP protocol clean");

        // ============================================================
        $display("\n=== (i) on-chip emulated headstages ===");
        mon_en    = 1'b0;
        rst_btn   = 1'b1;
        sel_emu   = 1'b1;
        // The stub's two clocks each start on their own grid after a reset, so
        // their phase would depend on when the button is let go; a real MMCM
        // has one. Letting go at a fixed place on the grid of 5.208 ns keeps
        // the case EMU_PHASE was chosen for (+scan: phases 1 and 2 clean).
        #(($floor($realtime / 5.208) + 2.0) * 5.208 + 2.604 - 1.0 - $realtime);
        rst_btn_e = 1'b0;
        #4000;
        mon_e_en = 1'b1;
        reg_rd("1e", v);
        chk(v[8] === 1'b1, "caps bit 8 set");
        cmd_ok("W 55 00000000\n");
        cmd_ok("W 40 00000001\n");
        cmd_ok("W 01 00003000\n");
        cmd_ok("W 03 00000008\n");
        $sformat(s, "W 02 %08x\n", EMU_PHASE);
        cmd_ok(s);
        base_falls = emu_port_edges;
        run_and_check(2);
        chk(r_missing == 0 && r_frames_bad == 0 && r_data_bad == 0 && r_step_bad == 0,
            "emulator: all 128 channels");
        chk(emu_port_edges == base_falls && ecsn_p  === {3'bzzz, 1'b1 ^ AFE_INV_CSN[0]} &&
            esclk_p === {3'bzzz, 1'b0 ^ AFE_INV_SCLK[0]} &&
            emosi_p === {3'bzzz, 1'b0 ^ AFE_INV_MOSI[0]}, "emulator: port A idle, the others off");

        if ($test$plusargs("scan")) begin
            for (q = 0; q < 16; q = q + 1) begin
                $sformat(s, "W 02 %08x\n", q);
                cmd_ok(s);
                run_and_check(1);
                $display("    emulator PHASE_SELECT %2d: %0d bad frames", q, r_data_bad);
            end
        end

        // ============================================================
        $display("\n=== %0d error(s) over %0d checks ===", errors, checks);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("errors = %0d, checks = %0d of %0d", errors, checks, EXPECTED_CHECKS);
            $fatal(1, "checks failed");
        end
    end

    initial begin
        #90_000_000;
        if ($test$plusargs("scan")) #100_000_000;      // the scan is a manual aid
        $display("TIMEOUT");
        $fatal(1, "timeout");
    end

endmodule

`default_nettype wire
