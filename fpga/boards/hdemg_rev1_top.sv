// ============================================================================
// hdemg_rev1_top.sv -- the Rev1 board: pins, clock, reset, pads, port select.
// ----------------------------------------------------------------------------
// Four blocks, in this order:
//
//   1. Clock and reset          (permanent)
//   2. Core                     (permanent: rev1_core)
//   3. Port select and pads     (permanent)
//   4. Lamps                    (permanent)
//
// Blocks 2 and 3 meet only at the `core_*` nets. `oe` high means drive. The
// port list is the one of hdemg_rev1_pincheck_top.sv, with three directions
// narrowed (qspi_cs_n output; esp_ready and sdio_d inputs);
// tools/rev1/check_top_ports.py compares it with the pin map.
//
// PAD REGISTERS
//   Every headstage, ESP, PSRAM, card and sensor pad has one flip-flop in each
//   direction, so timing at the pin does not depend on placement. A headstage
//   signal takes one clock out and one clock back; PHASE_SELECT absorbs it.
//   Each output flip-flop serves one pad only and is never read back. All of
//   them carry DONT_TOUCH as well as IOB: some pads are unused or constant
//   (sd_cmd and sd_dat[3:1] inputs, sd_dat[2:0] outputs, sdio_d[3]), and
//   without it synthesis or opt_design removes a flip-flop that has no load or
//   holds a constant, and the build's pad check then fails.
//
// CROSSED HEADSTAGE PAIRS
//   On some connectors the board swaps the plus and minus wires of a pair. The
//   ports stay on the halves Vivado accepts, and afe_polarity.svh (generated
//   with the pin file) says which signals to invert. Outputs are inverted
//   before their pad flip-flop and inputs after it, so timing is unchanged.
//   Everything on the core's side of the pads has its normal polarity.
//
// CLOCKS
//   clk96  = u_mmcm CLKOUT0: everything.
//   clk192 = u_mmcm CLKOUT1: the emulators, only with WITH_EMU = 1. Two
//   crossings: emu_cs_n, emu_sclk, emu_mosi (clk96) into the emulators'
//   synchronisers, and m0_r, m1_r (clk192) into the receiver's MISO sampling.
//   A timing file for a WITH_EMU = 1 build must constrain both.
//
// THE ONE ASYNCHRONOUS RESET IN REV1
//   The button resets the MMCM, so the clock STOPS while it is held. A register
//   with a synchronous reset would keep its last value: a chip select low, or
//   the ESP data lines driven into a module that is rebooting. So every output
//   pad flip-flop (and the lamps) is cleared asynchronously by `rst_n`, and
//   released in step with the clock.
//
// WITH_EMU
//   Two emulated RHD2164s inside the FPGA, as on the Arty headstage build. MODE
//   bit3 routes the core to them and holds all four headstage ports idle.
// ============================================================================

`default_nettype none

module hdemg_rev1_top #(
    parameter int BAUD     = 115_200,      // debug UART; the testbench speeds it up
    parameter int LED_SEC  = 96_000_000,   // clocks in one second, for the lamps only
    parameter bit WITH_EMU = 1'b0,         // 1: on-chip emulated headstages (MODE bit 3)
    parameter bit AFE_OFF  = 1'b1,         // 1: LVDS drivers of unused headstage ports off
    // Emulator playback memories; used only when WITH_EMU = 1
    parameter MEM_C0A = "chip0_A.mem",
    parameter MEM_C0B = "chip0_B.mem",
    parameter MEM_C1A = "chip1_A.mem",
    parameter MEM_C1B = "chip1_B.mem"
) (
    input  wire        clk_100m,
    input  wire        rst_btn,                    // active high
    output wire [3:0]  afe_csn_p,   afe_csn_n,     // [0]=A .. [3]=D
    output wire [3:0]  afe_sclk_p,  afe_sclk_n,
    output wire [3:0]  afe_mosi_p,  afe_mosi_n,
    input  wire [3:0]  afe_miso1_p, afe_miso1_n,
    input  wire [3:0]  afe_miso2_p, afe_miso2_n,
    input  wire [3:0]  conn_sel,                   // high = on
    output wire        qspi_sclk,
    output wire        qspi_cs_n,                  // pin check: inout
    inout  wire [3:0]  qspi_dq,
    input  wire        esp_ready,                  // pin check: inout
    input  wire [3:1]  sdio_d,                     // pin check: inout
    output wire        buf_clk,
    output wire [1:0]  buf_cs_n,                   // one per PSRAM chip
    inout  wire [3:0]  buf_io,
    output wire        sd_clk,
    inout  wire        sd_cmd,
    inout  wire [3:0]  sd_dat,
    input  wire        sd_cd_n,
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,
    input  wire        mag_int,
    inout  wire        imu_sync,
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire [2:0]  led,                        // high = lit
    inout  wire [25:0] gpio
);

`include "afe_polarity.svh"              // AFE_INV_*: pairs crossed on the board

    // ==================================================================
    // 1. CLOCK AND RESET (permanent)
    // ==================================================================
    wire clk_ibuf, clk_fb, clk96_unbuf, clk192_unbuf, clk96, mmcm_locked;

    IBUF u_clk_ibuf (.I(clk_100m), .O(clk_ibuf));

    MMCME2_BASE #(
        .CLKIN1_PERIOD   (10.000),   // 100 MHz
        .CLKFBOUT_MULT_F (48.000),   // VCO = 100 / 5 * 48 = 960 MHz
        .DIVCLK_DIVIDE   (5),
        .CLKOUT0_DIVIDE_F(10.000),   // 96 MHz
        .CLKOUT1_DIVIDE  (5)         // 192 MHz, emulator only
    ) u_mmcm (
        .CLKIN1   (clk_ibuf),
        .CLKFBIN  (clk_fb),
        .CLKFBOUT (clk_fb),
        .CLKOUT0  (clk96_unbuf),
        .CLKOUT1  (clk192_unbuf),
        .CLKOUT2  (), .CLKOUT3(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKFBOUTB(),
        .LOCKED   (mmcm_locked),
        .PWRDWN   (1'b0),
        .RST      (rst_btn)
    );

    BUFG u_bufg96 (.I(clk96_unbuf), .O(clk96));

    wire arst_n = mmcm_locked & ~rst_btn;

    (* ASYNC_REG = "TRUE" *) reg [3:0] rst_sync = 4'h0;
    always @(posedge clk96 or negedge arst_n) begin
        if (!arst_n) rst_sync <= 4'h0;
        else         rst_sync <= {rst_sync[2:0], 1'b1};
    end
    wire rst_n = rst_sync[3];

    // ------------------------------------------------------------------
    // The nets between the core and the pads
    // ------------------------------------------------------------------
    wire        core_spi_cs_n, core_spi_sclk, core_spi_mosi;
    wire        core_miso0, core_miso1;
    wire        core_ovr_en;
    wire [1:0]  core_ovr_port;
    wire [1:0]  core_active_port;
    wire        core_qspi_cs_n, core_qspi_sclk;
    wire [3:0]  core_qspi_dq;
    wire        core_qspi_dq_oe;
    wire        core_esp_ready;
    wire [3:1]  core_sdio_d;
    wire        core_buf_clk;
    wire [1:0]  core_buf_cs_n;
    wire [3:0]  core_buf_dq_out;
    wire        core_buf_dq_oe;
    wire [3:0]  core_buf_dq_in;
    wire        core_sd_clk, core_sd_cmd_out, core_sd_cmd_oe;
    wire [3:0]  core_sd_dat_out, core_sd_dat_oe;
    wire        core_sd_cmd_in;
    wire [3:0]  core_sd_dat_in;
    wire        core_sd_cd_n;
    wire        core_sens_sclk, core_sens_mosi, core_imu_cs_n, core_mag_cs_n;
    wire        core_imu_sync_out, core_imu_sync_oe;
    wire        core_imu_miso, core_mag_miso, core_imu_int1, core_mag_int;
    wire        core_uart_rx, core_uart_tx;
    wire        core_run, core_link_fail;
    wire [31:0] core_mode;               // bit3 = emulator loopback

    // ==================================================================
    // 2. CORE (permanent)
    // ------------------------------------------------------------------
    // Everything the board does is in rev1_core; this block only names the
    // pads. The card is used in SPI mode: sd_cmd is data out, sd_dat[0]
    // data in, sd_dat[3] chip select, sd_dat[2:1] stay released. While the
    // card is off (SD_CTRL bit 0 clear) all its lines are released and the
    // board's pull-ups hold chip select high.
    // ==================================================================
    wire core_sd_oe;

    rev1_core #(.BAUD(BAUD), .HAS_EMU(WITH_EMU)) u_core (
        .clk        (clk96),
        .rst_n      (rst_n),
        .uart_rx_i  (core_uart_rx),
        .uart_tx_o  (core_uart_tx),
        .spi_cs_n   (core_spi_cs_n),
        .spi_sclk   (core_spi_sclk),
        .spi_mosi   (core_spi_mosi),
        .miso0      (core_miso0),
        .miso1      (core_miso1),
        .port_ovr_en(core_ovr_en),
        .port_ovr   (core_ovr_port),
        .active_port(core_active_port),
        .qspi_sclk  (core_qspi_sclk),
        .qspi_cs_n  (core_qspi_cs_n),
        .qspi_dq_out(core_qspi_dq),
        .qspi_dq_oe (core_qspi_dq_oe),
        .esp_ready  (core_esp_ready),
        .sdio_d     (core_sdio_d),
        .buf_sclk   (core_buf_clk),
        .buf_cs_n   (core_buf_cs_n),
        .buf_dq_out (core_buf_dq_out),
        .buf_dq_oe  (core_buf_dq_oe),
        .buf_dq_in  (core_buf_dq_in),
        .sd_sclk    (core_sd_clk),
        .sd_mosi    (core_sd_cmd_out),
        .sd_cs_n    (core_sd_dat_out[3]),
        .sd_oe      (core_sd_oe),
        .sd_miso    (core_sd_dat_in[0]),
        .sd_cd_n    (core_sd_cd_n),
        .sens_sclk  (core_sens_sclk),
        .sens_mosi  (core_sens_mosi),
        .imu_cs_n   (core_imu_cs_n),
        .mag_cs_n   (core_mag_cs_n),
        .imu_miso   (core_imu_miso),
        .mag_miso   (core_mag_miso),
        .imu_int1   (core_imu_int1),
        .mag_int    (core_mag_int),
        .imu_sync_o (core_imu_sync_out),
        .imu_sync_oe(core_imu_sync_oe),
        .run_o      (core_run),
        .link_fail  (core_link_fail),
        .xfer_pulse (),                  // the lamp watches chip select
        .mode_o     (core_mode)
    );

    assign core_sd_cmd_oe       = core_sd_oe;
    assign core_sd_dat_out[2:0] = 3'b000;
    assign core_sd_dat_oe       = {core_sd_oe, 3'b000};   // dat[2:0] are never driven

    // ==================================================================
    // 3. PORT SELECT AND PADS (permanent)
    // ==================================================================
    wire       loopback = WITH_EMU && core_mode[3];
    wire [3:0] p_cs_n, p_sclk, p_mosi, p_off;
    wire       sel_miso0, sel_miso1;
    wire       emu_miso0, emu_miso1;

    // ---- input pad registers ----
    wire [3:0] afe_miso1_i, afe_miso2_i;
    wire [3:0] buf_io_i, sd_dat_i;
    wire       sd_cmd_i;

    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_miso1 = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_miso2 = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_esp_ready = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:1] pad_sdio_d    = 3'd0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_buf_dq_i  = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sd_cmd_i  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_sd_dat_i  = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_imu_miso  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_mag_miso  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_imu_int1  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_mag_int   = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sd_cd_n   = 1'b0;

    always @(posedge clk96) begin
        pad_afe_miso1 <= afe_miso1_i;
        pad_afe_miso2 <= afe_miso2_i;
        pad_esp_ready <= esp_ready;
        pad_sdio_d    <= sdio_d;
        pad_buf_dq_i  <= buf_io_i;
        pad_sd_cmd_i  <= sd_cmd_i;
        pad_sd_dat_i  <= sd_dat_i;
        pad_imu_miso  <= imu_miso;
        pad_mag_miso  <= mag_miso;
        pad_imu_int1  <= imu_int1;
        pad_mag_int   <= mag_int;
        pad_sd_cd_n   <= sd_cd_n;
    end

    assign core_esp_ready = pad_esp_ready;
    assign core_sdio_d    = pad_sdio_d;
    assign core_buf_dq_in = pad_buf_dq_i;
    assign core_sd_cmd_in = pad_sd_cmd_i;
    assign core_sd_dat_in = pad_sd_dat_i;
    assign core_imu_miso  = pad_imu_miso;
    assign core_mag_miso  = pad_mag_miso;
    assign core_imu_int1  = pad_imu_int1;
    assign core_mag_int   = pad_mag_int;
    assign core_sd_cd_n   = pad_sd_cd_n;
    assign core_uart_rx   = uart_rx;       // uart_rx synchronises it

    // ---- port select ----
    port_sel u_port_sel (
        .clk        (clk96),
        .rst_n      (rst_n),
        .conn_sel   (conn_sel),            // port_sel synchronises it
        .ovr_en     (core_ovr_en),
        .ovr_port   (core_ovr_port),
        .cs_n       (loopback ? 1'b1 : core_spi_cs_n),
        .sclk       (loopback ? 1'b0 : core_spi_sclk),
        .mosi       (loopback ? 1'b0 : core_spi_mosi),
        .miso0      (sel_miso0),
        .miso1      (sel_miso1),
        .p_cs_n     (p_cs_n),
        .p_sclk     (p_sclk),
        .p_mosi     (p_mosi),
        .p_off      (p_off),
        .p_miso1    (pad_afe_miso1 ^ AFE_INV_MISO1),
        .p_miso2    (pad_afe_miso2 ^ AFE_INV_MISO2),
        .active_port(core_active_port)
    );

    assign core_miso0 = loopback ? emu_miso0 : sel_miso0;
    assign core_miso1 = loopback ? emu_miso1 : sel_miso1;

    // ---- output pad registers: initial value = reset value = idle ----
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_cs_n   = 4'hF ^ AFE_INV_CSN;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_sclk   = 4'h0 ^ AFE_INV_SCLK;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_mosi   = 4'h0 ^ AFE_INV_MOSI;
    // 1 = driver off. One flip-flop per pair, in its pad, or Vivado would route
    // one to three pads and the lines of a port would switch at different times.
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_cs_t   = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_sclk_t = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_afe_mosi_t = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_qspi_cs_n  = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_qspi_sclk  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_qspi_dq    = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_qspi_dq_t  = 4'hF;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_buf_clk    = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [1:0] pad_buf_cs_n   = 2'b11;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_buf_dq     = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_buf_dq_t   = 4'hF;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sd_clk     = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sd_cmd     = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sd_cmd_t   = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_sd_dat     = 4'h0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg [3:0] pad_sd_dat_t   = 4'hF;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sens_sclk  = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_sens_mosi  = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_imu_cs_n   = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_mag_cs_n   = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_imu_sync   = 1'b0;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_imu_sync_t = 1'b1;
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) reg       pad_uart_tx    = 1'b1;

    always @(posedge clk96 or negedge rst_n) begin
        if (!rst_n) begin
            pad_afe_cs_n   <= 4'hF ^ AFE_INV_CSN;
            pad_afe_sclk   <= 4'h0 ^ AFE_INV_SCLK;
            pad_afe_mosi   <= 4'h0 ^ AFE_INV_MOSI;
            pad_afe_cs_t   <= 4'h0;        // in reset all four are driven, idle
            pad_afe_sclk_t <= 4'h0;
            pad_afe_mosi_t <= 4'h0;
            pad_qspi_cs_n  <= 1'b1;
            pad_qspi_sclk  <= 1'b0;
            pad_qspi_dq    <= 4'h0;
            pad_qspi_dq_t  <= 4'hF;
            pad_buf_clk    <= 1'b0;
            pad_buf_cs_n   <= 2'b11;
            pad_buf_dq     <= 4'h0;
            pad_buf_dq_t   <= 4'hF;
            pad_sd_clk     <= 1'b0;
            pad_sd_cmd     <= 1'b0;
            pad_sd_cmd_t   <= 1'b1;
            pad_sd_dat     <= 4'h0;
            pad_sd_dat_t   <= 4'hF;
            pad_sens_sclk  <= 1'b1;
            pad_sens_mosi  <= 1'b0;
            pad_imu_cs_n   <= 1'b1;
            pad_mag_cs_n   <= 1'b1;
            pad_imu_sync   <= 1'b0;
            pad_imu_sync_t <= 1'b1;
            pad_uart_tx    <= 1'b1;
        end else begin
            pad_afe_cs_n   <= p_cs_n ^ AFE_INV_CSN;
            pad_afe_sclk   <= p_sclk ^ AFE_INV_SCLK;
            pad_afe_mosi   <= p_mosi ^ AFE_INV_MOSI;
            pad_afe_cs_t   <= AFE_OFF ? p_off : 4'h0;
            pad_afe_sclk_t <= AFE_OFF ? p_off : 4'h0;
            pad_afe_mosi_t <= AFE_OFF ? p_off : 4'h0;
            pad_qspi_cs_n  <= core_qspi_cs_n;
            pad_qspi_sclk  <= core_qspi_sclk;
            pad_qspi_dq    <= core_qspi_dq;
            pad_qspi_dq_t  <= {4{~core_qspi_dq_oe}};
            pad_buf_clk    <= core_buf_clk;
            pad_buf_cs_n   <= core_buf_cs_n;
            pad_buf_dq     <= core_buf_dq_out;
            pad_buf_dq_t   <= {4{~core_buf_dq_oe}};
            pad_sd_clk     <= core_sd_clk;
            pad_sd_cmd     <= core_sd_cmd_out;
            pad_sd_cmd_t   <= ~core_sd_cmd_oe;
            pad_sd_dat     <= core_sd_dat_out;
            pad_sd_dat_t   <= ~core_sd_dat_oe;
            pad_sens_sclk  <= core_sens_sclk;
            pad_sens_mosi  <= core_sens_mosi;
            pad_imu_cs_n   <= core_imu_cs_n;
            pad_mag_cs_n   <= core_mag_cs_n;
            pad_imu_sync   <= core_imu_sync_out;
            pad_imu_sync_t <= ~core_imu_sync_oe;
            pad_uart_tx    <= core_uart_tx;
        end
    end

    // ---- buffers ----
    for (genvar p = 0; p < 4; p++) begin : g_afe
        OBUFTDS u_csn  (.T(pad_afe_cs_t[p]),   .I(pad_afe_cs_n[p]), .O(afe_csn_p[p]),  .OB(afe_csn_n[p]));
        OBUFTDS u_sclk (.T(pad_afe_sclk_t[p]), .I(pad_afe_sclk[p]), .O(afe_sclk_p[p]), .OB(afe_sclk_n[p]));
        OBUFTDS u_mosi (.T(pad_afe_mosi_t[p]), .I(pad_afe_mosi[p]), .O(afe_mosi_p[p]), .OB(afe_mosi_n[p]));
        IBUFDS u_miso1 (.I(afe_miso1_p[p]), .IB(afe_miso1_n[p]), .O(afe_miso1_i[p]));
        IBUFDS u_miso2 (.I(afe_miso2_p[p]), .IB(afe_miso2_n[p]), .O(afe_miso2_i[p]));
    end

    for (genvar i = 0; i < 4; i++) begin : g_dq
        IOBUF u_qspi (.I(pad_qspi_dq[i]), .T(pad_qspi_dq_t[i]), .O(),            .IO(qspi_dq[i]));
        IOBUF u_buf  (.I(pad_buf_dq[i]),  .T(pad_buf_dq_t[i]),  .O(buf_io_i[i]), .IO(buf_io[i]));
        IOBUF u_sd   (.I(pad_sd_dat[i]),  .T(pad_sd_dat_t[i]),  .O(sd_dat_i[i]), .IO(sd_dat[i]));
    end

    IOBUF u_sd_cmd (.I(pad_sd_cmd),   .T(pad_sd_cmd_t),   .O(sd_cmd_i), .IO(sd_cmd));
    IOBUF u_sync   (.I(pad_imu_sync), .T(pad_imu_sync_t), .O(),         .IO(imu_sync));

    for (genvar i = 0; i < 26; i++) begin : g_gpio
        IOBUF u_gpio (.I(1'b0), .T(1'b1), .O(), .IO(gpio[i]));
    end

    assign qspi_cs_n = pad_qspi_cs_n;
    assign qspi_sclk = pad_qspi_sclk;
    assign buf_clk   = pad_buf_clk;
    assign buf_cs_n  = pad_buf_cs_n;
    assign sd_clk    = pad_sd_clk;
    assign sens_sclk = pad_sens_sclk;
    assign sens_mosi = pad_sens_mosi;
    assign imu_cs_n  = pad_imu_cs_n;
    assign mag_cs_n  = pad_mag_cs_n;
    assign uart_tx   = pad_uart_tx;

    // ---- on-chip emulated headstages ----
    if (WITH_EMU) begin : g_emu
        wire clk192;
        BUFG u_bufg192 (.I(clk192_unbuf), .O(clk192));

        (* ASYNC_REG = "TRUE" *) reg [3:0] rst192_sync = 4'h0;
        always @(posedge clk192 or negedge arst_n) begin
            if (!arst_n) rst192_sync <= 4'h0;
            else         rst192_sync <= {rst192_sync[2:0], 1'b1};
        end

        // The same one-clock register the pads would add on the way out.
        reg emu_cs_n = 1'b1, emu_sclk = 1'b0, emu_mosi = 1'b0;
        always @(posedge clk96) begin
            emu_cs_n <= loopback ? core_spi_cs_n : 1'b1;
            emu_sclk <= loopback ? core_spi_sclk : 1'b0;
            emu_mosi <= loopback ? core_spi_mosi : 1'b0;
        end

        wire m0, m1;
        rhd2164_emulator #(.MEM_A_FILE(MEM_C0A), .MEM_B_FILE(MEM_C0B)) u_chip0 (
            .clk(clk192), .rst_n(rst192_sync[3]),
            .cs(emu_cs_n), .sclk(emu_sclk), .mosi(emu_mosi), .miso(m0));
        rhd2164_emulator #(.MEM_A_FILE(MEM_C1A), .MEM_B_FILE(MEM_C1B)) u_chip1 (
            .clk(clk192), .rst_n(rst192_sync[3]),
            .cs(emu_cs_n), .sclk(emu_sclk), .mosi(emu_mosi), .miso(m1));

        reg m0_r = 1'b0, m1_r = 1'b0;
        always @(posedge clk192) begin
            m0_r <= m0;
            m1_r <= m1;
        end
        assign emu_miso0 = m0_r;
        assign emu_miso1 = m1_r;
    end else begin : g_no_emu
        assign emu_miso0 = 1'b0;
        assign emu_miso1 = 1'b0;
    end

    // ==================================================================
    // 4. LAMPS (permanent)
    // ==================================================================
    localparam logic [26:0] BEAT_HALF  = 27'(LED_SEC / 2 - 1);    // 1 Hz
    localparam logic [26:0] BLINK_HALF = 27'(LED_SEC / 8 - 1);    // 4 Hz
    localparam logic [26:0] ACT_LOAD   = 27'(LED_SEC / 20);       // 50 ms

    // Initial values equal the reset values: dark before the first clock edge.
    reg [26:0] beat_cnt = 27'd0, blink_cnt = 27'd0, act_cnt = 27'd0;
    reg        blink = 1'b0, led_run = 1'b0, led_beat = 1'b0, led_act = 1'b0;

    always @(posedge clk96 or negedge rst_n) begin
        if (!rst_n) begin
            beat_cnt  <= 27'd0;
            blink_cnt <= 27'd0;
            act_cnt   <= 27'd0;
            blink     <= 1'b0;
            led_run   <= 1'b0;
            led_beat  <= 1'b0;
            led_act   <= 1'b0;
        end else begin
            if (beat_cnt == BEAT_HALF) begin
                beat_cnt <= 27'd0;
                led_beat <= ~led_beat;
            end else begin
                beat_cnt <= beat_cnt + 27'd1;
            end

            if (blink_cnt == BLINK_HALF) begin
                blink_cnt <= 27'd0;
                blink     <= ~blink;
            end else begin
                blink_cnt <= blink_cnt + 27'd1;
            end

            led_run <= core_run && (!core_link_fail || blink);

            if (!core_qspi_cs_n)       act_cnt <= ACT_LOAD;
            else if (act_cnt != 27'd0) act_cnt <= act_cnt - 27'd1;
            led_act <= (act_cnt != 27'd0);
        end
    end

    assign led = {led_act, led_beat, led_run};

endmodule

`default_nettype wire
