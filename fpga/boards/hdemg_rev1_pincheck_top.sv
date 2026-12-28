// ============================================================================
// hdemg_rev1_pincheck_top.sv -- every pin of the Rev1 board, and nothing else.
// ----------------------------------------------------------------------------
// This exists so Vivado can judge hdemg_rev1_pins.xdc before the board is
// routed: each of the 110 user nets is a port here, behind the kind of buffer
// the real design will use, so placement and DRC see the true direction, I/O
// standard and differential pairing of every ball. fpga/vivado/pincheck_rev1.tcl
// runs it and writes the verdict.
//
// It is also the list of port names the real board top will carry.
//
// SAFE IF LOADED
//   Nothing here drives a net that something else on the board can drive, and
//   every output sits at its idle level:
//     chip selects high, clocks low, MOSI low, UART TX idle high (headstage
//     lines as the connector sees them: afe_polarity.svh lists crossed pairs)
//     every shared or bidirectional pin high impedance
//   Two LEDs show the clock is alive. The third is the parity of every input,
//   which is only there so that no input buffer is optimised away.
//
// DIRECTIONS THAT ARE WIDER THAN TODAY'S USE
//   qspi_cs_n, qspi_dq[0] and esp_ready double as the SDIO CMD, D0 and CLK
//   lines, and sdio_d[3:1] exist only for SDIO, so all of them are checked as
//   bidirectional. imu_sync is the ICM-42688's INT2/FSYNC/CLKIN pin, which the
//   chip can drive, so it is bidirectional too.
//
// AFE ports A, B, C, D are index 0, 1, 2, 3. `csn` is the active-low chip
// select; `_p` / `_n` are the two halves of its LVDS pair.
// ============================================================================

`default_nettype none

module hdemg_rev1_pincheck_top (
    input  wire        clk_100m,      // F14, 100 MHz oscillator
    input  wire        rst_btn,       // active high, 10k pull-down on the board

    // RHD2164 headstage ports, LVDS (bank 34, 2.5 V)
    output wire [3:0]  afe_csn_p,   afe_csn_n,
    output wire [3:0]  afe_sclk_p,  afe_sclk_n,
    output wire [3:0]  afe_mosi_p,  afe_mosi_n,
    input  wire [3:0]  afe_miso1_p, afe_miso1_n,
    input  wire [3:0]  afe_miso2_p, afe_miso2_n,
    input  wire [3:0]  conn_sel,      // DIP switch, high = on

    // ESP32-C5 link: QSPI, with the SDIO alternative on shared pins
    output wire        qspi_sclk,
    inout  wire        qspi_cs_n,     // also SDIO CMD
    inout  wire [3:0]  qspi_dq,       // [0] also SDIO D0
    inout  wire        esp_ready,     // ESP -> FPGA ready; also SDIO CLK
    inout  wire [3:1]  sdio_d,

    // PSRAM buffer (IS66WVS16M8FBLL)
    output wire        buf_clk,
    output wire [1:0]  buf_cs_n,      // one per PSRAM chip (IC3, IC13)
    inout  wire [3:0]  buf_io,

    // microSD, 4-bit
    output wire        sd_clk,
    inout  wire        sd_cmd,
    inout  wire [3:0]  sd_dat,
    input  wire        sd_cd_n,       // low = card present

    // IMU (ICM-42688-P) and magnetometer (MMC5983MA), shared SCLK and MOSI
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,
    input  wire        mag_int,
    inout  wire        imu_sync,

    // Debug UART (CP2105 second port), named from the FPGA's side
    input  wire        uart_rx,       // A14
    output wire        uart_tx,       // B14

    output wire [2:0]  led,           // high = lit
    inout  wire [25:0] gpio           // header J1
);

    // ------------------------------------------------------------------
    // Clock: the same 100 MHz -> 96 MHz MMCM the receiver uses, so the
    // check covers the route from the clock pin to the MMCM as well.
    // ------------------------------------------------------------------
    wire clk_ibuf, clk_fb, clk96_unbuf, clk96, mmcm_locked;

    IBUF u_clk_ibuf (.I(clk_100m), .O(clk_ibuf));

    MMCME2_BASE #(
        .CLKIN1_PERIOD   (10.000),   // 100 MHz
        .CLKFBOUT_MULT_F (48.000),   // VCO = 100 / 5 * 48 = 960 MHz
        .DIVCLK_DIVIDE   (5),
        .CLKOUT0_DIVIDE_F(10.000)    // 96 MHz
    ) u_mmcm (
        .CLKIN1   (clk_ibuf),
        .CLKFBIN  (clk_fb),
        .CLKFBOUT (clk_fb),
        .CLKOUT0  (clk96_unbuf),
        .CLKOUT1  (), .CLKOUT2(), .CLKOUT3(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKFBOUTB(),
        .LOCKED   (mmcm_locked),
        .PWRDWN   (1'b0),
        .RST      (rst_btn)
    );

    BUFG u_bufg96 (.I(clk96_unbuf), .O(clk96));

    // ------------------------------------------------------------------
    // AFE: LVDS drivers at idle, LVDS receivers (termination set in the XDC)
    // ------------------------------------------------------------------
`include "afe_polarity.svh"
    wire [3:0] miso1, miso2;

    for (genvar p = 0; p < 4; p++) begin : g_afe
        OBUFDS u_csn  (.I(1'b1 ^ AFE_INV_CSN[p]),  .O(afe_csn_p[p]),  .OB(afe_csn_n[p]));
        OBUFDS u_sclk (.I(1'b0 ^ AFE_INV_SCLK[p]), .O(afe_sclk_p[p]), .OB(afe_sclk_n[p]));
        OBUFDS u_mosi (.I(1'b0 ^ AFE_INV_MOSI[p]), .O(afe_mosi_p[p]), .OB(afe_mosi_n[p]));
        IBUFDS u_miso1 (.I(afe_miso1_p[p]), .IB(afe_miso1_n[p]), .O(miso1[p]));
        IBUFDS u_miso2 (.I(afe_miso2_p[p]), .IB(afe_miso2_n[p]), .O(miso2[p]));
    end

    // ------------------------------------------------------------------
    // Bidirectional pins: a real three-state buffer, held high impedance
    // ------------------------------------------------------------------
    localparam int N_BIDIR = 1 + 4 + 1 + 3 + 4 + 1 + 4 + 1 + 26;   // 45

    wire [N_BIDIR-1:0] bidir_in;

    for (genvar i = 0; i < 4; i++) begin : g_dq
        IOBUF u_qspi (.I(1'b0), .T(1'b1), .O(bidir_in[i]),      .IO(qspi_dq[i]));
        IOBUF u_buf  (.I(1'b0), .T(1'b1), .O(bidir_in[4 + i]),  .IO(buf_io[i]));
        IOBUF u_sd   (.I(1'b0), .T(1'b1), .O(bidir_in[8 + i]),  .IO(sd_dat[i]));
    end
    for (genvar i = 1; i < 4; i++) begin : g_sdio
        IOBUF u_sdio (.I(1'b0), .T(1'b1), .O(bidir_in[11 + i]), .IO(sdio_d[i]));
    end
    IOBUF u_qspi_cs (.I(1'b0), .T(1'b1), .O(bidir_in[15]), .IO(qspi_cs_n));
    IOBUF u_ready   (.I(1'b0), .T(1'b1), .O(bidir_in[16]), .IO(esp_ready));
    IOBUF u_sd_cmd  (.I(1'b0), .T(1'b1), .O(bidir_in[17]), .IO(sd_cmd));
    IOBUF u_sync    (.I(1'b0), .T(1'b1), .O(bidir_in[18]), .IO(imu_sync));
    for (genvar i = 0; i < 26; i++) begin : g_gpio
        IOBUF u_gpio (.I(1'b0), .T(1'b1), .O(bidir_in[19 + i]), .IO(gpio[i]));
    end

    // ------------------------------------------------------------------
    // Single-ended outputs at idle
    // ------------------------------------------------------------------
    assign qspi_sclk = 1'b0;
    assign buf_clk   = 1'b0;
    assign buf_cs_n  = 2'b11;
    assign sd_clk    = 1'b0;
    assign sens_sclk = 1'b0;
    assign sens_mosi = 1'b0;
    assign imu_cs_n  = 1'b1;
    assign mag_cs_n  = 1'b1;
    assign uart_tx   = 1'b1;

    // ------------------------------------------------------------------
    // LEDs: [0] MMCM locked, [1] heartbeat, [2] parity of every input
    // ------------------------------------------------------------------
    reg [26:0] beat = 27'd0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] parity = 2'b00;

    wire parity_now = ^{miso1, miso2, conn_sel, sd_cd_n, imu_miso, mag_miso,
                        imu_int1, mag_int, uart_rx, bidir_in};

    always @(posedge clk96) begin
        beat   <= beat + 27'd1;
        parity <= {parity[0], parity_now};
    end

    assign led = {parity[1], beat[26], mmcm_locked};

endmodule

`default_nettype wire
