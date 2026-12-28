// ============================================================================
// tb_hdemg_rev1_pincheck.sv -- the pin-check top is safe to load.
// ----------------------------------------------------------------------------
// The pin-check bitstream is built to be judged by Vivado, not to run, but a
// bitstream that exists gets loaded sooner or later. This checks the claim in
// its header: every output idles, every shared pin is high impedance, and it
// stays that way whatever the inputs do.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_hdemg_rev1_pincheck;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg        rst_btn = 1'b1;
    reg  [3:0] miso1 = 4'h0, miso2 = 4'h0, conn_sel = 4'h0;
    reg        sd_cd_n = 1'b1, imu_miso = 1'b0, mag_miso = 1'b0;
    reg        imu_int1 = 1'b0, mag_int = 1'b0, uart_rx = 1'b1;

    wire [3:0]  csn_p, csn_n, sclk_p, sclk_n, mosi_p, mosi_n;
    wire        qspi_sclk, qspi_cs_n, esp_ready;
    wire [3:0]  qspi_dq, buf_io, sd_dat;
    wire [3:1]  sdio_d;
    wire        buf_clk, sd_clk, sd_cmd;
    wire [1:0]  buf_cs_n;
    wire        sens_sclk, sens_mosi, imu_cs_n, mag_cs_n, imu_sync, uart_tx;
    wire [2:0]  led;
    wire [25:0] gpio;

    // The checks look at the connector, where crossed pairs are straight again.
`include "afe_polarity.svh"
    wire [3:0]  d_csn_p, d_csn_n, d_sclk_p, d_sclk_n, d_mosi_p, d_mosi_n;
    assign csn_p  = d_csn_p  ^ AFE_INV_CSN,  csn_n  = d_csn_n  ^ AFE_INV_CSN;
    assign sclk_p = d_sclk_p ^ AFE_INV_SCLK, sclk_n = d_sclk_n ^ AFE_INV_SCLK;
    assign mosi_p = d_mosi_p ^ AFE_INV_MOSI, mosi_n = d_mosi_n ^ AFE_INV_MOSI;

    hdemg_rev1_pincheck_top dut (
        .clk_100m(clk), .rst_btn(rst_btn),
        .afe_csn_p(d_csn_p), .afe_csn_n(d_csn_n),
        .afe_sclk_p(d_sclk_p), .afe_sclk_n(d_sclk_n),
        .afe_mosi_p(d_mosi_p), .afe_mosi_n(d_mosi_n),
        .afe_miso1_p(miso1), .afe_miso1_n(~miso1),
        .afe_miso2_p(miso2), .afe_miso2_n(~miso2),
        .conn_sel(conn_sel),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n), .qspi_dq(qspi_dq),
        .esp_ready(esp_ready), .sdio_d(sdio_d),
        .buf_clk(buf_clk), .buf_cs_n(buf_cs_n), .buf_io(buf_io),
        .sd_clk(sd_clk), .sd_cmd(sd_cmd), .sd_dat(sd_dat), .sd_cd_n(sd_cd_n),
        .sens_sclk(sens_sclk), .sens_mosi(sens_mosi),
        .imu_cs_n(imu_cs_n), .mag_cs_n(mag_cs_n),
        .imu_miso(imu_miso), .mag_miso(mag_miso),
        .imu_int1(imu_int1), .mag_int(mag_int), .imu_sync(imu_sync),
        .uart_rx(uart_rx), .uart_tx(uart_tx),
        .led(led), .gpio(gpio));

    // A weak driver on every shared pin, as a pull resistor would be. A pin
    // that follows it both ways is not being driven by the FPGA; reading
    // plain z would not tell a 0 from a 1 the FPGA drives through it.
    reg pull = 1'b0;
    wire [44:0] shared = {gpio, imu_sync, sd_cmd, esp_ready, qspi_cs_n, sdio_d,
                          sd_dat, buf_io, qspi_dq};

    assign (weak1, weak0) qspi_cs_n = pull, esp_ready = pull, sd_cmd = pull,
                          imu_sync = pull;
    assign (weak1, weak0) qspi_dq = {4{pull}}, buf_io = {4{pull}},
                          sd_dat = {4{pull}}, sdio_d = {3{pull}},
                          gpio = {26{pull}};

    integer errors = 0;

    task automatic check(input bit ok, input string what);
        if (!ok) begin
            errors = errors + 1;
            $display("FAIL: %s at %0t", what, $time);
        end
    endtask

    task automatic check_idle;
        check(csn_p  === 4'hF && csn_n  === 4'h0, "AFE chip selects idle high");
        check(sclk_p === 4'h0 && sclk_n === 4'hF, "AFE clocks idle low");
        check(mosi_p === 4'h0 && mosi_n === 4'hF, "AFE MOSI idle low");
        check(qspi_sclk === 1'b0 && buf_clk === 1'b0 && sd_clk === 1'b0
              && sens_sclk === 1'b0, "single-ended clocks idle low");
        check(buf_cs_n === 2'b11 && imu_cs_n === 1'b1 && mag_cs_n === 1'b1,
              "chip selects idle high");
        check(sens_mosi === 1'b0, "sensor MOSI idle low");
        check(uart_tx === 1'b1, "UART TX idle high");
        pull = 1'b1;
        #1 check(shared === {45{1'b1}}, "shared pins follow a pull-up");
        pull = 1'b0;
        #1 check(shared === {45{1'b0}}, "shared pins follow a pull-down");
    endtask

    reg led2_was;

    initial begin
        // In reset, with the clock tree down.
        #200 check_idle;
        check(led[0] === 1'b0, "locked LED dark in reset");

        rst_btn = 1'b0;
        #3000 check_idle;
        check(led[0] === 1'b1, "locked LED lit after the MMCM locks");

        // Every input moving; nothing may leave idle.
        repeat (64) begin
            #37 miso1 = $random; miso2 = $random; conn_sel = $random;
            sd_cd_n = $random; imu_miso = $random; mag_miso = $random;
            imu_int1 = $random; mag_int = $random; uart_rx = $random;
            #1 check_idle;
        end

        // The parity LED follows a single input, so the inputs are observed.
        miso1 = 4'h0; miso2 = 4'h0; conn_sel = 4'h0; sd_cd_n = 1'b0;
        imu_miso = 1'b0; mag_miso = 1'b0; imu_int1 = 1'b0; mag_int = 1'b0;
        uart_rx = 1'b0;
        #100 led2_was = led[2];
        check(led2_was === 1'b0, "parity LED dark with every input low");
        miso2[3] = 1'b1;
        #100 check(led[2] === 1'b1, "parity LED follows an AFE input");
        pull = 1'b1;                      // 45 shared pins rise: odd, so it flips
        #100 check(led[2] === 1'b0, "parity LED follows the shared pins");
        pull = 1'b0;

        if (errors == 0) $display("ALL CHECKS PASSED");
        else             $display("%0d CHECKS FAILED", errors);
        $finish;
    end

endmodule

`default_nettype wire
