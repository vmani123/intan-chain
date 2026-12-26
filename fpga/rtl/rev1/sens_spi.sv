// ============================================================================
// sens_spi.sv -- one transfer on the sensors' shared SPI bus.
// ----------------------------------------------------------------------------
// Used by sens_reader. One `go` makes one chip-select window of `nbytes` bytes
// to one of the two chips: byte 0 is `b0` (read flag and address), byte 1 is
// `b1` (write data), later bytes go out as zeros. Every byte that comes back is
// reported with its position.
//
// WHY THE TIMING LOOKS LIKE THIS. The two chips share the clock and data-out
// lines, and those are also both chips' I2C pins. A chip whose select is high
// may read a data edge while the clock is high as an I2C start or stop. So:
//
//   * SPI mode 3: the clock idles high.
//   * MOSI changes only MOSI_DLY clocks after a falling clock edge, so never
//     while the clock is high and never together with a clock or chip-select
//     edge, whatever the skew between pads.
//   * When idle, MOSI keeps the last bit it sent. It is not returned to 0.
//
//   chip select low, half a period, clock low ... high, ... , last rising edge,
//   half a period, chip select high, one full period, done.
//
// WHERE MISO IS SAMPLED. In mode 3 a chip changes its data after the falling
// edge, so the value is steady for the whole high half. It is taken in the last
// clock of the high half, which is the latest point before the chip is allowed
// to change it: the chip's output delay (50 ns at most), the trace and the
// flip-flops on the two pads all have nearly a whole period to happen in. At
// 1 MHz any point in the high half would work; the last one has the most room.
// The input is used directly, after the pad flip-flop of the board top: it only
// moves just after a falling edge that this module made, far from the sample.
//
// A reset in the middle of a transfer raises the clock and clears MOSI in the
// same clock, which breaks the MOSI rule once. The set-up lists begin with a
// software reset of both chips, which undoes anything that could have caused.
// ============================================================================

`default_nettype none

module sens_spi #(
    parameter int SCLK_DIV = 48,           // half a bus-clock period, in clocks
    parameter int MOSI_DLY = 4             // clocks from a falling edge to the MOSI change
) (
    input  wire       clk,
    input  wire       rst_n,

    input  wire       go,                  // strobe, only while idle
    input  wire       dev,                 // 0 IMU, 1 magnetometer
    input  wire [3:0] nbytes,              // 1..15
    input  wire [7:0] b0,
    input  wire [7:0] b1,
    output reg        rx_valid,            // one clock per byte received
    output reg  [3:0] rx_idx,              // 0 = the byte that went with b0
    output reg  [7:0] rx_byte,
    output reg        done,                // chip select has been high for a full period

    output reg        sclk,
    output reg        mosi,
    output reg        imu_cs_n,
    output reg        mag_cs_n,
    input  wire       imu_miso,
    input  wire       mag_miso
);

    localparam int CW = $clog2(2 * SCLK_DIV);

    localparam [2:0] S_IDLE = 3'd0, S_SETUP = 3'd1, S_LOW = 3'd2,
                     S_HIGH = 3'd3, S_GAP   = 3'd4;

    reg [2:0]    state;
    reg [CW-1:0] cnt;
    reg          dev_q;
    reg [15:0]   sh_tx;
    reg [6:0]    sh_rx;
    reg [2:0]    bit_n;
    reg [3:0]    byte_n;
    reg [3:0]    len_q;

    wire half_end = (cnt == CW'(SCLK_DIV - 1));
    wire miso     = dev_q ? mag_miso : imu_miso;

    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            cnt      <= '0;
            dev_q    <= 1'b0;
            sh_tx    <= 16'd0;
            sh_rx    <= 7'd0;
            bit_n    <= 3'd0;
            byte_n   <= 4'd0;
            len_q    <= 4'd0;
            rx_valid <= 1'b0;
            rx_idx   <= 4'd0;
            rx_byte  <= 8'd0;
            done     <= 1'b0;
            sclk     <= 1'b1;
            mosi     <= 1'b0;
            imu_cs_n <= 1'b1;
            mag_cs_n <= 1'b1;
        end else begin
            rx_valid <= 1'b0;
            done     <= 1'b0;
            cnt      <= cnt + 1'b1;
            case (state)
                S_IDLE: begin
                    cnt <= '0;
                    if (go) begin
                        dev_q    <= dev;
                        len_q    <= nbytes;
                        sh_tx    <= {b0, b1};
                        bit_n    <= 3'd0;
                        byte_n   <= 4'd0;
                        imu_cs_n <= dev;          // low only for device 0
                        mag_cs_n <= !dev;         // low only for device 1
                        state    <= S_SETUP;
                    end
                end
                S_SETUP: if (half_end) begin
                    cnt   <= '0;
                    sclk  <= 1'b0;
                    state <= S_LOW;
                end
                S_LOW: begin
                    if (cnt == CW'(MOSI_DLY - 1)) begin
                        mosi  <= sh_tx[15];
                        sh_tx <= {sh_tx[14:0], 1'b0};
                    end
                    if (half_end) begin
                        cnt   <= '0;
                        sclk  <= 1'b1;
                        state <= S_HIGH;
                    end
                end
                S_HIGH: if (half_end) begin
                    cnt   <= '0;
                    sh_rx <= {sh_rx[5:0], miso};
                    bit_n <= bit_n + 3'd1;
                    if (bit_n == 3'd7) begin
                        rx_valid <= 1'b1;
                        rx_byte  <= {sh_rx, miso};
                        rx_idx   <= byte_n;
                        byte_n   <= byte_n + 4'd1;
                    end
                    if (bit_n == 3'd7 && byte_n + 4'd1 == len_q) begin
                        imu_cs_n <= 1'b1;
                        mag_cs_n <= 1'b1;
                        state    <= S_GAP;
                    end else begin
                        sclk  <= 1'b0;
                        state <= S_LOW;
                    end
                end
                S_GAP: if (cnt == CW'(2 * SCLK_DIV - 1)) begin
                    done  <= 1'b1;
                    state <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
