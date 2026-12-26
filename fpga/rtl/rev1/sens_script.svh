// ============================================================================
// sens_script.svh -- what sens_reader says to the two sensor chips.
// ----------------------------------------------------------------------------
// Every register number and value the reader uses is in this file, so that a
// value found wrong on the bench is corrected here without touching the logic.
// It is included inside the module body of sens_reader.sv.
//
// The values come from docs/rev1/datasheets/imu.md (ICM-42688-P, "Proposed
// start-up list" and "Sample read") and docs/rev1/datasheets/mag.md
// (MMC5983MA, "Proposed start-up list" and "Per-sample sequence").
//
// One entry is 30 bits:
//
//     [29:28] kind     WAIT, WRITE, CHECK (read one register and compare), END
//     [27:26] cond     ALWAYS, or only with imu_clkin_en set (IF_CLKIN), or only
//                      with it clear (IF_NOCLK)
//     [25]    id       CHECK only: this read is the identity; store the byte and
//                      set the device's id_ok. Without it the read has no
//                      effect beyond what the chip does on being read.
//     [24]    oe       WRITE only: once this transfer is over, the FPGA may
//                      drive the IMU's pin 9 (imu_sync_oe)
//     [23:16] reg      register address, without the read bit
//     [15:0]  data     WAIT: microseconds.  WRITE: value in [7:0].
//                      CHECK: mask in [15:8], expected value in [7:0].
//
// PIN 9. After power-up and after a soft reset it is the IMU's INT2 OUTPUT, so
// the FPGA must not drive it yet. The prologue makes it an input (INTF_CONFIG5:
// FSYNC, or CLKIN for the external clock), goes back to bank 0, and only that
// last write carries the oe flag. It is in the prologue so that it also happens
// when the IMU is not enabled.
//
// Where the datasheet gives a minimum wait, the table gives at least half as
// much again (mostly double or more), so that no chip is run at the limit.
//
// The table is read through a function with a case statement, which Vivado
// turns into a small ROM in lookup tables.
// ============================================================================

localparam [1:0] K_WAIT = 2'd0, K_WRITE = 2'd1, K_CHECK = 2'd2, K_END = 2'd3;
localparam [1:0] ALWAYS = 2'd0, IF_CLKIN = 2'd1, IF_NOCLK = 2'd2;

// Where each list starts. Every list ends in an END entry.
localparam [5:0] L_IMU_PROLOGUE = 6'd0;     // run on every init_go, IMU enabled or not
localparam [5:0] L_IMU_MAIN     = 6'd11;    // run when imu_en
localparam [5:0] L_MAG_MAIN     = 6'd24;    // run when mag_en
localparam [5:0] L_IMU_AFTER    = 6'd35;    // after every IMU sample read (empty)
localparam [5:0] L_MAG_AFTER    = 6'd36;    // after every magnetometer sample read

// The sample reads: first register and number of bytes.
localparam [6:0] IMU_SMP_REG = 7'h1D;       // TEMP_DATA1 .. GYRO_DATA_Z0 (imu.md, "Sample read")
localparam [3:0] IMU_SMP_N   = 4'd14;
localparam [6:0] MAG_SMP_REG = 7'h00;       // Xout0 .. XYZout2 (mag.md, "Sample layout")
localparam [3:0] MAG_SMP_N   = 4'd7;

function automatic [29:0] sens_wait(input [15:0] us);
    sens_wait = {K_WAIT, ALWAYS, 2'b00, 8'h00, us};
endfunction
function automatic [29:0] sens_write(input [7:0] r, input [7:0] v);
    sens_write = {K_WRITE, ALWAYS, 2'b00, r, 8'h00, v};
endfunction
function automatic [29:0] sens_end(input dummy);
    sens_end = {K_END, ALWAYS, 2'b00, 8'h00, 16'h0000};
endfunction

function automatic [29:0] sens_rom(input [5:0] a);
    case (a)
        // ---- IMU prologue (imu.md steps 1-6, then pin 9) -------------------
        6'd0:  sens_rom = sens_wait(16'd2000);                  // power-up: needs 1 ms, given 2
        6'd1:  sens_rom = sens_write(8'h76, 8'h00);             // REG_BANK_SEL: bank 0
        6'd2:  sens_rom = sens_write(8'h11, 8'h01);             // DEVICE_CONFIG: soft reset
        6'd3:  sens_rom = sens_wait(16'd2000);                  // no access for 1 ms after reset, given 2
        6'd4:  sens_rom = sens_write(8'h76, 8'h00);             // REG_BANK_SEL: bank 0
        6'd5:  sens_rom = sens_write(8'h4C, 8'h33);             // INTF_CONFIG0: I2C off, big-endian
        6'd6:  sens_rom = sens_write(8'h76, 8'h01);             // REG_BANK_SEL: bank 1
        6'd7:  sens_rom = {K_WRITE, IF_NOCLK, 2'b00, 8'h7B, 16'h0002};   // INTF_CONFIG5: pin 9 = FSYNC input
        6'd8:  sens_rom = {K_WRITE, IF_CLKIN, 2'b00, 8'h7B, 16'h0004};   // INTF_CONFIG5: pin 9 = CLKIN input
        6'd9:  sens_rom = {K_WRITE, ALWAYS,   2'b01, 8'h76, 16'h0000};   // bank 0; now drive pin 9
        6'd10: sens_rom = sens_end(1'b0);

        // ---- IMU set-up (imu.md steps 7-17, external clock section) --------
        6'd11: sens_rom = {K_CHECK, ALWAYS, 2'b10, 8'h75, 16'hFF47};     // WHO_AM_I: 47
        6'd12: sens_rom = {K_CHECK, ALWAYS, 2'b00, 8'h2D, 16'h1010};     // INT_STATUS: reset done (bit 4)
        6'd13: sens_rom = sens_write(8'h14, 8'h03);             // INT_CONFIG: INT1 pulsed, push-pull, high
        6'd14: sens_rom = sens_write(8'h64, 8'h00);             // INT_CONFIG1: required fix, 100 us pulse
        6'd15: sens_rom = sens_write(8'h62, 8'h00);             // FSYNC_CONFIG: no FSYNC tag
        6'd16: sens_rom = sens_write(8'h4F, 8'h06);             // GYRO_CONFIG0: 2000 dps, 1 kHz
        6'd17: sens_rom = sens_write(8'h50, 8'h06);             // ACCEL_CONFIG0: 16 g, 1 kHz
        6'd18: sens_rom = {K_WRITE, IF_CLKIN, 2'b00, 8'h4D, 16'h0095};   // INTF_CONFIG1: external clock required
        6'd19: sens_rom = sens_write(8'h65, 8'h08);             // INT_SOURCE0: data ready to INT1
        6'd20: sens_rom = sens_write(8'h4E, 8'h0F);             // PWR_MGMT0: both sensors, low noise
        6'd21: sens_rom = sens_wait(16'd1000);                  // no register writes for 200 us, given 1 ms
        6'd22: sens_rom = sens_wait(16'd50000);                 // sensors settle, 50 ms
        6'd23: sens_rom = sens_end(1'b0);

        // ---- magnetometer set-up (mag.md steps 1-10) -----------------------
        6'd24: sens_rom = sens_wait(16'd20000);                 // power-up, 20 ms
        6'd25: sens_rom = sens_write(8'h0A, 8'h80);             // Internal control 1: software reset
        6'd26: sens_rom = sens_wait(16'd15000);                 // 15 ms after reset
        6'd27: sens_rom = {K_CHECK, ALWAYS, 2'b10, 8'h2F, 16'hFF30};     // Product ID 1: 30
        6'd28: sens_rom = sens_write(8'h09, 8'h08);             // Internal control 0: one SET
        6'd29: sens_rom = sens_wait(16'd1000);                  // 1 ms after SET
        6'd30: sens_rom = sens_write(8'h0A, 8'h01);             // Internal control 1: BW 01
        6'd31: sens_rom = sens_write(8'h08, 8'h03);             // Status: clear old done flags
        6'd32: sens_rom = sens_write(8'h09, 8'h24);             // Internal control 0: Auto_SR, INT enable
        6'd33: sens_rom = sens_write(8'h0B, 8'hBD);             // Internal control 2: 100 Hz continuous,
                                                                //   SET every 100. Starts sampling.
        6'd34: sens_rom = sens_end(1'b0);

        // ---- after every sample read ---------------------------------------
        6'd35: sens_rom = sens_end(1'b0);                       // IMU: INT1 is pulsed, nothing to do
        6'd36: sens_rom = sens_write(8'h08, 8'h01);             // magnetometer: clear INT (Meas_M_Done)
        default: sens_rom = sens_end(1'b0);
    endcase
endfunction
