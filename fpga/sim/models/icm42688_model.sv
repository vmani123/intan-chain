// ============================================================================
// icm42688_model.sv -- the IMU as docs/rev1/datasheets/imu.md describes it.
// ----------------------------------------------------------------------------
// A model that complains: every breach of the datasheet or of the shared-bus
// rule of DESIGN.md 5.6 prints a line starting MODEL ERROR and counts in
// `errors`. It was written from the same reading of the datasheet as the
// reader, so it proves the logic, not the assumptions.
//
//   * SPI mode 3 (the chip also takes mode 0; the board cannot, because the
//     clock is shared with the magnetometer, so a low idle clock is reported).
//   * Data out changes after a falling edge: unknown from the hold time to the
//     maximum delay, then valid. Released when not selected.
//   * Register file with reset values, banks 0 and 1, soft reset, the waits
//     after reset, after power-up and after PWR_MGMT0.
//   * INT1 is junk until INT_CONFIG makes it push-pull active high, then gives
//     100 us pulses at the programmed rate. With the external clock selected,
//     samples are counted off clock edges on pin 9.
//
// TSCALE multiplies every waiting time the chip demands, to match a testbench
// that scales the reader's waits. `speedup` divides the sample period.
//
// Sample n (from 1) has byte k = n*13 + k*19 + 0x40. Before the first sample
// the registers read 80 00 pairs, as the part does.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module icm42688_model #(
    parameter real TSCALE = 1.0
) (
    input  wire sclk,
    input  wire mosi,
    input  wire cs_n,
    input  wire other_cs_n,        // the magnetometer's select, to catch both at once
    output wire miso,
    output wire int1,
    input  wire sync_in            // pin 9, z when the FPGA does not drive it
);

    // ---- what the testbench may set and read -------------------------------
    reg     armed    = 1'b0;       // checks run only while set
    integer speedup  = 1;
    integer suppress = 0;          // number of interrupt pulses to swallow
    reg     bad_id   = 1'b0;
    // Set by the testbench across an init_go on a chip already set up: the
    // FPGA releases pin 9 before its soft reset reaches us. Cleared by the reset.
    reg     float_ok = 1'b0;

    integer errors = 0;
    integer n      = 0;            // samples produced
    integer torn   = 0;            // a sample arrived while one was being read
    integer pulses = 0;
    integer rq_n   = 0;            // sample reads seen
    integer rq [0:1023];           // sample number each read returned

    event       xfer_done;         // one per chip-select window
    reg         x_read;
    reg [7:0]   x_reg, x_data;
    integer     x_bytes;
    realtime    x_t_fall = 0, x_t_rise = 0;

    // ---- registers ---------------------------------------------------------
    reg [7:0] r0 [0:127];
    reg [7:0] r1 [0:127];
    reg [2:0] bank = 3'd0;

    realtime t_power = 0, t_quiet = 0, t_nowrite = 0, t_next = 0, t_int_end = 0;
    realtime t_sclk_edge = 0, t_rise = 0, t_fall = 0, t_cs_edge = 0, t_sync = 0;
    integer  edges = 0;
    reg      pulse = 1'b0, junk = 1'b0, sync_lost = 1'b0;

    task automatic complain(input [8*80-1:0] what);
        begin
            errors = errors + 1;
            $display("MODEL ERROR imu @%0t: %0s", $realtime, what);
        end
    endtask

    reg       miso_r = 1'bz;
    assign    miso = miso_r;
    reg       sel = 1'b0;
    reg       reading_sample = 1'b0;
    reg       was_running = 1'b0;

    task automatic reset_regs;
        integer i;
        begin
            for (i = 0; i < 128; i = i + 1) begin r0[i] = 8'h00; r1[i] = 8'h00; end
            r0['h2D] = 8'h10;
            r0['h4C] = 8'h30;  r0['h4D] = 8'h91;  r0['h4F] = 8'h06;  r0['h50] = 8'h06;
            r0['h51] = 8'h16;  r0['h52] = 8'h11;  r0['h53] = 8'h0D;  r0['h62] = 8'h10;
            r0['h64] = 8'h10;  r0['h65] = 8'h10;  r0['h75] = 8'h47;
            for (i = 'h1D; i <= 'h2A; i = i + 1) r0[i] = ((i - 'h1D) % 2 == 0) ? 8'h80 : 8'h00;
            r1['h7A] = 8'h83;
            bank = 3'd0;
            pulse = 1'b0;
            edges = 0;
            float_ok = 1'b0;
        end
    endtask

    // Power applied again: registers, sample counter and the books are cleared.
    task automatic power_on;
        begin
            reset_regs;
            n = 0; torn = 0; pulses = 0; rq_n = 0; suppress = 0; bad_id = 1'b0;
            t_power = $realtime; t_quiet = 0;
            sel = 1'b0; miso_r = 1'bz; reading_sample = 1'b0; x_t_rise = 0; was_running = 1'b0; t_nowrite = 0;
        end
    endtask

    initial reset_regs;

    // ---- sampling ----------------------------------------------------------
    wire running  = (r0['h4E][3:0] == 4'hF);
    wire ext_mode = r0['h4D][2] && (r1['h7B][2:1] == 2'b10);

    function automatic integer odr_hz(input [3:0] code);
        case (code)
            4'h1: odr_hz = 32000;  4'h2: odr_hz = 16000;  4'h3: odr_hz = 8000;
            4'h4: odr_hz = 4000;   4'h5: odr_hz = 2000;   4'h6: odr_hz = 1000;
            4'h7: odr_hz = 200;    4'h8: odr_hz = 100;    4'h9: odr_hz = 50;
            default: odr_hz = 1000;
        endcase
    endfunction


    task automatic new_sample;
        integer k;
        begin
            n = n + 1;
            if (reading_sample) torn = torn + 1;
            for (k = 0; k < 14; k = k + 1) r0['h1D + k] = 8'(n * 13 + k * 19 + 'h40);
            r0['h2D][3] = 1'b1;
            if (r0['h65][3]) begin
                if (suppress > 0) suppress = suppress - 1;
                else begin
                    if (r0['h64][4]) complain("interrupt used with INT_CONFIG1 bit 4 still set");
                    pulse     = 1'b1;
                    pulses    = pulses + 1;
                    t_int_end = $realtime + 100000.0;
                end
            end
        end
    endtask

    always #50 begin
        if (pulse && $realtime >= t_int_end) pulse = 1'b0;
        if (running && !was_running) begin
            t_next = $realtime + 1.0e9 / odr_hz(r0['h4F][3:0]) / speedup;
            edges  = 0;
        end
        was_running = running;
        if (running && !ext_mode && $realtime >= t_next) begin
            new_sample;
            t_next = t_next + 1.0e9 / odr_hz(r0['h4F][3:0]) / speedup;
        end
        if (armed && running && ext_mode && !sync_lost && $realtime - t_sync > 70000.0) begin
            sync_lost = 1'b1;
            complain("external clock on pin 9 stopped");
        end
    end

    // Pin 9 itself. While it is INT2 it is an output of this chip: the FPGA
    // must not drive it. Once it is an input it must not be left floating (the
    // limit allows for the one bus transfer between the register write and the
    // FPGA turning its driver on).
    wire     pin9_input  = (r1['h7B][2:1] != 2'b00);
    realtime t_float     = 0;
    reg      was_float   = 1'b0, told_float = 1'b0, told_fight = 1'b0;

    always #50 begin
        if (armed && !pin9_input && sync_in !== 1'bz) begin
            if (!told_fight) complain("pin 9 driven while it is still the INT2 output");
            told_fight = 1'b1;
        end else told_fight = 1'b0;
        if (armed && pin9_input && !float_ok && sync_in === 1'bz) begin
            if (!was_float) t_float = $realtime;
            was_float = 1'b1;
            if (!told_float && $realtime - t_float > 25000.0) begin
                told_float = 1'b1;
                complain("pin 9 is an input and nobody drives it");
            end
        end else begin
            was_float = 1'b0; told_float = 1'b0;
        end
    end

    always @(posedge sync_in) begin
        t_sync    = $realtime;
        sync_lost = 1'b0;
        if (running && ext_mode) begin
            edges = edges + 1;
            if (edges >= 32000 / odr_hz(r0['h4F][3:0]) / speedup) begin
                edges = 0;
                new_sample;
            end
        end
    end

    // INT1: meaningless until the set-up makes it push-pull and active high.
    always #3700 junk = !junk;
    assign int1 = (r0['h14][1:0] == 2'b11) ? pulse : junk;

    // ---- register writes -----------------------------------------------------
    task automatic put(input [6:0] a, input [7:0] d, input [7:0] mask, input [7:0] resv);
        begin
            if ((d & ~mask) !== resv) complain("reserved bits not at their reset value");
            if (bank == 3'd1) r1[a] = d; else r0[a] = d;
        end
    endtask

    task automatic do_write(input [6:0] a, input [7:0] d);
        begin
            if (a == 7'h76) begin
                if (d[7:3] !== 5'd0) complain("REG_BANK_SEL reserved bits");
                bank = d[2:0];
            end else if (bank == 3'd0) begin
                case (a)
                    7'h11: begin
                        put(a, d, 8'h11, 8'h00);
                        if (d[4]) complain("DEVICE_CONFIG selects SPI mode 1/2");
                        if (d[0]) begin
                            reset_regs;
                            t_quiet = $realtime + 1.0e6 * TSCALE;
                        end
                    end
                    7'h14: begin
                        put(a, d, 8'h3F, 8'h00);
                        if (d[4]) complain("INT2 made push-pull while the FPGA drives pin 9");
                    end
                    7'h4C: begin
                        put(a, d, 8'hF3, 8'h00);
                        if (d[1:0] == 2'b10) complain("INTF_CONFIG0 turns SPI off");
                    end
                    7'h4D: begin
                        put(a, d, 8'h0F, 8'h90);
                        if (d[2] && $realtime - t_sync > 40000.0)
                            complain("external clock required but none on pin 9");
                    end
                    7'h4E: begin
                        put(a, d, 8'h3F, 8'h00);
                        t_nowrite = $realtime + 200000.0 * TSCALE;
                    end
                    7'h4F: put(a, d, 8'hEF, 8'h00);
                    7'h50: put(a, d, 8'hEF, 8'h00);
                    7'h51: put(a, d, 8'hEF, 8'h10);
                    7'h52: put(a, d, 8'hFF, 8'h00);
                    7'h53: put(a, d, 8'hFE, 8'h01);
                    7'h62: put(a, d, 8'h73, 8'h00);
                    7'h63: put(a, d, 8'h3F, 8'h00);
                    7'h64: put(a, d, 8'h70, 8'h00);
                    7'h65: put(a, d, 8'h7F, 8'h00);
                    default: complain("write to a read-only or undocumented register");
                endcase
            end else if (bank == 3'd1 && a == 7'h7B) begin
                put(a, d, 8'h06, 8'h00);
            end else if (bank == 3'd1 && a == 7'h7A) begin
                put(a, d, 8'h42, 8'h81);
            end else begin
                complain("write to a read-only or undocumented register");
            end
        end
    endtask

    // ---- the SPI slave -------------------------------------------------------

    integer   bits = 0;
    reg [7:0] sh = 8'h00, out = 8'h00;
    reg       rw = 1'b0;
    reg [6:0] adr = 7'd0, adr0 = 7'd0;
    reg [7:0] snap [0:13];
    integer   n_snap = 0;

    function automatic [7:0] rd(input [6:0] a);
        begin
            if (a == 7'h76) rd = {5'd0, bank};
            else if (bank == 3'd1) rd = r1[a];
            else if (a >= 7'h1D && a <= 7'h2A) rd = snap[a - 7'h1D];
            else if (a == 7'h75 && bad_id) rd = 8'h12;
            else rd = r0[a];
        end
    endfunction

    always @(cs_n) begin : select
        integer k;
        if (armed && cs_n !== 1'b0 && cs_n !== 1'b1) complain("chip select is unknown");
        if (cs_n === 1'b0 && armed && !sel) begin
            sel = 1'b1;
            if (sclk !== 1'b1) complain("clock not high when chip select fell (mode 3)");
            if (other_cs_n !== 1'b1) complain("both chips selected");
            if (x_t_rise > 0 && $realtime - x_t_rise < 999.0) complain("chip select high for under 1 us");
            if ($realtime - t_power < 1.0e6 * TSCALE) complain("access within 1 ms of power-up");
            if ($realtime < t_quiet) complain("access during the wait after soft reset");
            x_t_fall  = $realtime;
            t_cs_edge = $realtime;
            bits      = 0;
            rw        = 1'b0;
            t_rise    = 0;
            t_fall    = 0;
            for (k = 0; k < 14; k = k + 1) snap[k] = r0['h1D + k];
            n_snap = n;
        end else if (cs_n === 1'b1 && sel && !armed) begin
            sel = 1'b0;                 // cut off by the testbench's own reset
            miso_r <= 1'bz;
        end else if (cs_n === 1'b1 && sel) begin
            sel       = 1'b0;
            t_cs_edge = $realtime;
            x_t_rise  = $realtime;
            reading_sample = 1'b0;
            miso_r <= #28 1'bz;
            if (sclk !== 1'b1) complain("clock not high when chip select rose");
            if ($realtime - t_rise < 18.0) complain("chip select hold time");
            if (bits % 8 != 0 || bits < 16) complain("transfer is not a whole number of bytes");
            x_read  = rw;
            x_reg   = {1'b0, adr0};
            x_bytes = bits / 8;
            if (!rw && x_bytes != 2) complain("a write must be exactly two bytes");
            if (!rw && bits % 8 == 0) begin
                if (x_t_fall < t_nowrite) complain("register write within 200 us of PWR_MGMT0");
                do_write(adr0, x_data);
            end
            if (rw && adr0 == 7'h1D && bank == 3'd0) begin
                rq[rq_n % 1024] = n_snap;
                rq_n = rq_n + 1;
            end
            if (rw && bank == 3'd0 && adr0 <= 7'h2D && adr0 + x_bytes - 2 >= 7'h2D) r0['h2D] = 8'h00;
            -> xfer_done;
        end
    end

    always @(sclk) begin
        if (armed && sclk !== 1'b0 && sclk !== 1'b1) complain("clock is unknown");
        t_sclk_edge = $realtime;
        if (sel && sclk === 1'b1) begin
            if (t_rise > 0 && $realtime - t_rise < 41.6) complain("bus clock above 24 MHz");
            if ($realtime - t_fall < 17.0) complain("clock low time");
            t_rise = $realtime;
            if (mosi !== 1'b0 && mosi !== 1'b1 && (!rw || bits < 8)) complain("data in is unknown");
            sh   = {sh[6:0], mosi};
            bits = bits + 1;
            if (bits == 8) begin
                rw   = sh[7];
                adr0 = sh[6:0];
                adr  = sh[6:0];
                if (rw && adr0 >= 7'h1D && adr0 <= 7'h2A) reading_sample = 1'b1;
            end else if (bits == 16) begin
                x_data = sh;
            end
            if (rw && bits % 8 == 0) begin
                out = rd(adr);
                if (bits >= 16) x_data = rd(adr - 7'd1);
                adr = adr + 7'd1;
            end
        end else if (sel && sclk === 1'b0) begin
            if (t_rise == 0 && $realtime - x_t_fall < 39.0) complain("chip select setup time");
            if (t_rise > 0 && $realtime - t_rise < 17.0) complain("clock high time");
            t_fall = $realtime;
            if (rw && bits >= 8) begin
                miso_r <= #3.5 1'bx;
                miso_r <= #21.5 out[7 - (bits % 8)];
            end
        end
    end

    // The shared data line must not move while the clock is high, selected or
    // not, nor together with a clock or chip-select edge.
    always @(mosi) begin
        #0.1;
        if (armed && (sclk !== 1'b0 || $realtime - t_sclk_edge < 5.0 || $realtime - t_cs_edge < 5.0))
            complain("data line changed while the clock was high or at an edge");
    end

endmodule

`default_nettype wire
