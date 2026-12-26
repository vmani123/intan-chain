// ============================================================================
// mmc5983_model.sv -- the magnetometer as docs/rev1/datasheets/mag.md has it.
// ----------------------------------------------------------------------------
// A model that complains: every breach prints a line starting MODEL ERROR and
// counts in `errors`. Written from the same reading of the datasheet as the
// reader, so it proves the logic, not the assumptions.
//
//   * SPI mode 3, data out unknown from the hold time to 50 ns after a falling
//     edge, released when not selected.
//   * The four control registers are write-only: reading one returns 00 and is
//     reported.
//   * INT goes high at a measurement and STAYS high until Meas_M_Done is
//     written 1; no further edge until then. High impedance until enabled.
//   * Software reset and its wait, power-up wait.
//
// TSCALE multiplies the waiting times; `speedup` divides the sample period.
// Measurement n (from 1) has byte k = n*11 + k*37 + 0xC1, the two unused bits
// of byte 6 zero.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module mmc5983_model #(
    parameter real TSCALE = 1.0
) (
    input  wire sclk,
    input  wire mosi,
    input  wire cs_n,
    input  wire other_cs_n,        // the IMU's select
    output wire miso,
    output wire int_o
);

    reg     armed        = 1'b0;
    integer speedup      = 1;
    integer suppress     = 0;      // number of interrupt edges to swallow
    integer ignore_clear = 0;      // number of interrupt clears to swallow
    reg     bad_id       = 1'b0;

    integer errors = 0;
    integer n      = 0;
    integer torn   = 0;
    integer rq_n   = 0;
    integer rq [0:1023];

    event       xfer_done;
    reg         x_read;
    reg [7:0]   x_reg, x_data;
    integer     x_bytes;
    realtime    x_t_fall = 0, x_t_rise = 0;

    reg [7:0] dat [0:6];
    reg [7:0] status = 8'h00, c0 = 8'h00, c1 = 8'h00, c2 = 8'h00, c3 = 8'h00;
    reg       pend = 1'b0;         // the interrupt latch

    realtime t_power = 0, t_quiet = 0, t_next = 0;
    realtime t_sclk_edge = 0, t_rise = 0, t_fall = 0, t_cs_edge = 0;

    task automatic complain(input [8*80-1:0] what);
        begin
            errors = errors + 1;
            $display("MODEL ERROR mag @%0t: %0s", $realtime, what);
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
            for (i = 0; i < 7; i = i + 1) dat[i] = 8'h00;
            status = 8'h00; c0 = 8'h00; c1 = 8'h00; c2 = 8'h00; c3 = 8'h00;
            pend = 1'b0;
        end
    endtask

    task automatic power_on;
        begin
            reset_regs;
            n = 0; torn = 0; rq_n = 0; suppress = 0; ignore_clear = 0; bad_id = 1'b0;
            t_power = $realtime; t_quiet = 0;
            sel = 1'b0; miso_r = 1'bz; reading_sample = 1'b0; x_t_rise = 0; was_running = 1'b0;
        end
    endtask

    initial reset_regs;

    wire running = c2[3] && (c2[2:0] != 3'd0);

    function automatic integer rate_hz(input [2:0] code);
        case (code)
            3'd1: rate_hz = 1;    3'd2: rate_hz = 10;   3'd3: rate_hz = 20;
            3'd4: rate_hz = 50;   3'd5: rate_hz = 100;  3'd6: rate_hz = 200;
            default: rate_hz = 1000;
        endcase
    endfunction


    always #50 begin : measure
        integer k;
        if (running && !was_running) t_next = $realtime + 1.0e9 / rate_hz(c2[2:0]) / speedup;
        was_running = running;
        if (running && $realtime >= t_next) begin
            t_next = t_next + 1.0e9 / rate_hz(c2[2:0]) / speedup;
            n = n + 1;
            if (reading_sample) torn = torn + 1;
            for (k = 0; k < 7; k = k + 1) dat[k] = 8'(n * 11 + k * 37 + 'hC1);
            dat[6] = dat[6] & 8'hFC;
            status[0] = 1'b1;
            if (c0[2] && !pend) begin
                if (suppress > 0) suppress = suppress - 1;
                else pend = 1'b1;
            end
        end
    end

    assign int_o = c0[2] ? pend : 1'bz;

    task automatic do_write(input [5:0] a, input [7:0] d);
        begin
            case (a)
                6'h08: begin
                    if (d[7:2] !== 6'd0) complain("status: reserved bits written");
                    if (d[0]) begin
                        if (pend && ignore_clear > 0) ignore_clear = ignore_clear - 1;
                        else begin status[0] = 1'b0; pend = 1'b0; end
                    end
                    if (d[1]) status[1] = 1'b0;
                end
                6'h09: begin
                    if (d[7]) complain("control 0: reserved bit");
                    if (d[0] && d[1]) complain("TM_M and TM_T together");
                    c0 = d & 8'h24;            // the other bits clear themselves
                end
                6'h0A: begin
                    if (d[6:5] !== 2'b00) complain("control 1: reserved bits");
                    if (d[7]) begin
                        reset_regs;
                        t_quiet = $realtime + 10.0e6 * TSCALE;
                    end else c1 = d;
                end
                6'h0B: begin
                    c2 = d;
                    if (d[7] && !(c0[5] && d[3])) complain("periodic SET without Auto_SR_en and Cmm_en");
                end
                6'h0C: begin
                    if ((d & 8'hB9) !== 8'h00) complain("control 3: reserved bits");
                    c3 = d;
                end
                default: complain("write to a read-only or undocumented register");
            endcase
        end
    endtask


    integer   bits = 0;
    reg [7:0] sh = 8'h00, out = 8'h00;
    reg       rw = 1'b0;
    reg [5:0] adr = 6'd0, adr0 = 6'd0;
    reg [7:0] snap [0:6];
    integer   n_snap = 0;

    task automatic fetch(input [5:0] a, output [7:0] v);
        begin
            v = 8'h00;
            if (a <= 6'h06)      v = snap[a];
            else if (a == 6'h07) v = 8'h60;
            else if (a == 6'h08) v = status;
            else if (a == 6'h2F) v = bad_id ? 8'h99 : 8'h30;
            else if (a >= 6'h09 && a <= 6'h0C) complain("read of a write-only control register");
        end
    endtask

    always @(cs_n) begin : select
        integer k;
        if (armed && cs_n !== 1'b0 && cs_n !== 1'b1) complain("chip select is unknown");
        if (cs_n === 1'b0 && armed && !sel) begin
            sel = 1'b1;
            if (sclk !== 1'b1) complain("clock not high when chip select fell (mode 3)");
            if (other_cs_n !== 1'b1) complain("both chips selected");
            if (x_t_rise > 0 && $realtime - x_t_rise < 999.0) complain("chip select high for under 1 us");
            if ($realtime - t_power < 10.0e6 * TSCALE) complain("access within 10 ms of power-up");
            if ($realtime < t_quiet) complain("access during the wait after software reset");
            x_t_fall  = $realtime;
            t_cs_edge = $realtime;
            bits      = 0;
            rw        = 1'b0;
            t_rise    = 0;
            t_fall    = 0;
            for (k = 0; k < 7; k = k + 1) snap[k] = dat[k];
            n_snap = n;
        end else if (cs_n === 1'b1 && sel && !armed) begin
            sel = 1'b0;                 // cut off by the testbench's own reset
            miso_r <= 1'bz;
        end else if (cs_n === 1'b1 && sel) begin
            sel       = 1'b0;
            t_cs_edge = $realtime;
            x_t_rise  = $realtime;
            reading_sample = 1'b0;
            miso_r <= #50 1'bz;
            if (sclk !== 1'b1) complain("clock not high when chip select rose");
            if ($realtime - t_rise < 8.0) complain("chip select hold time");
            if (bits % 8 != 0 || bits < 16) complain("transfer is not a whole number of bytes");
            x_read  = rw;
            x_reg   = {2'b00, adr0};
            x_bytes = bits / 8;
            if (!rw && bits % 8 == 0) do_write(adr0, x_data);
            if (rw && adr0 == 6'h00) begin
                rq[rq_n % 1024] = n_snap;
                rq_n = rq_n + 1;
            end
            -> xfer_done;
        end
    end

    always @(sclk) begin
        if (armed && sclk !== 1'b0 && sclk !== 1'b1) complain("clock is unknown");
        t_sclk_edge = $realtime;
        if (sel && sclk === 1'b1) begin
            if (t_rise > 0 && $realtime - t_rise < 100.0) complain("bus clock above 10 MHz");
            if ($realtime - t_fall < 40.0) complain("clock low time");
            t_rise = $realtime;
            if (mosi !== 1'b0 && mosi !== 1'b1 && (!rw || bits < 8)) complain("data in is unknown");
            sh   = {sh[6:0], mosi};
            bits = bits + 1;
            if (bits == 8) begin
                rw   = sh[7];
                adr0 = sh[5:0];
                adr  = sh[5:0];
                if (rw && adr0 <= 6'h06) reading_sample = 1'b1;
            end else if (bits == 16) begin
                x_data = sh;
            end
            // Fetch the next byte only if the reader goes on to clock it.
            if (rw && bits == 16) x_data = out;
        end else if (sel && sclk === 1'b0) begin
            if (t_rise == 0 && $realtime - x_t_fall < 6.0) complain("chip select setup time");
            if (t_rise > 0 && $realtime - t_rise < 40.0) complain("clock high time");
            t_fall = $realtime;
            if (rw && bits >= 8) begin
                if (bits % 8 == 0) begin
                    fetch(adr, out);
                    adr = adr + 6'd1;
                end
                miso_r <= #9 1'bx;
                miso_r <= #50 out[7 - (bits % 8)];
            end
        end
    end

    always @(mosi) begin
        #0.1;
        if (armed && (sclk !== 1'b0 || $realtime - t_sclk_edge < 5.0 || $realtime - t_cs_edge < 5.0))
            complain("data line changed while the clock was high or at an edge");
    end

endmodule

`default_nettype wire
