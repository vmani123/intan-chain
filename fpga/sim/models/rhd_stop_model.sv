`timescale 1ns/1ps
// ============================================================================
// rhd_stop_model.sv -- one headstage chip that stops driving at CS rising.
// ----------------------------------------------------------------------------
// One RHD2164 on one MISO line, carrying two data streams: module A after each
// SCLK rise, module B after each SCLK fall. Simulation only.
//
// It exists because the on-chip emulator keeps driving after chip select rises
// and so cannot show that module B's last bit is lost there. This model is the
// worst chip the datasheet allows: MISO is x from every clock edge until
// T_MISO later (no hold time is given), and x as soon as CS rises, with any bit
// still on its way cancelled.
//
// It also complains about breaches of the timing limits (p. 11), one sticky bit
// per rule in `breach`:
//   0 tCS1    CS fall to first SCLK rise        >= 20.8 ns
//   1 tCS2    last SCLK fall to CS rise         >= 20.8 ns
//   2 tCSOFF  CS high time                      >= 154 ns
//   3 tCYCLE  CS fall to CS fall                >= 950 ns
//   4 tSCLK   rise to rise within a transfer    >= 41.6 ns
//   5 tSCLKH  SCLK high time                    >= 20.8 ns
//   6 tSCLKL  SCLK low time between clocks      >= 20.8 ns
//   7 tMOSI   last MOSI change to SCLK rise     >= 10.4 ns
//   8 frame   not 16 rises, SCLK high at CS rise, a rise with CS high,
//             or MOSI unknown at a rise
//
// Written from the same reading of the datasheet as the design, so it proves
// the logic, not the reading.
// ============================================================================

`default_nettype none

module rhd_stop_model #(
    parameter int  CHIP    = 0,      // 0 or 1: changes the data, so swapped lines show
    parameter real T_MISO  = 12.0,   // ns, clock edge to valid data: the datasheet maximum
    parameter int  VERBOSE = 0       // 1: print each breach as it happens
) (
    input  wire        cs_n,
    input  wire        sclk,
    input  wire        mosi,
    input  wire        clr,          // rising edge: zero breach and n_cmd
    output wire        miso,         // x whenever the datasheet promises nothing
    output reg  [31:0] n_cmd,        // whole 16-bit commands taken since clr
    output reg  [8:0]  breach        // sticky, one bit per rule
);

    // ---------------- output: cancellable delay ----------------
    // Every event that changes what the pin should show steps `seq`. A delayed
    // bit drives the pin only if no later event has happened since it left.
    integer seq     = 0;
    integer seq_out = 0;
    reg     bit_out = 1'bx;

    assign miso = (cs_n === 1'b0 && seq_out == seq) ? bit_out : 1'bx;

    // ---------------- transfer state ----------------
    reg        open = 1'b0;          // CS fell and has not risen yet
    integer    n_rise = 0, n_fall = 0;
    reg [15:0] shift_in = 16'd0;
    reg [15:0] next_a = 16'd0, next_b = 16'd0;   // result sent by the next transfer
    reg [15:0] late_a = 16'd0, late_b = 16'd0;   // and by the one after it

    // Times of earlier edges in ns; negative means it has not happened yet.
    real t_cs_fall = -1.0, t_cs_rise = -1.0;
    real t_rise = -1.0, t_fall = -1.0, t_mosi = -1.0;

    initial begin
        n_cmd  = 32'd0;
        breach = 9'd0;
    end

    always @(posedge clr) begin
        n_cmd  = 32'd0;
        breach = 9'd0;
    end

    task flag(input integer rule);
        begin
            breach[rule] = 1'b1;
            if (VERBOSE != 0)
                $display("rhd_stop_model %0d: breach of rule %0d at %0t", CHIP, rule, $time);
        end
    endtask

    function [15:0] result(input [15:0] cmd, input integer m);
        reg [7:0] k;
        reg [5:0] r;
        begin
            k = {CHIP[0], m[0], cmd[13:8]};
            r = cmd[13:8];
            result = 16'h0000;
            case (cmd[15:14])
                2'b00: result = {k, ~k};                       // CONVERT
                2'b10: result = {8'hFF, cmd[7:0]};             // WRITE, not stored
                2'b11: case (r)                                // READ
                    6'd40: result = 16'h0049;
                    6'd41: result = 16'h004E;
                    6'd42: result = 16'h0054;
                    6'd43: result = 16'h0041;
                    6'd44: result = 16'h004E;
                    6'd59: result = (m == 0) ? 16'h0035 : 16'h003A;
                    6'd60: result = 16'(CHIP + 1);
                    6'd61: result = 16'h0001;
                    6'd62: result = 16'h0040;
                    6'd63: result = 16'h0004;
                    default: ;
                endcase
                default: ;
            endcase
        end
    endfunction

    always @(mosi) t_mosi = $realtime;

    always @(negedge cs_n) if (cs_n === 1'b0) begin
        if (t_cs_rise >= 0.0 && $realtime - t_cs_rise < 154.0) flag(2);
        if (t_cs_fall >= 0.0 && $realtime - t_cs_fall < 950.0) flag(3);
        t_cs_fall = $realtime;
        open      = 1'b1;
        n_rise    = 0;
        n_fall    = 0;
        seq       = seq + 1;
    end

    always @(posedge cs_n) if (cs_n === 1'b1 && open) begin
        open = 1'b0;
        if (n_fall > 0 && $realtime - t_fall < 20.8) flag(1);
        if (sclk !== 1'b0) flag(8);
        t_cs_rise = $realtime;
        if (n_rise == 16) begin
            n_cmd  = n_cmd + 1;
            next_a = late_a;
            next_b = late_b;
            late_a = result(shift_in, 0);
            late_b = result(shift_in, 1);
        end else begin
            flag(8);
        end
    end

    always @(posedge sclk) if (sclk === 1'b1) begin
        if (cs_n === 1'b1) flag(8);
        if (cs_n === 1'b0 && open) begin
            if (n_rise == 0) begin
                if ($realtime - t_cs_fall < 20.8) flag(0);
            end else begin
                if ($realtime - t_rise < 41.6) flag(4);
                if ($realtime - t_fall < 20.8) flag(6);
            end
            if (t_mosi >= 0.0 && $realtime - t_mosi < 10.4) flag(7);
            if (mosi !== 1'b0 && mosi !== 1'b1) flag(8);
            t_rise   = $realtime;
            shift_in = {shift_in[14:0], mosi};
            seq      = seq + 1;
            bit_out <= #(T_MISO) ((n_rise < 16) ? next_a[15 - n_rise] : 1'bx);
            seq_out <= #(T_MISO) seq;
            n_rise   = n_rise + 1;
        end
    end

    always @(negedge sclk) if (sclk === 1'b0 && cs_n === 1'b0 && open) begin
        if (n_rise > 0 && $realtime - t_rise < 20.8) flag(5);
        t_fall   = $realtime;
        seq      = seq + 1;
        bit_out <= #(T_MISO) ((n_fall < 16) ? next_b[15 - n_fall] : 1'bx);
        seq_out <= #(T_MISO) seq;
        n_fall   = n_fall + 1;
    end

endmodule

`default_nettype wire
