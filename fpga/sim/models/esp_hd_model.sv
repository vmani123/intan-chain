// ============================================================================
// esp_hd_model.sv -- the ESP end of the QSPI link for variable-length
// transfers. Testbench only.
// ----------------------------------------------------------------------------
// The bus side is that of fpga/sim/qspi_hd_monitor.sv: an SPI slave in
// half-duplex segment mode, SPI mode 0. Command 0x23 or 0x27 on dq[0], address
// on dq[0], 8 dummy clocks, then data on four lines, high nibble first. A write
// is delivered only when a WR_DONE follows it.
//
// On top of that it has what a module has: a queue of NBUF receive buffers. A
// delivered transfer uses one up and it comes back `rearm_clks` clocks later;
// `ready` is high while one is free. The testbench can also hold ready low
// (`hold_low`) or make it drop once inside a transfer (`drop_at`, `drop_clks`).
//
// Unlike a real slave it complains, and counts in `errors`, about every breach
// of what link_tx has promised: framing, order, length, timing, the clock, and
// who drives the data lines when. These rules come from the same reading of the
// protocol as the design (and the command bytes and dummy count from the
// existing code, not from a datasheet), so they prove the logic, not the ESP.
//
// Each delivered transfer is appended to <outdir>/<OUTFILE>: six 32-bit words,
// low byte first -- length, tick at chip select falling, tick at the end of
// WR_DONE, the tick's step per clock, the testbench's tag, the clock number --
// then the bytes. A word of all ones as length marks a reset (written by the
// testbench through mark_reset).
//
// `clk` is the FPGA's clock and is used only to count time.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module esp_hd_model #(
    parameter     OUTFILE        = "esp_hd.xfer",
    parameter int NBUF           = 2,
    parameter int CS_GAP_MIN     = 8,       // clocks of cs high between the pulses
    parameter int SEG_GAP_MIN    = 960,     // clocks of cs high after WR_DONE
    parameter int IDLE_DRIVE_MAX = 64,      // clocks lines may stay driven, ready low, idle
    parameter real TCLK          = 10.416
) (
    input  wire        clk,
    input  wire        en,                  // low across a reset
    input  wire        cs_n,
    input  wire        sclk,
    input  wire [3:0]  dq,
    output reg         ready,
    input  wire [31:0] tick,
    input  wire [31:0] tick_step,
    input  wire [31:0] tag,
    input  wire [31:0] cyc
);

    // ---- knobs ----
    reg     hold_low   = 1'b0;
    integer rearm_clks = 200;
    integer drop_at    = -1;                // data byte count at which ready drops
    integer drop_clks  = 2000;

    // ---- results ----
    integer errors     = 0;
    integer done_count = 0;                 // delivered transfers
    integer seg_len    = 0;                 // length of the last one
    reg [7:0] seg [0:4095];
    integer period_clks = 0;                // bus clock of the last transfer
    integer cs_falls    = 0;
    integer drops_done  = 0;                // mid-transfer drops performed
    integer max_low_run = 0;                // longest time ready was low

    // ---- internals ----
    integer   free_bufs = NBUF;
    integer   timer [0:15];
    integer   drop_left = 0;
    integer   low_run   = 0;                // clocks ready has been low
    integer   low_at_fall = 0;
    integer   idle_driven = 0;
    reg       idle_flagged = 1'b0;

    integer   nclk, k, outfd = 0;
    reg [7:0] cmd, addr, byte_cur;
    integer   nnib;
    reg [7:0] tbuf [0:4095];
    integer   tlen;
    reg       pending  = 1'b0;              // a write awaiting its WR_DONE
    reg       in_xfer  = 1'b0;
    reg [31:0] t0;

    real t_cs_fall = 0.0, t_cs_rise = -1.0e9, t_rise = -1.0e9, t_dq = -1.0e9;
    real t_driven = -1.0, lead_ns = 0.0, period = 0.0, t_done_rise = -1.0e9;
    reg  after_done = 1'b0;
    reg  first_of_xfer = 1'b0;
    reg  was_driven = 1'b0;

    reg [8*512-1:0] outdir, path;

    task automatic err(input [8*64-1:0] what);
        begin
            errors = errors + 1;
            if (errors < 40) $display("MODEL ERROR %0s (t=%0t)", what, $time);
        end
    endtask

    initial begin
        ready = 1'b0;
        for (k = 0; k < 16; k = k + 1) timer[k] = 0;
        if (!$value$plusargs("outdir=%s", outdir)) outdir = "fpga/sim/rev1/build";
        $sformat(path, "%0s/%0s", outdir, OUTFILE);
        outfd = $fopen(path, "wb");
        if (outfd == 0) begin $display("MODEL ERROR cannot open output"); errors = errors + 1; end
    end

    task automatic put32(input [31:0] v);
        begin
            $fwrite(outfd, "%c%c%c%c", v[7:0], v[15:8], v[23:16], v[31:24]);
        end
    endtask

    task automatic mark_reset;
        begin
            put32(32'hFFFF_FFFF); put32(0); put32(0); put32(1); put32(0); put32(cyc);
        end
    endtask

    function automatic is_idle(input dummy);
        is_idle = !in_xfer && !pending;
    endfunction

    task automatic close_file;
        begin
            $fclose(outfd);
            outfd = 0;
        end
    endtask

    // ---- ready ----
    // the buffer timers are only walked while one is running
    integer busy_bufs = 0;
    always @(posedge clk) begin
        if (!en) begin
            free_bufs = NBUF;
            busy_bufs = 0;
            for (k = 0; k < 16; k = k + 1) timer[k] = 0;
            drop_left = 0;
        end else begin
            if (busy_bufs > 0)
                for (k = 0; k < 16; k = k + 1)
                    if (timer[k] > 0) begin
                        timer[k] = timer[k] - 1;
                        if (timer[k] == 0) begin
                            free_bufs = free_bufs + 1;
                            busy_bufs = busy_bufs - 1;
                        end
                    end
            if (drop_left > 0) drop_left = drop_left - 1;
        end
        ready <= en && !hold_low && (free_bufs > 0) && (drop_left == 0);
        if (ready !== 1'b1) low_run = low_run + 1; else low_run = 0;
        if (low_run > max_low_run) max_low_run = low_run;

        // lines must not stay driven while ready is low and nothing runs
        if (ready === 1'b1 || !en || in_xfer || dq === 4'bzzzz) begin
            idle_driven  = 0;
            idle_flagged = 1'b0;
        end else begin
            idle_driven = idle_driven + 1;
            if (idle_driven > IDLE_DRIVE_MAX && !idle_flagged) begin
                err("data lines driven while ready low and idle");
                idle_flagged = 1'b1;
            end
        end
    end

    // ---- reset ----
    always @(negedge en) begin
        pending = 1'b0; in_xfer = 1'b0; after_done = 1'b0; period = 0.0;
    end

    // ---- data lines ----
    function automatic is_driven(input [3:0] v);
        is_driven = (v[0] !== 1'bz) && (v[1] !== 1'bz) && (v[2] !== 1'bz) && (v[3] !== 1'bz);
    endfunction

    always @(dq) begin
        if (is_driven(dq) && !was_driven) t_driven = $realtime;
        was_driven = is_driven(dq);
        if (en && in_xfer && !is_driven(dq)) err("data lines released inside a transfer");
        if (en && cs_n === 1'b0) begin
            if ($realtime - t_rise < 4.999) err("hold time under 5 ns");
        end
        t_dq = $realtime;
    end

    // ---- chip select ----
    always @(negedge cs_n) if (en) begin
        cs_falls = cs_falls + 1;
        if (cs_n !== 1'b0) err("chip select is X");
        if (sclk !== 1'b0) err("clock not low at chip select fall");
        if (!is_driven(dq)) err("chip select low with undriven lines");
        if (in_xfer) begin
            if ($realtime - t_cs_rise < CS_GAP_MIN * TCLK - 0.5) err("chip select high too short between pulses");
        end else begin
            if (after_done && $realtime - t_done_rise < SEG_GAP_MIN * TCLK - 0.5)
                err("chip select high too short after WR_DONE");
            after_done    = 1'b0;
            first_of_xfer = 1'b1;
            in_xfer       = 1'b1;
            period        = 0.0;
            t0            = tick;
            low_at_fall   = low_run;
            lead_ns       = is_driven(dq) ? $realtime - t_driven : 0.0;
        end
        t_cs_fall = $realtime;
        nclk = 0; nnib = 0; cmd = 8'h00; addr = 8'h00; tlen = 0; t_rise = -1.0e9;
    end

    // mode 0: sample on the rising edge
    always @(posedge sclk) if (en) begin
        if (cs_n !== 1'b0) err("clock edge while chip select high");
        else begin
            if (sclk !== 1'b1) err("clock is X");
            if (^dq === 1'bx) err("X or z on sampled data");
            if ($realtime - t_dq < 4.999) err("setup time under 5 ns");
            if (t_rise > 0.0) begin
                if ($realtime - t_rise < 25.0 - 0.01) err("bus clock above 40 MHz");
                if (period == 0.0) begin
                    period      = $realtime - t_rise;
                    period_clks = $rtoi(period / TCLK + 0.5);
                    if (first_of_xfer) begin
                        first_of_xfer = 1'b0;
                        if (lead_ns < period - 0.5) err("lines not driven a bus period before chip select");
                        // the design may have decided up to a bus period and
                        // the synchroniser earlier
                        if (low_at_fall > period_clks + 6) err("transfer started while ready low");
                    end
                end else if ($realtime - t_rise > period + 0.5 || $realtime - t_rise < period - 0.5) begin
                    err("bus clock changed inside a transfer");
                end
            end
            t_rise = $realtime;

            if (nclk < 8)       cmd  = {cmd[6:0], dq[0]};
            else if (nclk < 16) addr = {addr[6:0], dq[0]};
            else if (nclk >= 24) begin
                if (nnib[0]) begin
                    if (tlen < 4096) tbuf[tlen] = {byte_cur[7:4], dq};
                    tlen = tlen + 1;
                end else begin
                    byte_cur = {dq, 4'h0};
                end
                nnib = nnib + 1;
                if (nnib[0] == 1'b0 && tlen == drop_at) begin
                    drop_left  = drop_clks;
                    drop_at    = -1;
                    drops_done = drops_done + 1;
                end
            end
            nclk = nclk + 1;
        end
    end
    always @(negedge sclk) if (en && $realtime > 0.0 && cs_n !== 1'b0) err("clock edge while chip select high");

    always @(posedge cs_n) if (en && cs_falls > 0) begin
        if (sclk !== 1'b0) err("clock not low at chip select rise");
        t_cs_rise = $realtime;
        if (nclk < 24) begin
            err("chip select pulse shorter than the preamble");
            in_xfer = 1'b0;
        end else if (cmd == 8'h23) begin
            if (addr !== 8'h00) err("address not zero");
            if (nnib[0]) err("half a byte");
            if (tlen % 4 != 0) err("length not a multiple of 4");
            if (tlen < 28) err("shorter than 28 bytes");
            if (tlen > 1420) err("longer than 1420 bytes");
            if (pending) err("two writes without WR_DONE");
            pending = 1'b1;
            seg_len = tlen;
            for (k = 0; k < tlen && k < 4096; k = k + 1) seg[k] = tbuf[k];
        end else if (cmd == 8'h27) begin
            if (addr !== 8'h00) err("address not zero");
            if (nclk != 24) err("WR_DONE of the wrong length");
            if (!pending) err("WR_DONE with no write");
            else begin
                put32(seg_len); put32(t0); put32(tick); put32(tick_step); put32(tag); put32(cyc);
                for (k = 0; k < seg_len && k < 4096; k = k + 1) $fwrite(outfd, "%c", seg[k]);
                if (free_bufs <= 0) err("transfer with no buffer");
                else begin
                    free_bufs = free_bufs - 1;
                    busy_bufs = busy_bufs + 1;
                    for (k = 0; k < 16; k = k + 1)
                        if (timer[k] == 0) begin timer[k] = rearm_clks + 1; k = 16; end
                end
                done_count = done_count + 1;
            end
            pending     = 1'b0;
            in_xfer     = 1'b0;
            after_done  = 1'b1;
            t_done_rise = $realtime;
        end else begin
            err("unknown command");
            in_xfer = 1'b0;
        end
    end

endmodule

`default_nettype wire
