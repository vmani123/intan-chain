// ============================================================================
// tb_rev1_psram_qpi.sv -- the PSRAM engine against two chip models.
// ----------------------------------------------------------------------------
// psram_rig is one engine, the board's pad flip-flops (one on every output,
// one on every input), a delay for the round trip, two models and a set of
// monitors. The top runs one rig per start-up scenario side by side, then does
// the burst tests and the sample-point sweep on the good one.
//
// The monitors look at the engine's side of the pads and check exact tick
// counts. Some faults (chip select raised before the last sample, lines
// released late) leave all data right in simulation and show only there.
//
// The requester gives wdata only while wpop is high, and x otherwise, so a
// capture in the wrong clock cannot pass.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module psram_rig #(
    parameter bit  PRESENT0  = 1'b1,
    parameter bit  PRESENT1  = 1'b1,
    parameter bit  START_QPI = 1'b0,
    parameter logic [7:0] ID0 = 8'h9D,
    parameter logic [7:0] ID1 = 8'h5D,
    parameter logic [7:0] ID2 = 8'h80,
    parameter int  FAIL0     = 0,
    parameter int  FAIL1     = 0,
    parameter int  WAIT_PU   = 2000,
    parameter int  WAIT_RST  = 500,
    parameter real T_PU_NS   = 15000.0
) (
    input wire clk
);

    // the requester
    reg         rst_n    = 1'b0;
    reg         fast     = 1'b0;
    reg  [3:0]  rd_phase = 4'd3;
    reg         req      = 1'b0;
    reg         we       = 1'b0;
    reg         chip     = 1'b0;
    reg  [23:0] addr     = 24'd0;
    reg  [6:0]  len      = 7'd1;
    wire [7:0]  wdata;

    wire        init_done, gnt, wpop, rvalid, done, sclk, dq_oe;
    wire [1:0]  chip_ok, cs_n;
    wire [47:0] chip_id;
    wire [7:0]  rdata;
    wire [3:0]  dq_out;
    reg  [3:0]  dq_in;

    psram_qpi #(.WAIT_PU_CLKS(WAIT_PU), .WAIT_RST_CLKS(WAIT_RST)) u_dut (
        .clk(clk), .rst_n(rst_n), .fast(fast), .rd_phase(rd_phase),
        .init_done(init_done), .chip_ok(chip_ok), .chip_id(chip_id),
        .req(req), .we(we), .chip(chip), .addr(addr), .len(len), .gnt(gnt),
        .wdata(wdata), .wpop(wpop), .rdata(rdata), .rvalid(rvalid), .done(done),
        .sclk(sclk), .cs_n(cs_n), .dq_out(dq_out), .dq_oe(dq_oe), .dq_in(dq_in));

    // ---- pads and board ------------------------------------------------------
    reg       p_sclk, p_dq_oe;
    reg [1:0] p_cs_n;
    reg [3:0] p_dq_out;

    always @(posedge clk) begin
        if (!rst_n) begin
            p_sclk   <= 1'b0;
            p_cs_n   <= 2'b11;
            p_dq_out <= 4'h0;
            p_dq_oe  <= 1'b0;
        end else begin
            p_sclk   <= sclk;
            p_cs_n   <= cs_n;
            p_dq_out <= dq_out;
            p_dq_oe  <= dq_oe;
        end
    end

    wire [3:0] dq;
    assign dq = p_dq_oe ? p_dq_out : 4'bz;
    pullup (dq[0]); pullup (dq[1]); pullup (dq[2]); pullup (dq[3]);

    real      d_ns = 0.0;                 // round trip of board and FPGA pins
    reg [3:0] dq_d;
    always @(dq) dq_d <= #(d_ns) dq;

    always @(posedge clk) begin
        if (!rst_n) dq_in <= 4'h0;
        else        dq_in <= dq_d;
    end

    psram_model #(.MEM_AW(16), .ADDR_ALIAS(1), .PRESENT(PRESENT0), .START_QPI(START_QPI),
                  .ID0(ID0), .ID1(ID1), .ID2(ID2), .ID_FAIL_FIRST(FAIL0), .T_PU_NS(T_PU_NS))
        u_m0 (.ce_n(p_cs_n[0]), .clk(p_sclk), .sio(dq), .other_ce_n(p_cs_n[1]));
    psram_model #(.MEM_AW(16), .ADDR_ALIAS(1), .PRESENT(PRESENT1), .START_QPI(START_QPI),
                  .ID0(ID0), .ID1(ID1), .ID2(ID2), .ID_FAIL_FIRST(FAIL1), .T_PU_NS(T_PU_NS))
        u_m1 (.ce_n(p_cs_n[1]), .clk(p_sclk), .sio(dq), .other_ce_n(p_cs_n[0]));

    // ---- check counting ------------------------------------------------------
    integer checks = 0;
    integer errors = 0;

    task chk(input bit cond, input [8*32-1:0] name);
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL: %m: %0s (at %0.1f ns)", name, $realtime);
            end
        end
    endtask

    // ---- monitors --------------------------------------------------------------
    integer v_one_cs = 0, v_low_time = 0, v_high_time = 0, v_clocks = 0,
            v_driven = 0, v_idle_clk = 0, v_counts = 0, v_contend = 0;

    integer cyc = 0;                      // ticks since reset released
    integer falls0 = 0, falls1 = 0;       // chip select falls in start-up
    integer first_fall = -1;
    integer rst_cmds = 0, rst_gap_min = 1000000;
    integer idle_rises = 0;
    integer n_xfer = 0;

    // the transfer being watched
    bit      in_x = 0;
    bit      is_burst, x_we, x_fast;
    integer  x_len, x_phase;
    integer  low_ticks, oe_ticks, rises, hi_run, lo_run, shape_bad;
    reg [7:0] op_one;                     // line 0 on the first 8 rises
    integer  t_cs_rise = -1;
    integer  t_99 = -1;

    // the burst being watched
    bit      in_b = 0;
    bit      b_we;
    integer  b_len, n_wpop, n_rvalid;
    integer  t_gnt;
    integer  last_burst_ticks = 0;        // gnt to done

    reg       sclk_q = 0;
    reg [1:0] cs_q = 2'b11;
    reg       we_q, fast_q;
    reg [6:0] len_q;
    reg [3:0] phase_q;

    task end_transfer;
        integer h, n, k, lo, last_smp;
        bit     reads;
        begin
            h = (is_burst && x_fast) ? 1 : 2;
            reads = 0;
            k = 0;
            if (is_burst) begin
                if (x_we) begin
                    n = 8 + 2 * x_len; k = n;
                end else begin
                    n = 14 + 2 * x_len; k = 8; reads = 1;
                end
            end else if (rises == 2) begin
                n = 2; k = 2;                          // exit quad
            end else if (op_one == 8'h9F) begin
                n = 56; k = 31; reads = 1;             // read ID
            end else if (op_one == 8'h66 || op_one == 8'h99 || op_one == 8'h35) begin
                n = 8; k = 8;
            end else begin
                n = -1;                                // not a transfer we know
            end

            // X - S: the later of the hold time and the last sample
            lo = 2 * h * n + h;
            if (reads) begin
                last_smp = h + 2 * h * (n - 1) + x_phase;
                if (last_smp + 1 > lo) lo = last_smp + 1;
            end

            if (rises != n || shape_bad != 0) begin
                v_clocks = v_clocks + 1;
                $display("MONITOR %m clocks: %0d rises, expected %0d, %0d bad phases (%0.1f ns)",
                         rises, n, shape_bad, $realtime);
            end
            if (low_ticks != lo || low_ticks > 336) begin
                v_low_time = v_low_time + 1;
                $display("MONITOR %m low time: %0d, expected %0d (%0.1f ns)", low_ticks, lo, $realtime);
            end
            if (oe_ticks != ((k < n) ? 2 * h * k : low_ticks)) begin
                v_driven = v_driven + 1;
                $display("MONITOR %m driven: %0d ticks, %0d rises (%0.1f ns)", oe_ticks, rises, $realtime);
            end
            if (!is_burst && op_one == 8'h99 && rises == 8) begin
                t_99 = cyc;
                rst_cmds = rst_cmds + 1;
            end
            n_xfer = n_xfer + 1;
        end
    endtask

    always @(posedge clk) begin : monitor
        if (!rst_n) begin
            cyc = 0; in_x = 0; in_b = 0; idle_rises = 0; falls0 = 0; falls1 = 0;
            first_fall = -1; t_cs_rise = -1; t_99 = -1; rst_gap_min = 1000000; rst_cmds = 0;
            sclk_q = 0; cs_q = 2'b11;
        end else begin
            cyc = cyc + 1;
            if (cs_n === 2'b00) v_one_cs = v_one_cs + 1;

            // chip select falls
            if (cs_q == 2'b11 && cs_n != 2'b11) begin
                if (first_fall < 0) first_fall = cyc;
                if (!init_done && !cs_n[0]) falls0 = falls0 + 1;
                if (!init_done && !cs_n[1]) falls1 = falls1 + 1;
                if (t_cs_rise >= 0 && cyc - t_cs_rise < 4) v_high_time = v_high_time + 1;
                if (t_99 >= 0) begin
                    if (cyc - t_99 < rst_gap_min) rst_gap_min = cyc - t_99;
                    t_99 = -1;
                end
                if (idle_rises != 1) v_idle_clk = v_idle_clk + 1;
                in_x = 1;
                is_burst = gnt;
                x_we = we_q; x_fast = fast_q; x_phase = phase_q;
                x_len = (len_q == 0) ? 1 : (len_q > 32) ? 32 : len_q;
                low_ticks = 0; oe_ticks = 0; rises = 0; hi_run = 0; lo_run = 0;
                shape_bad = 0; op_one = 8'h00;
            end

            // while chip select is low
            if (in_x && cs_n != 2'b11) begin
                low_ticks = low_ticks + 1;
                if (dq_oe) oe_ticks = oe_ticks + 1;
                if (sclk && !sclk_q) begin
                    if (lo_run != ((is_burst && x_fast) ? 1 : 2)) shape_bad = shape_bad + 1;
                    if (rises < 8) op_one = {op_one[6:0], dq_out[0]};
                    rises = rises + 1;
                    hi_run = 0;
                end
                if (!sclk && sclk_q) begin
                    if (hi_run != ((is_burst && x_fast) ? 1 : 2)) shape_bad = shape_bad + 1;
                    lo_run = 0;
                end
                if (sclk) hi_run = hi_run + 1;
                else      lo_run = lo_run + 1;
            end

            // chip select rises
            if (cs_q != 2'b11 && cs_n == 2'b11) begin
                if (sclk !== 1'b0) v_clocks = v_clocks + 1;
                if (in_x) end_transfer;
                in_x = 0;
                t_cs_rise = cyc;
            end

            if (cs_n == 2'b11) begin
                if (dq_oe !== 1'b0) v_driven = v_driven + 1;
                if (sclk && !sclk_q) begin
                    idle_rises = idle_rises + 1;
                    if (idle_rises != 1 || first_fall >= 0) v_idle_clk = v_idle_clk + 1;
                end
            end

            // one burst, from gnt to done
            if (gnt) begin
                if (in_b || !init_done) v_counts = v_counts + 1;
                in_b = 1; b_we = we_q; n_wpop = 0; n_rvalid = 0; t_gnt = cyc;
                b_len = (len_q == 0) ? 1 : (len_q > 32) ? 32 : len_q;
            end
            if (wpop) begin
                n_wpop = n_wpop + 1;
                if (!in_b) v_counts = v_counts + 1;
            end
            if (rvalid) begin
                n_rvalid = n_rvalid + 1;
                if (!in_b) v_counts = v_counts + 1;
            end
            if (done) begin
                if (!in_b || n_wpop != (b_we ? b_len : 0) || n_rvalid != (b_we ? 0 : b_len)) begin
                    v_counts = v_counts + 1;
                    $display("MONITOR %m counts: %0d wpop %0d rvalid (%0.1f ns)", n_wpop, n_rvalid, $realtime);
                end
                if (t_cs_rise < 0 || cyc - t_cs_rise < 4 || cs_n != 2'b11)
                    v_high_time = v_high_time + 1;
                last_burst_ticks = cyc - t_gnt;
                in_b = 0;
            end

            sclk_q = sclk;
            cs_q   = cs_n;
        end
        // the inputs as the engine saw them at this edge
        we_q = we; fast_q = fast; len_q = len; phase_q = rd_phase;
    end

    // Looked at again 1 ps later: two drivers that swap in the same instant
    // overlap for zero time in Vivado's simulator, which is not contention.
    always @(p_dq_oe or u_m0.driving or u_m1.driving)
        if (p_dq_oe === 1'b1 && (u_m0.driving === 1'b1 || u_m1.driving === 1'b1)) begin
            #0.001;
            if (p_dq_oe === 1'b1 && (u_m0.driving === 1'b1 || u_m1.driving === 1'b1))
                v_contend = v_contend + 1;
        end

    task check_monitors;
        begin
            chk(v_one_cs == 0, "m_one_cs");
            chk(v_low_time == 0 && n_xfer > 0, "m_low_time");
            chk(v_high_time == 0, "m_high_time");
            chk(v_clocks == 0, "m_clocks");
            chk(v_driven == 0, "m_driven");
            chk(v_idle_clk == 0 && idle_rises == 1, "m_idle_clk");
            chk(v_counts == 0, "m_counts");
            chk(v_contend == 0, "m_contend");
        end
    endtask

    // ---- start-up ----------------------------------------------------------------
    task release_reset;
        begin
            repeat (5) @(negedge clk);
            rst_n = 1'b1;
        end
    endtask

    task check_startup(input [1:0] ok, input [23:0] id0, input [23:0] id1,
                       input integer f0, input integer f1);
        begin
            wait (init_done === 1'b1);
            repeat (8) @(negedge clk);
            chk(chip_ok === ok, "chip_ok");
            chk(chip_id === {id1, id0}, "chip_id");
            chk(falls0 == f0 && falls1 == f1, "chip-select falls");
            if (chip_ok !== ok || chip_id !== {id1, id0} || falls0 != f0 || falls1 != f1)
                $display("  chip_ok %b chip_id %h falls %0d %0d", chip_ok, chip_id, falls0, falls1);
            chk((!PRESENT0 || !ok[0] || u_m0.qpi === 1'b1) &&
                (!PRESENT1 || !ok[1] || u_m1.qpi === 1'b1), "good chips in quad mode");
            chk(u_m0.err_total() == 0 && u_m1.err_total() == 0, "start-up model reports");
            chk(first_fall > WAIT_PU, "power-up wait");
            chk(rst_cmds > 0 && rst_gap_min >= WAIT_RST, "wait after reset");
        end
    endtask

    // ---- one burst -------------------------------------------------------------
    reg [7:0] wbuf [0:127];
    reg [7:0] rbuf [0:127];
    integer   widx = 0, ridx = 0;

    assign wdata = wpop ? wbuf[widx] : 8'hxx;

    always @(posedge clk) begin
        if (wpop) widx <= widx + 1;
        if (rvalid) begin
            rbuf[ridx] <= rdata;
            ridx <= ridx + 1;
        end
    end

    // Run one burst. Returns just after done, when the monitor has seen it.
    task burst(input bit b_w, input bit b_chip, input [23:0] b_addr, input [6:0] b_l,
               input bit b_fast, input [3:0] b_phase);
        begin
            @(negedge clk);
            we = b_w; chip = b_chip; addr = b_addr; len = b_l; fast = b_fast;
            rd_phase = b_phase; req = 1'b1;
            @(negedge clk);
            while (gnt !== 1'b1) @(negedge clk);
            widx = 0; ridx = 0;
            @(negedge clk);
            req = 1'b0;
            we = !b_w; chip = !b_chip; addr = ~b_addr; len = ~b_l; fast = !b_fast;
            rd_phase = ~b_phase;
            while (done !== 1'b1) @(negedge clk);
            @(negedge clk);
            rd_phase = 4'd3;
        end
    endtask

endmodule

// The smallest build: one chip and a short address. It only has to start up
// and carry one write and read back.
module psram_one_rig (
    input wire clk
);

    reg         rst_n = 1'b0;
    reg         req   = 1'b0;
    reg         we    = 1'b0;
    reg  [10:0] addr  = 11'h7E0;          // the last 32 bytes of the chip
    wire [7:0]  wdata, rdata;
    wire        init_done, gnt, wpop, rvalid, done, sclk, dq_oe;
    wire [0:0]  chip_ok, cs_n;
    wire [23:0] chip_id;
    wire [3:0]  dq_out;
    reg  [3:0]  dq_in;

    psram_qpi #(.NCHIP(1), .CHIP_AW(11), .WAIT_PU_CLKS(2000), .WAIT_RST_CLKS(500)) u_dut (
        .clk(clk), .rst_n(rst_n), .fast(1'b1), .rd_phase(4'd3),
        .init_done(init_done), .chip_ok(chip_ok), .chip_id(chip_id),
        .req(req), .we(we), .chip(1'b0), .addr(addr), .len(7'd32), .gnt(gnt),
        .wdata(wdata), .wpop(wpop), .rdata(rdata), .rvalid(rvalid), .done(done),
        .sclk(sclk), .cs_n(cs_n), .dq_out(dq_out), .dq_oe(dq_oe), .dq_in(dq_in));

    reg       p_sclk, p_cs_n, p_dq_oe;
    reg [3:0] p_dq_out;
    wire [3:0] dq;
    assign dq = p_dq_oe ? p_dq_out : 4'bz;
    pullup (dq[0]); pullup (dq[1]); pullup (dq[2]); pullup (dq[3]);

    always @(posedge clk) begin
        p_sclk   <= rst_n ? sclk   : 1'b0;
        p_cs_n   <= rst_n ? cs_n   : 1'b1;
        p_dq_out <= rst_n ? dq_out : 4'h0;
        p_dq_oe  <= rst_n ? dq_oe  : 1'b0;
        dq_in    <= rst_n ? dq     : 4'h0;
    end

    psram_model #(.MEM_AW(11), .T_PU_NS(15000.0))
        u_m0 (.ce_n(p_cs_n), .clk(p_sclk), .sio(dq), .other_ce_n(1'b1));

    integer checks = 0;
    integer errors = 0;
    integer widx = 0, ridx = 0, bad = 0;

    task chk(input bit cond, input [8*32-1:0] name);
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL: %m: %0s (at %0.1f ns)", name, $realtime);
            end
        end
    endtask

    assign wdata = wpop ? 8'(8'h30 + widx * 5) : 8'hxx;

    always @(posedge clk) begin
        if (wpop) widx <= widx + 1;
        if (rvalid) begin
            if (rdata !== 8'(8'h30 + ridx * 5)) bad <= bad + 1;
            ridx <= ridx + 1;
        end
    end

    task burst(input bit b_w);
        begin
            @(negedge clk);
            we = b_w; req = 1'b1;
            while (gnt !== 1'b1) @(negedge clk);
            @(negedge clk);
            req = 1'b0;
            while (done !== 1'b1) @(negedge clk);
        end
    endtask

    task run;
        begin
            repeat (5) @(negedge clk);
            rst_n = 1'b1;
            wait (init_done === 1'b1);
            chk(chip_ok === 1'b1 && chip_id === 24'h805D9D, "one chip start-up");
            burst(1);
            burst(0);
            repeat (8) @(negedge clk);
            chk(widx == 32 && ridx == 32 && bad == 0, "one chip data");
            chk(u_m0.last_addr === 24'h0007E0, "one chip address");
            chk(u_m0.err_total() == 0, "one chip model reports");
            rst_n = 1'b0;
        end
    endtask

endmodule

module tb_rev1_psram_qpi;

    localparam int EXPECTED_CHECKS = 352;

    reg clk = 1'b0;
    always #5.208 clk = !clk;

    psram_rig u_good (.clk(clk));
    psram_rig #(.PRESENT1(0)) u_no1 (.clk(clk));
    psram_rig #(.PRESENT0(0)) u_no0 (.clk(clk));
    psram_rig #(.PRESENT0(0), .PRESENT1(0)) u_none (.clk(clk));
    psram_rig #(.START_QPI(1)) u_quad (.clk(clk));
    psram_rig #(.ID0(8'h0D), .ID2(8'h40)) u_sub (.clk(clk));
    psram_rig #(.FAIL0(2), .FAIL1(4)) u_retry (.clk(clk));
    psram_rig #(.WAIT_PU(19200), .WAIT_RST(19200), .T_PU_NS(150000.0)) u_slow (.clk(clk));
    // only one of the two identity bytes is wrong in each of these
    psram_rig #(.ID1(8'h55)) u_failed (.clk(clk));    // failed factory test
    psram_rig #(.ID0(8'h5A)) u_maker (.clk(clk));     // unknown maker
    psram_one_rig u_one (.clk(clk));

    integer checks = 0;
    integer errors = 0;

    task chk(input bit cond, input [8*32-1:0] name);
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL: %0s (at %0.1f ns)", name, $realtime);
            end
        end
    endtask

    localparam [23:0] ID_ISSI = 24'h805D9D, ID_SUB = 24'h405D0D,
                      ID_NONE = 24'hFFFFFF, ID_ZERO = 24'h000000,
                      ID_FAILED = 24'h80559D, ID_MAKER = 24'h805D5A;

    // ---- the burst tests run on u_good ----------------------------------------

    // write len bytes of random data, read them back, compare
    task wr_rd(input bit c, input [23:0] a, input [6:0] l, input bit f, output bit ok);
        integer i, n;
        begin
            n = (l == 0) ? 1 : (l > 32) ? 32 : l;
            for (i = 0; i < n; i = i + 1) u_good.wbuf[i] = $urandom;
            u_good.burst(1, c, a, l, f, 4'd3);
            ok = (u_good.widx == n);
            ok = ok && ((c ? u_good.u_m1.last_addr : u_good.u_m0.last_addr) === a);
            u_good.burst(0, c, a, l, f, 4'd3);
            ok = ok && (u_good.ridx == n);
            ok = ok && ((c ? u_good.u_m1.last_addr : u_good.u_m0.last_addr) === a);
            for (i = 0; i < n; i = i + 1)
                if (u_good.rbuf[i] !== u_good.wbuf[i]) ok = 0;
        end
    endtask

    function integer good_errors();
        good_errors = u_good.u_m0.err_total() + u_good.u_m1.err_total();
    endfunction

    // shadow memory for the random mix: 2 chips x 4 pages
    reg [7:0] sh [0:8191];
    bit       sh_ok [0:8191];

    bit          n_we, n_chip, n_fast;
    reg [3:0]    n_phase;
    integer      n_len, n_base;
    reg [23:0]   n_addr;
    reg [7:0]    n_data [0:31];

    // choose the next random burst and account for it in the shadow copy
    task prepare;
        integer i, pg, col;
        bit     all;
        begin
            n_chip  = $urandom;
            n_fast  = $urandom;
            n_we    = $urandom;
            n_phase = 4'd2 + ($urandom & 1);       // both work at both speeds
            n_len   = 1 + ($urandom % 32);
            pg      = $urandom % 4;
            col     = ($urandom % 3 == 0) ? 1024 - n_len : $urandom % 96;
            n_addr  = 24'(pg * 1024 + col);
            n_base  = n_chip * 4096 + pg * 1024 + col;
            all = 1;
            for (i = 0; i < n_len; i = i + 1)
                if (!sh_ok[n_base + i]) all = 0;
            if (!all) n_we = 1;
            for (i = 0; i < n_len; i = i + 1) begin
                if (n_we) begin
                    n_data[i] = $urandom;
                    sh[n_base + i] = n_data[i];
                    sh_ok[n_base + i] = 1;
                end else begin
                    n_data[i] = sh[n_base + i];
                end
            end
        end
    endtask

    task drive_next;
        begin
            u_good.we = n_we; u_good.chip = n_chip; u_good.addr = n_addr;
            u_good.len = n_len; u_good.fast = n_fast; u_good.rd_phase = n_phase;
            u_good.req = 1'b1;
        end
    endtask

    task mix(input integer count);
        integer  i, k, bad, n_reads;
        bit      c_we;
        integer  c_len;
        reg [7:0] c_data [0:31];
        begin
            for (i = 0; i < 8192; i = i + 1) sh_ok[i] = 0;
            bad = 0; n_reads = 0;
            prepare;
            @(negedge clk);
            drive_next;
            for (i = 0; i < count; i = i + 1) begin
                @(negedge clk);
                while (u_good.gnt !== 1'b1) @(negedge clk);
                c_we = n_we; c_len = n_len;
                for (k = 0; k < c_len; k = k + 1) begin
                    c_data[k] = n_data[k];
                    u_good.wbuf[k] = n_data[k];
                end
                u_good.widx = 0; u_good.ridx = 0;
                @(negedge clk);
                u_good.req = 1'b0;
                u_good.we = $urandom; u_good.chip = $urandom; u_good.addr = $urandom;
                u_good.len = $urandom; u_good.fast = $urandom; u_good.rd_phase = $urandom;
                if (i < count - 1) begin
                    prepare;
                    repeat ($urandom % 10) @(negedge clk);
                    drive_next;
                end
                while (u_good.done !== 1'b1) @(negedge clk);
                if (c_we) begin
                    if (u_good.widx != c_len) bad = bad + 1;
                end else begin
                    n_reads = n_reads + 1;
                    if (u_good.ridx != c_len) bad = bad + 1;
                    for (k = 0; k < c_len; k = k + 1)
                        if (u_good.rbuf[k] !== c_data[k]) bad = bad + 1;
                end
            end
            u_good.rd_phase = 4'd3;
            chk(bad == 0, "b_mix data");
            chk(n_reads > 40, "b_mix has reads");
        end
    endtask

    // ---- phase sweep -------------------------------------------------------------
    task sweep;
        integer di, f, p, i;
        real    d;
        reg [15:0] good, expect_set;
        bit     ok, all_x, p3_ok, x_ok;
        begin
            p3_ok = 1; x_ok = 0;
            $display("rd_phase sweep (bit n set: phase n reads right)");
            for (di = 0; di < 5; di = di + 1) begin
                d = (di == 0) ? 0.0 : (di == 1) ? 5.0 : (di == 2) ? 10.0 : (di == 3) ? 13.0 : 15.0;
                for (f = 0; f < 2; f = f + 1) begin
                    repeat (10) @(negedge clk);
                    u_good.d_ns = d;
                    repeat (10) @(negedge clk);
                    good = 16'h0000;
                    for (p = 0; p < 16; p = p + 1) begin
                        for (i = 0; i < 32; i = i + 1) u_good.wbuf[i] = $urandom;
                        u_good.burst(1, p[0], 24'h000400, 32, f[0], p[3:0]);
                        u_good.burst(0, p[0], 24'h000400, 32, f[0], p[3:0]);
                        ok = (u_good.ridx == 32);
                        all_x = 1;
                        for (i = 0; i < 32; i = i + 1) begin
                            if (u_good.rbuf[i] !== u_good.wbuf[i]) ok = 0;
                            if (^u_good.rbuf[i] !== 1'bx) all_x = 0;
                        end
                        good[p] = ok;
                        if (di == 1 && f == 1 && p == 2) x_ok = all_x;
                    end
                    case ({di[2:0], f[0]})
                        {3'd0, 1'b0}: expect_set = 16'h001E;     // 1 2 3 4
                        {3'd0, 1'b1}: expect_set = 16'h000C;     // 2 3
                        {3'd1, 1'b0}: expect_set = 16'h001C;     // 2 3 4
                        {3'd1, 1'b1}: expect_set = 16'h0008;     // 3
                        {3'd2, 1'b0}: expect_set = 16'h003C;     // 2 3 4 5
                        {3'd2, 1'b1}: expect_set = 16'h0018;     // 3 4
                        {3'd3, 1'b0}: expect_set = 16'h003C;     // 2 3 4 5
                        {3'd3, 1'b1}: expect_set = 16'h0018;     // 3 4
                        {3'd4, 1'b0}: expect_set = 16'h0038;     // 3 4 5
                        default:      expect_set = 16'h0010;     // 4
                    endcase
                    $display("  D %4.1f ns  %s MHz  good %b", d, f ? "48" : "24", good);
                    chk(good === expect_set, "p_sweep set");
                    if (!(di == 4 && f == 1) && !good[3]) p3_ok = 0;
                end
            end
            repeat (10) @(negedge clk);
            u_good.d_ns = 0.0;
            repeat (10) @(negedge clk);
            chk(p3_ok, "p_default");
            chk(x_ok, "p_x");
        end
    endtask

    // ---- the run -------------------------------------------------------------------
    integer i, f, c, l, col, t, e0, e1;
    bit     ok, ok1, ok2, ok3;
    reg [23:0] a;
    reg [7:0]  keep [0:31];

    initial begin
        // u_sub holds a request from reset; u_quad starts with fast high.
        u_sub.we = 1; u_sub.addr = 24'h000040; u_sub.len = 4; u_sub.req = 1;
        u_quad.fast = 1;
        for (i = 0; i < 4; i = i + 1) u_sub.wbuf[i] = 8'(8'hA0 + i);

        fork
            u_good.release_reset;
            u_no1.release_reset;
            u_no0.release_reset;
            u_none.release_reset;
            u_quad.release_reset;
            u_sub.release_reset;
            u_retry.release_reset;
            u_slow.release_reset;
            u_failed.release_reset;
            u_maker.release_reset;
            u_one.run;
        join

        // the request held from reset: granted only after init_done
        wait (u_sub.init_done === 1'b1);
        chk(u_sub.n_xfer == 10 && u_sub.in_b == 0, "no grant before init_done");
        u_sub.check_startup(2'b11, ID_SUB, ID_SUB, 5, 5);
        wait (u_sub.done === 1'b1);
        @(negedge clk) u_sub.req = 0;
        repeat (20) @(negedge clk);
        chk(u_sub.n_xfer == 11 && u_sub.widx == 4 && u_sub.u_m0.mem[16'h0040] === 8'hA0 &&
            u_sub.u_m0.mem[16'h0043] === 8'hA3, "held request served once");
        chk(u_sub.u_m0.err_total() == 0 && u_sub.u_m1.err_total() == 0, "sub reports");
        u_sub.check_monitors;

        u_good.check_startup(2'b11, ID_ISSI, ID_ISSI, 5, 5);
        u_no1.check_startup(2'b01, ID_ISSI, ID_NONE, 5, 16);
        u_no0.check_startup(2'b10, ID_NONE, ID_ISSI, 16, 5);
        u_none.check_startup(2'b00, ID_NONE, ID_NONE, 16, 16);
        u_quad.check_startup(2'b11, ID_ISSI, ID_ISSI, 5, 5);
        chk(u_quad.u_m0.n_exit == 1 && u_quad.u_m1.n_exit == 1, "quad left quad mode");
        u_retry.check_startup(2'b01, ID_ISSI, ID_ZERO, 13, 16);
        u_slow.check_startup(2'b11, ID_ISSI, ID_ISSI, 5, 5);
        u_no1.check_monitors;
        u_no0.check_monitors;
        u_none.check_monitors;
        u_quad.check_monitors;
        u_retry.check_monitors;
        u_slow.check_monitors;
        u_failed.check_startup(2'b00, ID_FAILED, ID_FAILED, 16, 16);
        u_maker.check_startup(2'b00, ID_MAKER, ID_MAKER, 16, 16);
        u_failed.check_monitors;
        u_maker.check_monitors;
        u_failed.rst_n = 0; u_maker.rst_n = 0;
        u_no1.rst_n = 0; u_no0.rst_n = 0; u_none.rst_n = 0; u_quad.rst_n = 0;
        u_sub.rst_n = 0; u_retry.rst_n = 0; u_slow.rst_n = 0;

        // ---- every length, both chips, both speeds --------------------------
        for (f = 0; f < 2; f = f + 1)
            for (c = 0; c < 2; c = c + 1)
                for (l = 1; l <= 32; l = l + 1) begin
                    // ends on a page boundary
                    a = {14'($urandom), 10'(1024 - l)};
                    wr_rd(c[0], a, 7'(l), f[0], ok1);
                    a = {14'($urandom), 10'd0};
                    wr_rd(c[0], a, 7'(l), f[0], ok2);
                    col = $urandom % (1025 - l);
                    a = {14'($urandom), 10'(col)};
                    wr_rd(c[0], a, 7'(l), f[0], ok3);
                    chk(ok1 && ok2 && ok3, "b_all");
                end

        // the lengths of DESIGN's table, gnt to done
        for (f = 0; f < 2; f = f + 1) begin
            u_good.burst(1, 0, 24'h000000, 1, f[0], 4'd3);
            chk(u_good.last_burst_ticks == (f ? 25 : 46), "t_write1");
            u_good.burst(0, 0, 24'h000000, 1, f[0], 4'd3);
            chk(u_good.last_burst_ticks == (f ? 39 : 70), "t_read1");
            u_good.burst(1, 0, 24'h000000, 32, f[0], 4'd3);
            chk(u_good.last_burst_ticks == (f ? 149 : 294), "t_write32");
            u_good.burst(0, 0, 24'h000000, 32, f[0], 4'd3);
            chk(u_good.last_burst_ticks == (f ? 163 : 318), "t_read32");
        end
        u_good.burst(0, 0, 24'h000000, 32, 0, 4'd15);
        chk(u_good.last_burst_ticks == 330, "longest read");

        // ---- addresses ----------------------------------------------------
        wr_rd(0, 24'h000000, 32, 0, ok);  chk(ok, "b_addr 000000");
        wr_rd(1, 24'h7FFFE0, 32, 1, ok);  chk(ok, "b_addr 7FFFE0");
        wr_rd(0, 24'h800000, 32, 1, ok);  chk(ok, "b_addr 800000");
        wr_rd(1, 24'hFFFFE0, 32, 0, ok);  chk(ok, "b_addr FFFFE0");
        for (i = 0; i < 24; i = i + 1) begin
            wr_rd(i[0], 24'd1 << i, 1, i[1], ok);
            chk(ok, "b_addr walking one");
        end

        // ---- the two chips are separate ------------------------------------
        for (i = 0; i < 32; i = i + 1) begin
            keep[i] = $urandom;
            u_good.wbuf[i] = keep[i];
        end
        u_good.burst(1, 0, 24'h001230, 32, 1, 4'd3);
        for (i = 0; i < 32; i = i + 1) u_good.wbuf[i] = ~keep[i];
        u_good.burst(1, 1, 24'h001230, 32, 1, 4'd3);
        u_good.burst(0, 0, 24'h001230, 32, 1, 4'd3);
        ok = 1;
        for (i = 0; i < 32; i = i + 1) if (u_good.rbuf[i] !== keep[i]) ok = 0;
        chk(ok, "b_chip 0");
        u_good.burst(0, 1, 24'h001230, 32, 1, 4'd3);
        ok = 1;
        for (i = 0; i < 32; i = i + 1) if (u_good.rbuf[i] !== ~keep[i]) ok = 0;
        chk(ok, "b_chip 1");

        mix(300);

        // ---- len outside 1..32 is clamped -----------------------------------
        wr_rd(0, 24'h002000, 0, 0, ok);    chk(ok, "b_len0");
        wr_rd(1, 24'h002000, 64, 0, ok);   chk(ok, "b_len64");
        wr_rd(0, 24'h002400, 127, 0, ok);  chk(ok, "b_len127");

        chk(good_errors() == 0, "no model report before reset");

        // ---- reset in the middle of a read -----------------------------------
        e0 = u_good.u_m0.n_exit;
        e1 = u_good.u_m1.n_exit;
        @(negedge clk);
        u_good.we = 0; u_good.chip = 0; u_good.addr = 24'h000000; u_good.len = 32;
        u_good.fast = 0; u_good.ridx = 0; u_good.req = 1;
        wait (u_good.gnt === 1'b1);
        @(negedge clk) u_good.req = 0;
        repeat (120) @(negedge clk);
        chk(u_good.cs_n === 2'b10 && u_good.ridx > 0 && u_good.ridx < 32, "read in progress");
        u_good.rst_n = 0;
        repeat (10) @(negedge clk);
        chk(u_good.cs_n === 2'b11 && u_good.sclk === 0 && u_good.dq_oe === 0 &&
            u_good.init_done === 0 && u_good.chip_ok === 0 && u_good.chip_id === 48'd0,
            "reset values");
        u_good.u_m0.clear_errors;
        u_good.u_m1.clear_errors;
        u_good.rst_n = 1;
        wait (u_good.init_done === 1'b1);
        repeat (8) @(negedge clk);
        chk(u_good.chip_ok === 2'b11, "b_reset chip_ok");
        // chip 0 was in quad mode, and so was chip 1
        chk(u_good.u_m0.n_exit == e0 + 1 && u_good.u_m1.n_exit == e1 + 1, "b_reset exits");
        wr_rd(0, 24'h003000, 32, 0, ok);   chk(ok, "b_reset burst 0");
        wr_rd(1, 24'h003000, 32, 1, ok);   chk(ok, "b_reset burst 1");
        chk(good_errors() == 0, "no model report after reset");

        // ---- where the sample point works ------------------------------------
        sweep;
        chk(good_errors() == 0, "no model report in the sweep");

        // ---- last: a breach does reach a testbench through the engine --------
        $display("one page report is expected next");
        for (i = 0; i < 4; i = i + 1) u_good.wbuf[i] = 8'(i);
        u_good.burst(1, 0, 24'h0003FE, 4, 0, 4'd3);
        repeat (8) @(negedge clk);
        chk(u_good.u_m0.n_err_page == 1 && good_errors() == 1, "b_page_breach");

        u_good.check_monitors;

        // ---- result -------------------------------------------------------------
        checks = checks + u_good.checks + u_no1.checks + u_no0.checks + u_none.checks
               + u_quad.checks + u_sub.checks + u_retry.checks + u_slow.checks
               + u_failed.checks + u_maker.checks + u_one.checks;
        errors = errors + u_good.errors + u_no1.errors + u_no0.errors + u_none.errors
               + u_quad.errors + u_sub.errors + u_retry.errors + u_slow.errors
               + u_failed.errors + u_maker.errors + u_one.errors;
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("%0d checks", checks);
            $display("ALL CHECKS PASSED");
            $finish;
        end
        $fatal(1, "%0d errors, %0d checks of %0d", errors, checks, EXPECTED_CHECKS);
    end

    initial begin
        #20_000_000;
        $fatal(1, "watchdog");
    end

endmodule

`default_nettype wire
