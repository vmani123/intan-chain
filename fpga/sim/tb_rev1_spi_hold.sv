`timescale 1ns/1ps
// ============================================================================
// tb_rev1_spi_hold.sv -- CS_HOLD against a chip that stops driving at CS rise.
// ----------------------------------------------------------------------------
// Two rigs, CS_HOLD 1 and 2, share all stimulus: a spi_master, two
// rhd_stop_model chips, optional pad flip-flops and a cable delay each way.
// Each configuration plays one command list at all sixteen phases and records
// which phases read every word right, per module. The bench also checks the
// chip-select timing at the master's pins against the datasheet limits, runs
// sweeps, and drives a third model by hand to prove that each of its breach
// reports works.
//
// The expected words are written out here, not taken from the model.
// ============================================================================

`default_nettype none

module hold_rig #(
    parameter int CS_HOLD = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,        // one sweep
    input  wire        diag_go,      // one command list
    input  wire [3:0]  phase,
    input  wire [3:0]  spi_div,
    input  wire        pads,         // 1: one register on every SPI pin
    input  wire [7:0]  line_ns,      // cable delay each way
    input  wire        clr,          // clear the models' reports
    input  wire        stat_clr      // clear the bus counters
);
    wire        cs_n, sclk, mosi, busy, valid, wr_en;
    wire [5:0]  cmd_addr, wr_addr;
    wire [63:0] wr_res, link_words;
    wire [6:0]  ch;
    wire signed [15:0] value;
    wire        miso0_in, miso1_in;

    // Command list: READ 40..44, READ 59..63, CONVERT 5, CONVERT 10, READ 63 x2.
    function automatic [15:0] list_cmd(input [5:0] a);
        if      (a <= 6'd4)  list_cmd = {2'b11, 6'(40 + a), 8'h00};
        else if (a <= 6'd9)  list_cmd = {2'b11, 6'(54 + a), 8'h00};
        else if (a == 6'd10) list_cmd = {2'b00, 6'd5,  8'h00};
        else if (a == 6'd11) list_cmd = {2'b00, 6'd10, 8'h00};
        else                 list_cmd = {2'b11, 6'd63, 8'h00};
    endfunction

    spi_master #(.CS_HOLD(CS_HOLD)) u_spi (
        .clk(clk), .rst_n(rst_n),
        .start(start), .phase_select(phase), .spi_div(spi_div),
        .diag_go(diag_go), .diag_len(7'd14),
        .diag_cmd_addr(cmd_addr), .diag_cmd(list_cmd(cmd_addr)),
        .diag_wr_en(wr_en), .diag_wr_addr(wr_addr), .diag_wr_res(wr_res),
        .diag_wr_raw0(), .diag_wr_raw1(),
        .diag_busy(), .diag_done(),
        .link_stb(), .link_words(link_words), .cycle_stb(),
        .cs_n(cs_n), .sclk(sclk), .mosi(mosi),
        .miso0(miso0_in), .miso1(miso1_in),
        .valid(valid), .ch(ch), .value(value),
        .sample_done(), .busy(busy));

    // ---------------- pads and cable ----------------
    reg cs_p, sclk_p, mosi_p, miso0_p, miso1_p;
    reg cs_far, sclk_far, mosi_far, miso0_far, miso1_far;
    wire miso0_chip, miso1_chip;

    always @(posedge clk) begin
        cs_p    <= cs_n;
        sclk_p  <= sclk;
        mosi_p  <= mosi;
        miso0_p <= miso0_far;
        miso1_p <= miso1_far;
    end

    wire cs_out   = pads ? cs_p   : cs_n;
    wire sclk_out = pads ? sclk_p : sclk;
    wire mosi_out = pads ? mosi_p : mosi;
    assign miso0_in = pads ? miso0_p : miso0_far;
    assign miso1_in = pads ? miso1_p : miso1_far;

    always @(cs_out)     cs_far    <= #(line_ns) cs_out;
    always @(sclk_out)   sclk_far  <= #(line_ns) sclk_out;
    always @(mosi_out)   mosi_far  <= #(line_ns) mosi_out;
    always @(miso0_chip) miso0_far <= #(line_ns) miso0_chip;
    always @(miso1_chip) miso1_far <= #(line_ns) miso1_chip;

    wire [31:0] n_cmd0, n_cmd1;
    wire [8:0]  breach0, breach1;

    rhd_stop_model #(.CHIP(0)) u_chip0 (
        .cs_n(cs_far), .sclk(sclk_far), .mosi(mosi_far), .clr(clr),
        .miso(miso0_chip), .n_cmd(n_cmd0), .breach(breach0));
    rhd_stop_model #(.CHIP(1)) u_chip1 (
        .cs_n(cs_far), .sclk(sclk_far), .mosi(mosi_far), .clr(clr),
        .miso(miso1_chip), .n_cmd(n_cmd1), .breach(breach1));

    // ---------------- results ----------------
    reg [63:0] res [0:13];
    reg [15:0] chv [0:127];

    always @(posedge clk) begin
        if (wr_en) res[wr_addr] <= wr_res;
        if (valid) chv[ch]      <= value;
    end

    // ---------------- bus counters, in clocks at the master's pins ----------------
    integer lo_min, lo_max, ho_min, ho_max, hi_min, hi_max, len_min, len_max;
    integer now = 0, t_fall_cs = 0, t_rise_cs = 0, t_fall_sclk = 0;
    reg     cs_d = 1'b1, sclk_d = 1'b0;
    reg     fresh = 1'b1;            // the next CS fall starts a new list

    always @(posedge clk) begin
        now = now + 1;
        if (stat_clr) begin
            lo_min = 1000000; ho_min = 1000000; hi_min = 1000000; len_min = 1000000;
            lo_max = 0;       ho_max = 0;       hi_max = 0;       len_max = 0;
        end
        if (rst_n) begin
            if (!busy) fresh = 1'b1;
            if (sclk_d === 1'b1 && sclk === 1'b0) t_fall_sclk = now;
            if (cs_d === 1'b1 && cs_n === 1'b0) begin
                if (!fresh) begin
                    if (now - t_rise_cs < hi_min)  hi_min  = now - t_rise_cs;
                    if (now - t_rise_cs > hi_max)  hi_max  = now - t_rise_cs;
                    if (now - t_fall_cs < len_min) len_min = now - t_fall_cs;
                    if (now - t_fall_cs > len_max) len_max = now - t_fall_cs;
                end
                fresh     = 1'b0;
                t_fall_cs = now;
            end
            if (cs_d === 1'b0 && cs_n === 1'b1) begin
                if (now - t_fall_cs < lo_min)   lo_min = now - t_fall_cs;
                if (now - t_fall_cs > lo_max)   lo_max = now - t_fall_cs;
                if (now - t_fall_sclk < ho_min) ho_min = now - t_fall_sclk;
                if (now - t_fall_sclk > ho_max) ho_max = now - t_fall_sclk;
                t_rise_cs = now;
            end
            cs_d   = cs_n;
            sclk_d = sclk;
        end
    end
endmodule


module tb_rev1_spi_hold;

    localparam int EXPECTED_CHECKS = 108;

    reg clk = 1'b0;
    always #5.2083 clk = ~clk;

    reg       rst_n = 1'b0;
    reg       start = 1'b0, diag_go = 1'b0, clr = 1'b0, stat_clr = 1'b0, pads = 1'b0;
    reg [3:0] phase = 4'd0, spi_div = 4'd1;
    reg [7:0] line_ns = 8'd3;

    hold_rig #(.CS_HOLD(1)) r1 (
        .clk(clk), .rst_n(rst_n), .start(start), .diag_go(diag_go), .phase(phase),
        .spi_div(spi_div), .pads(pads), .line_ns(line_ns), .clr(clr), .stat_clr(stat_clr));
    hold_rig #(.CS_HOLD(2)) r2 (
        .clk(clk), .rst_n(rst_n), .start(start), .diag_go(diag_go), .phase(phase),
        .spi_div(spi_div), .pads(pads), .line_ns(line_ns), .clr(clr), .stat_clr(stat_clr));

    int checks = 0, errors = 0;

    task automatic chk(input logic ok, input string name);
        checks = checks + 1;
        if (ok === 1'b1) $display("pass: %0s", name);
        else begin
            $display("FAIL: %0s", name);
            errors = errors + 1;
        end
    endtask

    // ---------------- expected data ----------------
    // Result of list command n (0..11) from chip c, module m.
    function automatic [15:0] want(input int n, input int c, input int m);
        case (n)
            0: want = 16'h0049;
            1: want = 16'h004E;
            2: want = 16'h0054;
            3: want = 16'h0041;
            4: want = 16'h004E;
            5: want = (m == 0) ? 16'h0035 : 16'h003A;
            6: want = (c == 0) ? 16'h0001 : 16'h0002;
            7: want = 16'h0001;
            8: want = 16'h0040;
            9: want = 16'h0004;
            10: case ({c[0], m[0]})
                    2'b00: want = 16'h05FA;
                    2'b01: want = 16'h45BA;
                    2'b10: want = 16'h857A;
                    default: want = 16'hC53A;
                endcase
            default: case ({c[0], m[0]})
                    2'b00: want = 16'h0AF5;
                    2'b01: want = 16'h4AB5;
                    2'b10: want = 16'h8A75;
                    default: want = 16'hCA35;
                endcase
        endcase
    endfunction

    // 1 if every checked word of module m is right on both chips.
    function automatic logic mod_ok(input int rig, input int m);
        logic [63:0] w;
        mod_ok = 1'b1;
        for (int i = 2; i < 14; i++) begin
            w = (rig == 1) ? r1.res[i] : r2.res[i];
            for (int c = 0; c < 2; c++)
                if (w[32*c + 16*m +: 16] !== want(i - 2, c, m)) mod_ok = 1'b0;
        end
    endfunction

    task automatic wait_idle;
        repeat (4) @(negedge clk);
        while (r1.busy || r2.busy) @(negedge clk);
        repeat (60) @(negedge clk);      // cable, pads and a gap between lists
    endtask

    logic [15:0] a1, a2, b1, b2;

    task automatic scan;
        @(negedge clk); clr = 1'b1;
        @(negedge clk); clr = 1'b0;
        for (int p = 0; p < 16; p++) begin
            phase = 4'(p);
            for (int i = 0; i < 14; i++) begin
                r1.res[i] = 64'hx;
                r2.res[i] = 64'hx;
            end
            @(negedge clk); diag_go = 1'b1;
            @(negedge clk); diag_go = 1'b0;
            wait_idle;
            a1[p] = mod_ok(1, 0);
            b1[p] = mod_ok(1, 1);
            a2[p] = mod_ok(2, 0);
            b2[p] = mod_ok(2, 1);
        end
    endtask

    task automatic run_cfg(input int n, input int dv, input int ln, input int pd,
                           input [15:0] want_a, input [15:0] want_b1, input [15:0] want_b2,
                           input [8:0] want_br1, input [8:0] want_br2);
        logic [8:0] br1, br2;
        string      s;
        spi_div = 4'(dv);
        line_ns = 8'(ln);
        pads    = pd[0];
        repeat (20) @(negedge clk);
        stat_clr = 1'b1;
        @(negedge clk); stat_clr = 1'b0;
        scan;
        br1 = r1.breach0 | r1.breach1;
        br2 = r2.breach0 | r2.breach1;
        s = $sformatf("cfg %0d (SPI_DIV %0d, line %0d ns, pads %0d)", n, dv, ln, pd);
        $display("%0s: A %h/%h  B %h/%h  breach %h/%h", s, a1, a2, b1, b2, br1, br2);
        chk(a1 === want_a,   {s, ": A mask, hold 1"});
        chk(a2 === want_a,   {s, ": A mask, hold 2"});
        chk(b1 === want_b1,  {s, ": B mask, hold 1"});
        chk(b2 === want_b2,  {s, ": B mask, hold 2"});
        chk(br1 === want_br1, {s, ": breach, hold 1"});
        chk(br2 === want_br2, {s, ": breach, hold 2"});
        chk(r1.n_cmd0 === 32'd224 && r1.n_cmd1 === 32'd224, {s, ": every command taken, hold 1"});
        chk(r2.n_cmd0 === 32'd224 && r2.n_cmd1 === 32'd224, {s, ": every command taken, hold 2"});
    endtask

    // ---------------- chip-select timing ----------------
    task automatic limit(input int clocks, input real min_ns, input string name);
        real ns;
        ns = clocks * 1000.0 / 96.0;
        $display("    %0s = %0.2f ns (limit %0.1f)", name, ns, min_ns);
        chk(ns >= min_ns && clocks < 1000000, name);
    endtask

    task automatic bus_checks(input int dv);
        int    k;
        string s;
        k = dv + 1;
        s = $sformatf("SPI_DIV %0d, hold 1: ", dv);
        $display("    %0slow %0d hold %0d high %0d length %0d clocks", s,
                 r1.lo_min, r1.ho_min, r1.hi_min, r1.len_min);
        chk(r1.lo_min == 65*k && r1.lo_max == 65*k,   {s, "CS low"});
        chk(r1.ho_min == 1*k  && r1.ho_max == 1*k,    {s, "CS hold"});
        chk(r1.hi_min == 19*k && r1.hi_max == 19*k,   {s, "CS high"});
        chk(r1.len_min == 84*k && r1.len_max == 84*k, {s, "command length"});
        limit(r1.ho_min, 20.8,   {s, "tCS2"});
        limit(r1.hi_min, 154.0,  {s, "tCSOFF"});
        limit(r1.len_min, 950.0, {s, "tCYCLE"});
        s = $sformatf("SPI_DIV %0d, hold 2: ", dv);
        $display("    %0slow %0d hold %0d high %0d length %0d clocks", s,
                 r2.lo_min, r2.ho_min, r2.hi_min, r2.len_min);
        chk(r2.lo_min == 66*k && r2.lo_max == 66*k,   {s, "CS low"});
        chk(r2.ho_min == 2*k  && r2.ho_max == 2*k,    {s, "CS hold"});
        chk(r2.hi_min == 18*k && r2.hi_max == 18*k,   {s, "CS high"});
        chk(r2.len_min == 84*k && r2.len_max == 84*k, {s, "command length"});
        limit(r2.ho_min, 20.8,   {s, "tCS2"});
        limit(r2.hi_min, 154.0,  {s, "tCSOFF"});
        limit(r2.len_min, 950.0, {s, "tCYCLE"});
    endtask

    // ---------------- sweeps ----------------
    task automatic sweep_at(input int p);
        int          wa1, wb1, wa2, wb2;
        logic [15:0] exp;
        logic [7:0]  k;
        string       s;
        phase = 4'(p);
        for (int n = 0; n < 128; n++) begin
            r1.chv[n] = 16'hx;
            r2.chv[n] = 16'hx;
        end
        @(negedge clk); start = 1'b1;
        @(negedge clk); start = 1'b0;
        wait_idle;
        wa1 = 0; wb1 = 0; wa2 = 0; wb2 = 0;
        for (int n = 0; n < 128; n++) begin
            k   = {1'(n >= 64), 1'((n / 32) % 2), 6'(n % 32)};
            exp = {k, ~k};
            if ((n / 32) % 2 == 0) begin
                if (r1.chv[n] !== exp) wa1++;
                if (r2.chv[n] !== exp) wa2++;
            end else begin
                if (r1.chv[n] !== exp) wb1++;
                if (r2.chv[n] !== exp) wb2++;
            end
        end
        s = $sformatf("phase %0d: ", p);
        $display("    %0swrong channels: hold 1 A %0d B %0d, hold 2 A %0d B %0d",
                 s, wa1, wb1, wa2, wb2);
        chk(wa1 == 0, {s, "sweep hold 1, module A wrong"});
        chk(wb1 == ((p == 1) ? 0 : 64), {s, "sweep hold 1, module B wrong"});
        chk(wa2 == 0, {s, "sweep hold 2, module A wrong"});
        chk(wb2 == 0, {s, "sweep hold 2, module B wrong"});
        chk(r2.link_words === 64'h003A_0035_003A_0035, {s, "sweep hold 2, link words"});
    endtask

    // ---------------- model self-test ----------------
    reg         t_cs = 1'b1, t_sclk = 1'b0, t_mosi = 1'b0, t_clr = 1'b0;
    wire        t_miso;
    wire [31:0] t_ncmd;
    wire [8:0]  t_breach;
    reg         miso_before, miso_after;

    rhd_stop_model u_self (
        .cs_n(t_cs), .sclk(t_sclk), .mosi(t_mosi), .clr(t_clr),
        .miso(t_miso), .n_cmd(t_ncmd), .breach(t_breach));

    // One transfer, arguments in ns. MOSI toggles at CS fall and then `su`
    // before each later rise.
    task automatic xfer(input real cs1, input real hi, input real lo, input real su,
                        input real cs2, input int clocks);
        t_cs   = 1'b0;
        t_mosi = ~t_mosi;
        #(cs1);
        for (int i = 0; i < clocks; i++) begin
            t_sclk = 1'b1;
            #(hi);
            t_sclk = 1'b0;
            if (i != clocks - 1) begin
                #(lo - su);
                t_mosi = ~t_mosi;
                #(su);
            end
        end
        #(cs2);
        miso_before = t_miso;
        t_cs = 1'b1;
        #0.001;
        miso_after = t_miso;
    endtask

    task automatic row(input string name, input real cs1, input real hi, input real lo,
                       input real su, input real cs2, input real off, input int clocks,
                       input [8:0] mask);
        #2000;
        t_clr = 1'b1; #1; t_clr = 1'b0; #1;
        xfer(cs1, hi, lo, su, cs2, clocks);
        #(off);
        xfer(cs1, hi, lo, su, cs2, clocks);
        #100;
        $display("    model %0s: breach %h", name, t_breach);
        chk(t_breach === mask, {"model self-test: ", name});
    endtask

    // The three other parts of rule 8 (frame). Each starts from a quiet bus
    // with the reports cleared, commits one fault and expects bit 8 alone.
    task automatic quiet;
        #2000;
        t_clr = 1'b1; #1; t_clr = 1'b0; #1;
    endtask

    task automatic frame_report(input string name);
        #100;
        $display("    model %0s: breach %h", name, t_breach);
        chk(t_breach === 9'h100, {"model self-test: ", name});
    endtask

    task automatic frame_faults;
        // A clock pulse while chip select is high.
        quiet;
        t_sclk = 1'b1; #40; t_sclk = 1'b0;
        frame_report("rise with CS high");

        // Sixteen good clocks, but CS rises before the last one has fallen.
        quiet;
        t_cs = 1'b0;
        #40;
        for (int i = 0; i < 16; i++) begin
            t_sclk = 1'b1;
            #40;
            if (i != 15) begin
                t_sclk = 1'b0;
                #40;
            end
        end
        t_cs = 1'b1;
        #40;
        t_sclk = 1'b0;
        frame_report("SCLK high at CS rise");

        // A good transfer with MOSI unknown throughout.
        quiet;
        t_mosi = 1'bx;
        xfer(40, 40, 40, 40, 40, 16);
        frame_report("MOSI unknown");
        t_mosi = 1'b0;
    endtask

    initial begin
        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        repeat (10) @(negedge clk);

        //      n  div line pads  A         B hold 1  B hold 2  breach 1 / 2
        run_cfg(1, 1,  3,   0,    16'h0006, 16'h0002, 16'h0006, 9'h000, 9'h000);
        bus_checks(1);
        run_cfg(2, 3,  3,   0,    16'h0006, 16'h0002, 16'h0006, 9'h000, 9'h000);
        bus_checks(3);
        run_cfg(3, 1,  3,   1,    16'h000C, 16'h0004, 16'h000C, 9'h000, 9'h000);
        run_cfg(4, 3,  3,   1,    16'h0006, 16'h0002, 16'h0006, 9'h000, 9'h000);
        run_cfg(5, 1,  5,   0,    16'h0004, 16'h0000, 16'h0004, 9'h000, 9'h000);
        run_cfg(6, 3,  5,   1,    16'h0004, 16'h0000, 16'h0004, 9'h000, 9'h000);
        run_cfg(7, 0,  3,   0,    16'h0004, 16'h0000, 16'h0004, 9'h00A, 9'h008);

        spi_div = 4'd1;
        line_ns = 8'd3;
        pads    = 1'b0;
        repeat (20) @(negedge clk);
        sweep_at(1);
        sweep_at(2);

        row("good",        40, 40, 40, 40, 40, 300, 16, 9'h000);
        chk((miso_before === 1'b0 || miso_before === 1'b1) && miso_after === 1'bx,
            "MISO unknown after CS rises");

        // The last bit of the transfer above must not come back at CS fall.
        #2000;
        t_cs = 1'b0;
        #15;
        chk(t_miso === 1'bx, "MISO unknown from CS fall to the first clock");
        #40;
        t_cs = 1'b1;
        row("tCS1",        15, 40, 40, 40, 40, 300, 16, 9'h001);
        row("tCS2",        40, 40, 40, 40, 15, 300, 16, 9'h002);
        row("tCSOFF",      40, 40, 40, 40, 40, 100, 16, 9'h004);
        row("tCYCLE",      21, 21, 21, 21, 21, 160, 16, 9'h008);
        row("tSCLK + low", 40, 21, 15, 15, 40, 600, 16, 9'h050);
        row("high",        40, 15, 30, 30, 40, 600, 16, 9'h020);
        row("set-up",      40, 40, 40,  5, 40, 300, 16, 9'h080);
        row("15 clocks",   40, 40, 40, 40, 40, 300, 15, 9'h100);
        frame_faults;

        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("%0d checks", checks);
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("%0d of %0d checks failed (%0d expected)", errors, checks, EXPECTED_CHECKS);
            $fatal(1, "tb_rev1_spi_hold failed");
        end
    end

    initial begin
        #60_000_000;
        $display("FAIL: timeout");
        $fatal(1, "tb_rev1_spi_hold timed out");
    end

endmodule

`default_nettype wire
