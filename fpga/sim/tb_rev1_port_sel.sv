// ============================================================================
// tb_rev1_port_sel.sv -- the headstage port select.
// ----------------------------------------------------------------------------
// Every switch combination, the override, idle levels on the unselected ports,
// the latency of a change, and above all that the selection never moves while
// chip select is low. Inputs change 1 ns after a rising edge and are sampled
// before the next one.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_port_sel;

    localparam int EXPECTED_CHECKS = 98;

    integer checks = 0;
    integer errors = 0;

    task automatic chk(input bit cond, input string name);
        begin
            checks = checks + 1;
            if (cond !== 1'b1) begin
                errors = errors + 1;
                $display("  FAIL  %s  at %0t", name, $time);
            end
        end
    endtask

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg        rst_n    = 1'b0;
    reg  [3:0] conn_sel = 4'h0;
    reg        ovr_en   = 1'b0;
    reg  [1:0] ovr_port = 2'd0;
    reg        cs_n     = 1'b0, sclk = 1'b1, mosi = 1'b1;
    reg  [3:0] p_miso1  = 4'h0, p_miso2 = 4'h0;

    wire       miso0, miso1;
    wire [3:0] p_cs_n, p_sclk, p_mosi, p_off;
    wire [1:0] active_port;

    port_sel dut (
        .clk(clk), .rst_n(rst_n), .conn_sel(conn_sel),
        .ovr_en(ovr_en), .ovr_port(ovr_port),
        .cs_n(cs_n), .sclk(sclk), .mosi(mosi), .miso0(miso0), .miso1(miso1),
        .p_cs_n(p_cs_n), .p_sclk(p_sclk), .p_mosi(p_mosi), .p_off(p_off),
        .p_miso1(p_miso1), .p_miso2(p_miso2), .active_port(active_port));

    // ---------------- monitors ----------------
    integer moved_bad = 0;       // active_port changed at an edge with cs_n low
    integer multi_bad = 0;       // two port chip selects low at once
    integer lead_bad  = 0;       // chip select low on a port that was off a clock ago
    integer off_low   = 0;       // chip select low on a port that is off now
    reg [3:0] off_d   = 4'h0;
    always @(posedge clk) off_d <= p_off;       // as the pad flip-flop sees it

    always @(posedge clk) begin : mon_moved
        reg       cs_b, rst_b;
        reg [1:0] ap_b;
        cs_b = cs_n; rst_b = rst_n; ap_b = active_port;
        #0.5;
        if (rst_b === 1'b1 && cs_b === 1'b0 && active_port !== ap_b)
            moved_bad = moved_bad + 1;
    end

    always @(negedge clk) begin
        #4;
        if ((3'(!p_cs_n[0]) + 3'(!p_cs_n[1]) + 3'(!p_cs_n[2]) + 3'(!p_cs_n[3])) > 3'd1)
            multi_bad = multi_bad + 1;
        if ((~p_cs_n & p_off) != 4'h0) off_low  = off_low + 1;
        if ((~p_cs_n & off_d) != 4'h0) lead_bad = lead_bad + 1;
    end

    // ---------------- helpers ----------------
    task automatic step(input integer n);
        repeat (n) begin @(posedge clk); #1; end
    endtask

    // Set the selection with chip select high and let it settle.
    task automatic settle;
        begin
            cs_n = 1'b1;
            step(5);
        end
    endtask

    // Port k follows all 8 values of the core lines, the others stay idle.
    task automatic routed_to(input integer k, output bit ok);
        integer v, j;
        begin
            ok = (active_port === 2'(k)) && (p_off === ~(4'b0001 << k));
            for (v = 0; v < 8; v = v + 1) begin
                {cs_n, sclk, mosi} = 3'(v);
                #2;
                for (j = 0; j < 4; j = j + 1) begin
                    if (j == k) begin
                        if (p_cs_n[j] !== cs_n || p_sclk[j] !== sclk ||
                            p_mosi[j] !== mosi) ok = 1'b0;
                    end else begin
                        if (p_cs_n[j] !== 1'b1 || p_sclk[j] !== 1'b0 ||
                            p_mosi[j] !== 1'b0) ok = 1'b0;
                    end
                end
                step(1);
            end
            cs_n = 1'b1;
            step(1);
        end
    endtask

    // ---------------- reference model for the random run ----------------
    reg [3:0] m_s1 = 4'h0, m_s2 = 4'h0;
    reg [1:0] m_ap = 2'd0;

    function automatic [1:0] lowest(input [3:0] s);
        casez (s)
            4'b???1: lowest = 2'd0;
            4'b??10: lowest = 2'd1;
            4'b?100: lowest = 2'd2;
            4'b1000: lowest = 2'd3;
            default: lowest = 2'd0;
        endcase
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            m_s1 <= 4'h0; m_s2 <= 4'h0; m_ap <= 2'd0;
        end else begin
            m_s1 <= conn_sel;
            m_s2 <= m_s1;
            if (cs_n) m_ap <= ovr_en ? ovr_port : lowest(m_s2);
        end
    end

    // Expected port for switch value 0..15, written out, not computed.
    // (One assignment per entry: Icarus 12 cannot assign a whole array.)
    int exp_sw [0:15];
    initial begin
        exp_sw[0]  = 0; exp_sw[1]  = 0; exp_sw[2]  = 1; exp_sw[3]  = 0;
        exp_sw[4]  = 2; exp_sw[5]  = 0; exp_sw[6]  = 1; exp_sw[7]  = 0;
        exp_sw[8]  = 3; exp_sw[9]  = 0; exp_sw[10] = 1; exp_sw[11] = 0;
        exp_sw[12] = 2; exp_sw[13] = 0; exp_sw[14] = 1; exp_sw[15] = 0;
    end

    integer n, k, j, i, bad;
    bit     ok, ok2;

    initial begin
        // ---- reset ----
        {cs_n, sclk, mosi} = 3'b011;
        conn_sel = 4'b0100;
        step(3);
        chk(p_cs_n === 4'hF && p_sclk === 4'h0 && p_mosi === 4'h0 &&
            active_port === 2'd0, "reset idles every port");
        chk(p_off === 4'h0, "reset: no port is off");
        cs_n = 1'b1;
        conn_sel = 4'h0;
        rst_n = 1'b1;
        step(3);

        // ---- every switch value ----
        for (n = 0; n < 16; n = n + 1) begin
            conn_sel = 4'(n);
            settle;
            routed_to(exp_sw[n], ok);
            chk(ok, $sformatf("switch value %0d", n));
        end

        // ---- MISO ----
        ovr_en = 1'b1;
        for (k = 0; k < 4; k = k + 1) begin
            ovr_port = 2'(k);
            settle;
            ok = (active_port === 2'(k));
            for (i = 0; i < 256; i = i + 1) begin
                {p_miso1, p_miso2} = 8'(i);
                #0.01;
                if (miso0 !== p_miso1[k] || miso1 !== p_miso2[k]) ok = 1'b0;
            end
            step(1);
            chk(ok, $sformatf("miso port %0d", k));
        end

        // ---- override beats every switch value ----
        for (k = 0; k < 4; k = k + 1) begin
            for (n = 0; n < 16; n = n + 1) begin
                ovr_port = 2'(k);
                conn_sel = 4'(n);
                settle;
                routed_to(k, ok);
                chk(ok, $sformatf("override %0d, switch %0d", k, n));
            end
        end

        conn_sel = 4'b0100;
        ovr_port = 2'd1;
        settle;
        ok = (active_port === 2'd1);
        ovr_en = 1'b0;
        settle;
        routed_to(2, ok2);
        chk(ok && ok2, "override off");

        // ---- latency ----
        conn_sel = 4'b0001;
        settle;
        step(1);                         // just after an edge
        conn_sel = 4'b1000;
        step(1); ok = (active_port === 2'd0);                 // E0
        step(1); ok = ok && (active_port === 2'd0);           // E1
        step(1); ok = ok && (active_port === 2'd3);           // E2
        chk(ok, "switch latency");

        settle;
        ovr_port = 2'd1;
        ovr_en   = 1'b1;
        ok = (active_port === 2'd3);
        step(1);
        chk(ok && active_port === 2'd1, "override latency");

        // ---- held while selected ----
        ovr_en   = 1'b0;
        conn_sel = 4'b0001;
        settle;
        cs_n = 1'b0;
        conn_sel = 4'b0100;
        step(5);
        chk(p_off === 4'b1010, "both ports on while the change waits");
        ok = 1'b1;
        repeat (50) begin step(1); if (active_port !== 2'd0) ok = 1'b0; end
        cs_n = 1'b1;
        step(1);
        chk(ok && active_port === 2'd2, "held while selected, switch");

        cs_n = 1'b0;
        ovr_port = 2'd3;
        ovr_en   = 1'b1;
        ok = 1'b1;
        repeat (50) begin step(1); if (active_port !== 2'd2) ok = 1'b0; end
        cs_n = 1'b1;
        step(1);
        chk(ok && active_port === 2'd3, "held while selected, override");

        // ---- change on the edge where chip select falls ----
        ovr_port = 2'd1;
        settle;
        ovr_port = 2'd2;                 // seen by the next edge
        ok = (active_port === 2'd1) && (p_cs_n === 4'hF);
        @(posedge clk);
        cs_n <= 1'b0;                    // the core's chip select is a register
        #1;
        ok = ok && active_port === 2'd2 && p_cs_n === 4'b1011;
        repeat (10) begin step(1); if (p_cs_n !== 4'b1011) ok = 1'b0; end
        chk(ok, "change as chip select falls");
        cs_n = 1'b1;

        // ---- random ----
        step(2);
        bad = 0;
        for (i = 0; i < 20000; i = i + 1) begin
            if ($urandom_range(0, 9) == 0) conn_sel = 4'($urandom);
            if ($urandom_range(0, 29) == 0) ovr_en  = 1'($urandom);
            if ($urandom_range(0, 9) == 0) ovr_port = 2'($urandom);
            if ($urandom_range(0, 3) == 0) cs_n     = 1'($urandom);
            rst_n = ($urandom_range(0, 499) != 0);
            sclk = 1'($urandom); mosi = 1'($urandom);
            p_miso1 = 4'($urandom); p_miso2 = 4'($urandom);
            #7;
            if (active_port !== m_ap) bad = bad + 1;
            if (miso0 !== p_miso1[m_ap] || miso1 !== p_miso2[m_ap]) bad = bad + 1;
            for (j = 0; j < 4; j = j + 1) begin
                if (rst_n && m_ap == 2'(j)) begin
                    if (p_cs_n[j] !== cs_n || p_sclk[j] !== sclk ||
                        p_mosi[j] !== mosi) bad = bad + 1;
                end else if (p_cs_n[j] !== 1'b1 || p_sclk[j] !== 1'b0 ||
                             p_mosi[j] !== 1'b0) begin
                    bad = bad + 1;
                end
                if (p_off[j] !== (rst_n && m_ap != 2'(j) &&
                                  (ovr_en ? ovr_port : lowest(m_s2)) != 2'(j)))
                    bad = bad + 1;
            end
            step(1);
        end
        chk(bad == 0, "random run");

        chk(moved_bad == 0, "never moved while selected");
        chk(multi_bad == 0, "at most one port active");
        chk(off_low == 0, "never selected while off");
        chk(lead_bad == 0, "on for a clock before chip select falls");

        $display("\n=== %0d error(s) over %0d checks ===", errors, checks);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("errors = %0d, checks = %0d of %0d", errors, checks, EXPECTED_CHECKS);
            $fatal(1, "checks failed");
        end
    end

    initial begin
        #5_000_000;
        $display("TIMEOUT");
        $fatal(1, "timeout");
    end

endmodule

`default_nettype wire
