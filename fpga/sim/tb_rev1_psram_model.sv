// ============================================================================
// tb_rev1_psram_model.sv -- the PSRAM model alone, driven bit by bit.
// ----------------------------------------------------------------------------
// The engine testbench relies on the model to complain. This bench proves that
// it does: every legal transfer first, with no report, then one deliberate
// breach of each kind, each raising exactly its own count.
//
// One host drives five buses; `bus` picks which one gets the clock and data.
// Chips a and b share bus 0 with crossed chip selects.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_psram_model;

    localparam int  EXPECTED_CHECKS = 71;
    localparam real H24 = 20.832;          // half period, 24 MHz
    localparam real H48 = 10.416;          // half period, 48 MHz

    // chip select bits
    localparam int A = 0, B = 1, SUB = 2, GONE = 3, QUAD = 4, SUB2 = 5;

    reg       m_clk = 1'b0;
    reg [3:0] m_out = 4'h0;
    reg       m_oe  = 1'b0;
    reg [5:0] ce_n  = 6'h3F;
    integer   bus   = 0;
    real      hp    = H24;

    wire [3:0] sio0, sio1, sio2, sio3, sio4;
    wire clk0 = (bus == 0) && m_clk;
    wire clk1 = (bus == 1) && m_clk;
    wire clk2 = (bus == 2) && m_clk;
    wire clk3 = (bus == 3) && m_clk;
    wire clk4 = (bus == 4) && m_clk;

    assign sio0 = (m_oe && bus == 0) ? m_out : 4'bz;
    assign sio1 = (m_oe && bus == 1) ? m_out : 4'bz;
    assign sio2 = (m_oe && bus == 2) ? m_out : 4'bz;
    assign sio3 = (m_oe && bus == 3) ? m_out : 4'bz;
    assign sio4 = (m_oe && bus == 4) ? m_out : 4'bz;

    pullup (sio0[0]); pullup (sio0[1]); pullup (sio0[2]); pullup (sio0[3]);
    pullup (sio1[0]); pullup (sio1[1]); pullup (sio1[2]); pullup (sio1[3]);
    pullup (sio2[0]); pullup (sio2[1]); pullup (sio2[2]); pullup (sio2[3]);
    pullup (sio3[0]); pullup (sio3[1]); pullup (sio3[2]); pullup (sio3[3]);
    pullup (sio4[0]); pullup (sio4[1]); pullup (sio4[2]); pullup (sio4[3]);

    wire [3:0] sio = (bus == 0) ? sio0 : (bus == 1) ? sio1 : (bus == 2) ? sio2 :
                     (bus == 3) ? sio3 : sio4;

    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0))
        u_a (.ce_n(ce_n[A]), .clk(clk0), .sio(sio0), .other_ce_n(ce_n[B]));
    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0))
        u_b (.ce_n(ce_n[B]), .clk(clk0), .sio(sio0), .other_ce_n(ce_n[A]));
    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0), .ID0(8'h0D), .ID2(8'h40))
        u_sub (.ce_n(ce_n[SUB]), .clk(clk1), .sio(sio1), .other_ce_n(1'b1));
    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0), .PRESENT(0))
        u_gone (.ce_n(ce_n[GONE]), .clk(clk2), .sio(sio2), .other_ce_n(1'b1));
    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0), .START_QPI(1))
        u_quad (.ce_n(ce_n[QUAD]), .clk(clk3), .sio(sio3), .other_ce_n(1'b1));
    psram_model #(.MEM_AW(12), .QUIET(1), .T_PU_NS(1000.0), .ID0(8'h0D), .ID2(8'h40))
        u_sub2 (.ce_n(ce_n[SUB2]), .clk(clk4), .sio(sio4), .other_ce_n(1'b1));

    integer checks = 0;
    integer errors = 0;

    task chk(input bit cond, input [8*24-1:0] name);
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL: %0s (at %0.1f ns)", name, $realtime);
                $display("  a: tcem %0d tcph %0d both %0d op %0d tog %0d page %0d len %0d order %0d wait %0d timing %0d freq %0d addr %0d xin %0d",
                         u_a.n_err_tcem, u_a.n_err_tcph, u_a.n_err_both, u_a.n_err_opcode,
                         u_a.n_err_toggle, u_a.n_err_page, u_a.n_err_len, u_a.n_err_order,
                         u_a.n_err_wait, u_a.n_err_timing, u_a.n_err_freq, u_a.n_err_addr,
                         u_a.n_err_xin);
                $display("  totals a %0d b %0d sub %0d gone %0d quad %0d sub2 %0d",
                         u_a.err_total(), u_b.err_total(), u_sub.err_total(),
                         u_gone.err_total(), u_quad.err_total(), u_sub2.err_total());
            end
        end
    endtask

    function integer all_errors();
        all_errors = u_a.err_total() + u_b.err_total() + u_sub.err_total()
                   + u_gone.err_total() + u_quad.err_total() + u_sub2.err_total();
    endfunction

    task clear_all;
        begin
            u_a.clear_errors; u_b.clear_errors; u_sub.clear_errors;
            u_gone.clear_errors; u_quad.clear_errors; u_sub2.clear_errors;
        end
    endtask

    // ---- bit-level host ----------------------------------------------------
    // Each clock starts with the clock low (a falling edge), and ends low.
    task clk_nib(input [3:0] v, input bit oe);
        begin
            m_oe  = oe;
            m_out = v;
            #(hp) m_clk = 1'b1;
            #(hp) m_clk = 1'b0;
        end
    endtask

    task select(input integer who);
        begin
            bus = (who == A || who == B) ? 0 : (who == SUB) ? 1 : (who == GONE) ? 2 :
                  (who == QUAD) ? 3 : 4;
            ce_n[who] = 1'b0;
        end
    endtask

    task deselect;
        begin
            #(hp) ce_n = 6'h3F;
            m_oe = 1'b0;
        end
    endtask

    task gap;
        #200;
    endtask

    task bits8(input [7:0] op);
        integer i;
        for (i = 7; i >= 0; i = i - 1) clk_nib({3'b000, op[i]}, 1'b1);
    endtask

    task byte4(input [7:0] v);
        begin
            clk_nib(v[7:4], 1'b1);
            clk_nib(v[3:0], 1'b1);
        end
    endtask

    task addr4(input [23:0] ad);
        begin
            byte4(ad[23:16]); byte4(ad[15:8]); byte4(ad[7:0]);
        end
    endtask

    task cmd_spi(input integer who, input [7:0] op);
        begin
            select(who); bits8(op); deselect; gap;
        end
    endtask

    task cmd_quad(input integer who, input [7:0] op);
        begin
            select(who); byte4(op); deselect; gap;
        end
    endtask

    reg [7:0] wbuf [0:63];
    reg [7:0] rbuf [0:63];

    task write_burst(input integer who, input [23:0] ad, input integer n);
        integer i;
        begin
            select(who);
            byte4(8'h38); addr4(ad);
            for (i = 0; i < n; i = i + 1) byte4(wbuf[i]);
            deselect; gap;
        end
    endtask

    task read_head(input integer who, input [23:0] ad);
        integer i;
        begin
            select(who);
            byte4(8'hEB); addr4(ad);
            for (i = 0; i < 6; i = i + 1) clk_nib(4'h0, 1'b0);
        end
    endtask

    // one read clock: take the lines just before the rising edge
    task get_nib(output [3:0] v);
        begin
            m_oe = 1'b0;
            #(hp) v = sio;
            m_clk = 1'b1;
            #(hp) m_clk = 1'b0;
        end
    endtask

    task read_burst(input integer who, input [23:0] ad, input integer n);
        integer i;
        reg [3:0] h, l;
        begin
            read_head(who, ad);
            for (i = 0; i < n; i = i + 1) begin
                get_nib(h); get_nib(l);
                rbuf[i] = {h, l};
            end
            deselect; gap;
        end
    endtask

    reg [23:0] id;                        // {byte0, byte1, byte2}
    reg        floats;                    // every sample was all ones

    task read_id(input integer who);
        integer i;
        reg [3:0] v;
        begin
            select(who);
            bits8(8'h9F);
            for (i = 0; i < 24; i = i + 1) clk_nib(4'h0, i < 23);
            floats = 1'b1;
            for (i = 0; i < 24; i = i + 1) begin
                get_nib(v);
                id = {id[22:0], v[1]};
                if (v !== 4'b1111) floats = 1'b0;
            end
            deselect; gap;
        end
    endtask

    task startup(input integer who);
        begin
            cmd_quad(who, 8'hF5);
            cmd_spi(who, 8'h66);
            cmd_spi(who, 8'h99);
            read_id(who);
        end
    endtask

    task fill(input integer n, input [7:0] seed);
        integer i;
        for (i = 0; i < n; i = i + 1) wbuf[i] = seed + 8'(i * 7);
    endtask

    function automatic bit same(input integer n);
        integer i;
        begin
            same = 1'b1;
            for (i = 0; i < n; i = i + 1)
                if (rbuf[i] !== wbuf[i]) same = 1'b0;
        end
    endfunction

    // A breach on chip a: exactly one count, and it is this one.
    task only_a(input integer count, input [8*24-1:0] name);
        begin
            chk(count == 1 && all_errors() == 1, name);
            clear_all;
        end
    endtask

    integer i, n_before;
    reg [3:0] v, v1, v2, v3, v4;

    initial begin
        // ---- a command before the power-up wait -----------------------------
        #100;
        cmd_quad(A, 8'hF5);
        only_a(u_a.n_err_wait, "r_wait_pu");
        #1000;

        // ---- legal traffic: no report at all --------------------------------
        chk(u_a.qpi === 1'b0, "starts in one-line mode");
        n_before = u_a.n_exit_spi;
        startup(A);
        chk(id === 24'h9D5D80, "legal_startup id");
        cmd_spi(A, 8'h35);
        chk(u_a.qpi === 1'b1 && u_a.n_exit_spi == n_before + 1, "legal_startup qpi");
        chk(all_errors() == 0, "legal_startup");

        for (i = 0; i < 2; i = i + 1) begin
            hp = i ? H48 : H24;
            fill(32, i ? 8'h5B : 8'hC1);
            write_burst(A, 24'h000100, 32);
            read_burst(A, 24'h000100, 32);
            chk(same(32), "legal_rw data");
            chk(all_errors() == 0, "legal_rw");
        end

        hp = H48;
        fill(8, 8'h11);
        write_burst(A, 24'h0003F8, 8);
        read_burst(A, 24'h0003F8, 8);
        chk(same(8), "legal_page_end data");
        chk(all_errors() == 0, "legal_page_end");
        chk(u_a.last_addr === 24'h0003F8, "last_addr");
        hp = H24;

        chk(u_quad.qpi === 1'b1, "quad starts in quad mode");
        cmd_quad(QUAD, 8'hF5);
        chk(u_quad.qpi === 1'b0 && u_quad.n_exit == 1, "legal_exit");
        chk(all_errors() == 0, "legal_exit quiet");

        // chip select low for 3.9 us
        select(A);
        byte4(8'h38); addr4(24'h000200); byte4(8'h77);
        #(3900.0 - 10 * 2 * H24 - hp);
        deselect; gap;
        chk(all_errors() == 0, "legal_tcem_edge");

        // chip select high for exactly one period
        hp = H48;
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h12); deselect;
        #(2 * H48);
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h34); deselect; gap;
        chk(all_errors() == 0, "legal_tcph_edge");
        hp = H24;

        startup(SUB);
        chk(id === 24'h0D5D40, "sub_id");
        chk(all_errors() == 0, "sub_id quiet");

        read_id(GONE);
        chk(id === 24'hFFFFFF && floats, "gone_floats");
        chk(all_errors() == 0, "gone_floats quiet");

        // ---- the data window, and release ----------------------------------
        wbuf[0] = 8'hA5; wbuf[1] = 8'h3C;
        write_burst(A, 24'h000300, 2);
        read_head(A, 24'h000300);        // ends just after the fall of clock 13
        #1.4 v1 = sio;
        #0.2 v2 = sio;
        #5.3 v3 = sio;
        #0.2 v4 = sio;
        chk(v1 === 4'hF && v2 === 4'hx && v3 === 4'hx && v4 === 4'hA, "window first");
        get_nib(v);                      // clock 14 ends with a fall: A gives way to 5
        #1.4 v1 = sio;
        #0.2 v2 = sio;
        #5.3 v3 = sio;
        #0.2 v4 = sio;
        chk(v1 === 4'hA && v2 === 4'hx && v3 === 4'hx && v4 === 4'h5, "window");
        get_nib(v);
        get_nib(v);
        get_nib(v);
        #10 chk(u_a.driving === 1'b1 && sio !== 4'hF, "driving before release");
        ce_n = 6'h3F;
        #0.1 chk(sio === 4'hF && u_a.driving === 1'b0, "release");
        gap;
        chk(all_errors() == 0, "window quiet");

        // ---- one breach at a time, quad mode --------------------------------
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h77);
        #(4100.0 - 10 * 2 * H24 - hp);
        deselect; gap;
        only_a(u_a.n_err_tcem, "r_tcem");

        // a stuck chip select is reported while the clocks still run
        select(A); byte4(8'h38); addr4(24'h000200);
        for (i = 0; i < 50; i = i + 1) byte4(8'h55);     // 108 clocks, 4.5 us
        chk(u_a.n_err_tcem == 1 && all_errors() == 1, "r_tcem_clocking");
        deselect; gap;
        only_a(u_a.n_err_tcem, "r_tcem_once");

        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h12); deselect;
        #30;
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h34); deselect; gap;
        only_a(u_a.n_err_tcph, "r_tcph");

        // 30 ns high is one period at 48 MHz but not at 24 MHz. Each order of
        // the two speeds is seen by only one of the model's two tests.
        hp = H48;
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h12); deselect;
        #30;
        hp = H24;
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h34); deselect; gap;
        only_a(u_a.n_err_tcph, "r_tcph_next_slow");

        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h12); deselect;
        #30;
        hp = H48;
        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h34); deselect; gap;
        only_a(u_a.n_err_tcph, "r_tcph_prev_slow");
        hp = H24;

        cmd_quad(A, 8'h9F);
        only_a(u_a.n_err_opcode, "r_op_qpi");

        fill(4, 8'h40);
        write_burst(A, 24'h0003FE, 4);
        chk(u_a.mem[0] === wbuf[2] && u_a.mem[1] === wbuf[3], "page write wraps");
        only_a(u_a.n_err_page, "r_page_wr");

        read_burst(A, 24'h0003FE, 4);
        chk(same(4), "page read wraps");
        only_a(u_a.n_err_page, "r_page_rd");

        select(A); byte4(8'h38); addr4(24'h000200); byte4(8'h12); clk_nib(4'h3, 1'b1);
        deselect; gap;
        only_a(u_a.n_err_len, "r_len_nib");

        // x on one address nibble of a read
        select(A); byte4(8'hEB); clk_nib(4'h0, 1); clk_nib(4'h0, 1); clk_nib(4'h0, 1);
        clk_nib(4'bxxxx, 1); clk_nib(4'h0, 1); clk_nib(4'h0, 1);
        for (i = 0; i < 6; i = i + 1) clk_nib(4'h0, 1'b0);
        get_nib(v); get_nib(v);
        deselect; gap;
        only_a(u_a.n_err_xin, "r_xin");

        fill(1, 8'h99);
        write_burst(A, 24'h001000, 1);
        only_a(u_a.n_err_addr, "r_addr");

        // one line at a time, so that each of the four is tested
        for (i = 0; i < 4; i = i + 1) begin
            // data changes 1 ns before a rising edge
            select(A); byte4(8'h38); addr4(24'h000200);
            m_oe = 1; m_out = 4'h0;
            #(hp - 1.0) m_out = 4'h1 << i;
            #1.0 m_clk = 1;
            #(hp) m_clk = 0;
            clk_nib(4'h3, 1);
            deselect; gap;
            only_a(u_a.n_err_timing, "r_setup");

            // data changes 1 ns after a rising edge
            select(A); byte4(8'h38); addr4(24'h000200);
            m_oe = 1; m_out = 4'h0;
            #(hp) m_clk = 1;
            #1.0 m_out = 4'h1 << i;
            #(hp - 1.0) m_clk = 0;
            clk_nib(4'h3, 1);
            deselect; gap;
            only_a(u_a.n_err_timing, "r_hold");
        end

        // first rising edge 1 ns after chip select
        m_oe = 1; m_out = 4'h3; bus = 0;
        #20 select(A);
        #1.0 m_clk = 1;
        #(hp) m_clk = 0;
        clk_nib(4'h8, 1); addr4(24'h000200); byte4(8'h12);
        deselect; gap;
        only_a(u_a.n_err_timing, "r_css");

        // chip select rises 1 ns after the last rising edge
        select(A); byte4(8'h38); addr4(24'h000200); clk_nib(4'h1, 1);
        m_out = 4'h2;
        #(hp) m_clk = 1;
        #1.0 ce_n = 6'h3F;
        #(hp) m_clk = 0;
        m_oe = 0; gap;
        only_a(u_a.n_err_timing, "r_csh");

        // clock high when chip select falls
        bus = 0; m_clk = 1;
        #50 select(A);
        #10 m_clk = 0;
        byte4(8'h38); addr4(24'h000200); byte4(8'h12);
        deselect; gap;
        only_a(u_a.n_err_timing, "r_clkhi");

        cmd_quad(A, 8'hC0);
        only_a(u_a.n_err_toggle, "r_tog_qpi");

        // with C0h in force the burst wraps at 32 bytes
        fill(4, 8'h60);
        write_burst(A, 24'h00051E, 4);
        chk(u_a.mem[12'h500] === wbuf[2] && u_a.mem[12'h501] === wbuf[3] &&
            u_a.n_err_page == 1 && all_errors() == 1, "wrap at 32");
        clear_all;
        cmd_quad(A, 8'hC0);              // back to the 1024 wrap
        clear_all;
        write_burst(A, 24'h00051E, 4);
        chk(u_a.mem[12'h51E] === wbuf[0] && u_a.mem[12'h51F] === wbuf[1] &&
            u_a.mem[12'h520] === wbuf[2] && u_a.mem[12'h521] === wbuf[3] &&
            all_errors() == 0, "wrap at 1024 again");

        // ---- one-line mode --------------------------------------------------
        cmd_quad(A, 8'hF5);
        chk(u_a.qpi === 1'b0 && all_errors() == 0, "back to one-line");

        bus = 0;
        ce_n[A] = 1'b0;
        #20 ce_n[B] = 1'b0;
        bits8(8'h66);
        deselect; gap;
        chk(u_a.n_err_both == 1 && u_b.n_err_both == 1 && all_errors() == 2, "r_both");
        clear_all;
        cmd_spi(A, 8'h99);
        cmd_spi(B, 8'h99);
        chk(all_errors() == 0, "r_both clean up");

        cmd_spi(A, 8'hAB);
        only_a(u_a.n_err_opcode, "r_op_spi");

        cmd_spi(A, 8'hC0);
        only_a(u_a.n_err_toggle, "r_tog_spi");
        cmd_spi(A, 8'hC0);
        clear_all;

        select(A); bits8(8'h35); clk_nib(4'h0, 1); deselect; gap;
        chk(u_a.qpi === 1'b0, "bad length has no effect");
        only_a(u_a.n_err_len, "r_len_cmd");

        select(A); deselect; gap;
        only_a(u_a.n_err_len, "r_len_noclk");

        n_before = u_a.n_reset;
        cmd_spi(A, 8'h99);
        chk(u_a.n_reset == n_before, "99h alone does nothing");
        only_a(u_a.n_err_order, "r_order_a");

        cmd_spi(A, 8'h66);
        read_id(A);
        only_a(u_a.n_err_order, "r_order_b");

        // the two-clock exit straight after 66h
        cmd_spi(A, 8'h66);
        select(A); clk_nib(4'h1, 1); clk_nib(4'h1, 1); deselect; gap;
        only_a(u_a.n_err_order, "r_order_exit");

        read_id(SUB2);
        chk(u_sub2.n_err_order == 1 && all_errors() == 1, "r_order_sub");
        clear_all;

        cmd_spi(A, 8'h66);
        select(A); bits8(8'h99); deselect;
        #45;
        cmd_spi(A, 8'h66);
        only_a(u_a.n_err_wait, "r_wait_rst");
        cmd_spi(A, 8'h99);

        hp = 4.0;                        // 8 ns period
        cmd_spi(A, 8'h66);
        only_a(u_a.n_err_freq, "r_freq");
        hp = H24;
        cmd_spi(A, 8'h99);
        chk(all_errors() == 0, "after r_freq");

        hp = H48;
        read_id(SUB);
        chk(u_sub.n_err_freq == 1 && all_errors() == 1, "r_freq_sub");
        clear_all;
        hp = H24;

        // ---- result ---------------------------------------------------------
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("%0d checks", checks);
            $display("ALL CHECKS PASSED");
            $finish;
        end
        $fatal(1, "%0d errors, %0d checks of %0d", errors, checks, EXPECTED_CHECKS);
    end

    initial begin
        #2_000_000;
        $fatal(1, "watchdog");
    end

endmodule

`default_nettype wire
