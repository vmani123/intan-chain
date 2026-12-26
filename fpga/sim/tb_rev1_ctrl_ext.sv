`timescale 1ns/1ps
// ============================================================================
// tb_rev1_ctrl_ext.sv -- ctrl_regs extension bus and parameters, over UART.
// ----------------------------------------------------------------------------
// Four units, each on its own serial wires:
//   X  ctrl_regs with the bus on, Rev1-like parameters, and a responder
//   D  ctrl_regs with all defaults, and the same responder
//   T  rx_top with non-default parameters
//   U  rx_top with all defaults
// The responder's answer is right on one clock only, the one ctrl_regs must
// sample, and wrong on every other, so an early or late sample fails.
// ============================================================================

`default_nettype none

module ext_unit #(
    parameter logic [31:0] ID_VALUE      = 32'h1C10_0002,
    parameter int          SPI_DIV_RESET = 0,
    parameter int          SPI_DIV_MIN   = 0,
    parameter bit          EXT_EN        = 1'b0,
    parameter bit          DEFAULTS      = 1'b0    // 1: no parameter is overridden
) (
    input  wire clk,
    input  wire rst,
    input  wire rx,
    output wire tx
);
    wire [7:0]  rx_data, tx_data;
    wire        rx_valid, tx_send, tx_ready;
    wire        ext_wr, ext_rd;
    wire [7:0]  ext_addr;
    wire [31:0] ext_wdata;
    reg         ext_ack;
    reg  [31:0] ext_rdata;

    uart_rx #(.CLK_HZ(40_000_000), .BAUD(5_000_000)) u_rx (
        .clk(clk), .rst(rst), .rx(rx), .data(rx_data), .valid(rx_valid));

`define EXT_PORTS \
        .clk(clk), .rst(rst), .rx_data(rx_data), .rx_valid(rx_valid), \
        .tx_data(tx_data), .tx_send(tx_send), .tx_ready(tx_ready), \
        .ctrl(), .sample_period(), .phase_select(), .mode(), .spi_div(), \
        .clear_counters_stb(), .diag_ptr(), .diag_len(), .diag_cmd_we(), \
        .diag_cmd_wdata(), .diag_go_stb(), \
        .frames(32'd0), .dgrams(32'd0), .fifo_high(32'd0), .overruns(32'd0), \
        .stalls(32'd0), .spi_cycles(32'd0), .link_checks(32'd0), \
        .link_err0(32'd0), .link_err1(32'd0), .link_last0(32'd0), \
        .link_last1(32'd0), .miso_stat(32'd0), .miso_edges0(32'd0), \
        .miso_edges1(32'd0), .caps(32'd0), .diag_status(3'd0), \
        .diag_cmd_rd(16'd0), .diag_res0(32'd0), .diag_res1(32'd0), \
        .diag_raw0(78'd0), .diag_raw1(78'd0), \
        .ext_wr(ext_wr), .ext_rd(ext_rd), .ext_addr(ext_addr), \
        .ext_wdata(ext_wdata), .ext_ack(ext_ack), .ext_rdata(ext_rdata)

    generate
        if (DEFAULTS) begin : g_def
            ctrl_regs u_regs (`EXT_PORTS);
        end else begin : g_par
            ctrl_regs #(.ID_VALUE(ID_VALUE), .SPI_DIV_RESET(SPI_DIV_RESET),
                        .SPI_DIV_MIN(SPI_DIV_MIN), .EXT_EN(EXT_EN)) u_regs (`EXT_PORTS);
        end
    endgenerate
`undef EXT_PORTS

    uart_tx #(.CLK_HZ(40_000_000), .BAUD(5_000_000)) u_tx (
        .clk(clk), .rst(rst), .data(tx_data), .send(tx_send),
        .busy(), .ready(tx_ready), .tx(tx));

    // ---------------- responder ----------------
    // 64 words; 40-4F and 7F exist; 4F is read-only.
    reg [31:0] mem [0:63];
    integer    n_wr = 0, n_rd = 0, n_bad = 0;
    reg        stb_d = 1'b0;

    initial for (int i = 0; i < 64; i++) mem[i] = 32'd0;

    // Bit 7 is not decoded: ext_addr never has it set, so a bus decode that lets
    // C1 through gets an answer here and the reply shows it.
    function automatic logic exists(input logic [7:0] a);
        exists = (a[6:0] >= 7'h40 && a[6:0] <= 7'h4F) || (a[6:0] == 7'h7F);
    endfunction

    wire stb = ext_wr === 1'b1 || ext_rd === 1'b1;

    always @(posedge clk) begin
        if (stb) begin
            ext_ack   <= exists(ext_addr) && !(ext_wr && ext_addr == 8'h4F);
            ext_rdata <= mem[ext_addr[5:0]];
            if (ext_wr && exists(ext_addr) && ext_addr != 8'h4F)
                mem[ext_addr[5:0]] <= ext_wdata;
        end else begin
            // With the bus off the idle answer is "yes", which must be ignored.
            ext_ack   <= EXT_EN ? !exists(ext_addr) : 1'b1;
            ext_rdata <= 32'hBAD0_BAD0;
        end

        if (ext_wr === 1'b1) n_wr++;
        if (ext_rd === 1'b1) n_rd++;
        if (ext_wr === 1'b1 && ext_rd === 1'b1) n_bad++;
        if (stb && stb_d) n_bad++;
        if (stb && !(ext_addr >= 8'h40 && ext_addr <= 8'h7F)) n_bad++;
        if (!rst && !(ext_addr >= 8'h40 && ext_addr <= 8'h7F)) n_bad++;
        stb_d <= stb;
    end
endmodule


// Chip-select timing at an rx_top's pins, in clocks.
module cs_meter (
    input  wire clk,
    input  wire rst_n,
    input  wire cs_n,
    input  wire sclk
);
    integer n_lo = 0, n_ho = 0, n_hi = 0;
    integer lo_min = 1000000, lo_max = 0, ho_min = 1000000, ho_max = 0;
    integer hi_min = 1000000, hi_max = 0;
    integer now = 0, t_fall = 0, t_rise = 0, t_sfall = 0;
    reg     cs_d = 1'b1, sclk_d = 1'b0;
    reg     seen = 1'b0;

    always @(posedge clk) begin
        now = now + 1;
        if (rst_n) begin
            if (sclk_d === 1'b1 && sclk === 1'b0) t_sfall = now;
            if (cs_d === 1'b1 && cs_n === 1'b0) begin
                if (seen) begin
                    n_hi++;
                    if (now - t_rise < hi_min) hi_min = now - t_rise;
                    if (now - t_rise > hi_max) hi_max = now - t_rise;
                end
                t_fall = now;
            end
            if (cs_d === 1'b0 && cs_n === 1'b1) begin
                seen = 1'b1;
                n_lo++;
                n_ho++;
                if (now - t_fall < lo_min)  lo_min = now - t_fall;
                if (now - t_fall > lo_max)  lo_max = now - t_fall;
                if (now - t_sfall < ho_min) ho_min = now - t_sfall;
                if (now - t_sfall > ho_max) ho_max = now - t_sfall;
                t_rise = now;
            end
            cs_d   = cs_n;
            sclk_d = sclk;
        end
    end
endmodule


module tb_rev1_ctrl_ext;

    localparam int  EXPECTED_CHECKS = 69;
    localparam real BIT_NS          = 200.0;           // 5 Mbaud

    reg clk = 1'b0;
    always #12.5 clk = ~clk;                            // 40 MHz

    reg       rst = 1'b1;                               // all units
    reg       rst_x = 1'b0;                             // unit X alone
    reg [3:0] rx = 4'hF;
    wire [3:0] tx;

    localparam int X = 0, D = 1, T = 2, U = 3;

    ext_unit #(.ID_VALUE(32'h1C10_0003), .SPI_DIV_RESET(3), .SPI_DIV_MIN(1), .EXT_EN(1'b1)) ux (
        .clk(clk), .rst(rst | rst_x), .rx(rx[X]), .tx(tx[X]));
    ext_unit #(.DEFAULTS(1'b1)) ud (
        .clk(clk), .rst(rst), .rx(rx[D]), .tx(tx[D]));

    wire t_cs_n, t_sclk, u_cs_n, u_sclk;

    rx_top #(.CLK_HZ(40_000_000), .BAUD(5_000_000), .CS_HOLD(2),
             .ID_VALUE(32'h1C10_0003), .SPI_DIV_RESET(3), .SPI_DIV_MIN(1)) ut (
        .clk(clk), .rst_n(!rst), .uart_rx_i(rx[T]), .uart_tx_o(tx[T]),
        .spi_cs_n(t_cs_n), .spi_sclk(t_sclk), .spi_mosi(), .miso0(1'b0), .miso1(1'b0),
        .esp_ready(1'b0), .qspi_cs_n(), .qspi_sclk(), .qspi_dq_out(), .qspi_dq_oe(),
        .led(), .mode_o(), .link_good());
    rx_top #(.CLK_HZ(40_000_000), .BAUD(5_000_000)) uu (
        .clk(clk), .rst_n(!rst), .uart_rx_i(rx[U]), .uart_tx_o(tx[U]),
        .spi_cs_n(u_cs_n), .spi_sclk(u_sclk), .spi_mosi(), .miso0(1'b0), .miso1(1'b0),
        .esp_ready(1'b0), .qspi_cs_n(), .qspi_sclk(), .qspi_dq_out(), .qspi_dq_oe(),
        .led(), .mode_o(), .link_good());

    cs_meter mt (.clk(clk), .rst_n(!rst), .cs_n(t_cs_n), .sclk(t_sclk));
    cs_meter mu (.clk(clk), .rst_n(!rst), .cs_n(u_cs_n), .sclk(u_sclk));

    int checks = 0, errors = 0;

    task automatic chk(input logic ok, input string name);
        checks = checks + 1;
        if (ok === 1'b1) $display("pass: %0s", name);
        else begin
            $display("FAIL: %0s", name);
            errors = errors + 1;
        end
    endtask

    // ---------------- serial wires ----------------
    task automatic uart_put(input int sel, input logic [7:0] b);
        rx[sel] = 1'b0;
        #(BIT_NS);
        for (int i = 0; i < 8; i++) begin
            rx[sel] = b[i];                             // LSB first
            #(BIT_NS);
        end
        rx[sel] = 1'b1;
        #(BIT_NS);
    endtask

    task automatic uart_puts(input int sel, input string s);
        for (int i = 0; i < s.len(); i++) uart_put(sel, s[i]);
        uart_put(sel, 8'h0A);
    endtask

    task automatic uart_getline(input int sel, output string s);
        logic [7:0] b;
        logic       done;
        s = "";
        done = 1'b0;
        while (!done) begin
            // @(tx), not @(tx[sel]): Vivado's elaborator hangs on an event
            // with a run-time index. The loops test the one line they want.
            while (tx[sel] !== 1'b1) @(tx);
            while (tx[sel] !== 1'b0) @(tx);             // start bit
            #(BIT_NS * 1.5);
            for (int i = 0; i < 8; i++) begin
                b[i] = tx[sel];
                #(BIT_NS);
            end
            if (b == 8'h0A) done = 1'b1;
            else s = {s, string'(b)};
        end
    endtask

    // The reply can start before the last stop bit of the line has finished, so
    // the two run in parallel.
    task automatic cmd_chk(input int sel, input string line, input string want,
                           input string name);
        string got;
        fork
            uart_puts(sel, line);
            uart_getline(sel, got);
        join
        if (got != want)
            $display("    %0s: sent [%0s] want [%0s] got [%0s]", name, line, want, got);
        chk(got == want, $sformatf("%0s: %0s -> %0s", name, line, want));
    endtask

    // ---------------- reset during a transaction ----------------
    // extra = 0: reset sampled at E1; extra = 1: sampled at E2.
    integer x_falls = 0;                                // falling edges on X's tx
    always @(negedge tx[X]) x_falls++;

    task automatic reset_during(input int extra, input string name);
        logic   strobes;
        integer falls;
        strobes = 1'b0;
        falls   = 0;
        fork
            uart_puts(X, "R 40");
            begin
                @(posedge ux.ext_rd);
                falls = x_falls;
                repeat (extra) @(posedge clk);
                #1 rst_x = 1'b1;
                for (int i = 0; i < 8; i++) begin
                    @(posedge clk); #1;
                    if (ux.ext_rd !== 1'b0 || ux.ext_wr !== 1'b0) strobes = 1'b1;
                    if (i == 3) rst_x = 1'b0;           // held for 4 clocks
                end
                #(BIT_NS * 20);
            end
        join
        chk(x_falls == falls && !strobes, name);
    endtask

    task automatic top_checks(input int sel, input string who,
                              input string id, input string rst_div, input string low_div);
        cmd_chk(sel, "R 1f",          id,      {who, " ID"});
        cmd_chk(sel, "R 04",          rst_div, {who, " SPI_DIV reset"});
        cmd_chk(sel, "W 04 00000000", "ok",    {who, " write SPI_DIV 0"});
        cmd_chk(sel, "R 04",          low_div, {who, " SPI_DIV after 0"});
        cmd_chk(sel, "R 40",          "err",   {who, " bus tied off, read"});
        cmd_chk(sel, "W 40 00000001", "err",   {who, " bus tied off, write"});
        cmd_chk(sel, "W 22 00000003", "ok",    {who, " list length 3"});
        cmd_chk(sel, "W 23 00000001", "ok",    {who, " list go"});
        #30_000;
    endtask

    initial begin
        repeat (8) @(posedge clk);
        #1 rst = 1'b0;
        repeat (8) @(posedge clk);

        // ---------------- unit X ----------------
        cmd_chk(X, "R 1f",          "1f=1c100003", "X1 ID_VALUE");
        cmd_chk(X, "R 04",          "04=00000003", "X2 SPI_DIV_RESET");
        cmd_chk(X, "W 04 00000000", "ok",          "X3");
        cmd_chk(X, "R 04",          "04=00000001", "X4 raised to the minimum");
        cmd_chk(X, "W 04 00000001", "ok",          "X5");
        cmd_chk(X, "R 04",          "04=00000001", "X6 the minimum itself");
        cmd_chk(X, "W 04 00000002", "ok",          "X7");
        cmd_chk(X, "R 04",          "04=00000002", "X8 above the minimum");
        cmd_chk(X, "W 04 80000000", "ok",          "X9");
        cmd_chk(X, "R 04",          "04=0000000f", "X10 unsigned, saturates high");
        chk(ux.n_wr == 0 && ux.n_rd == 0, "X11 own registers never use the bus");
        cmd_chk(X, "W 40 cafe1234", "ok",          "X12 lowest address");
        cmd_chk(X, "R 40",          "40=cafe1234", "X13");
        cmd_chk(X, "W 7F 0badf00d", "ok",          "X14 highest address");
        cmd_chk(X, "R 7f",          "7f=0badf00d", "X15");
        cmd_chk(X, "R 40",          "40=cafe1234", "X16 the two are separate");
        cmd_chk(X, "R 1f",          "1f=1c100003", "X17 own register after a bus read");
        chk(ux.n_wr == 2 && ux.n_rd == 3, "X18 one strobe per line");
        cmd_chk(X, "R 50",          "err",         "X19 no such address");
        cmd_chk(X, "W 50 00000001", "err",         "X20");
        cmd_chk(X, "W 4f 00000001", "err",         "X21 read-only");
        cmd_chk(X, "R 4f",          "4f=00000000", "X22 nothing was stored");
        chk(ux.n_wr == 4 && ux.n_rd == 5, "X23 refused lines did strobe");
        cmd_chk(X, "R 3f",          "err",         "X24");
        cmd_chk(X, "R 80",          "err",         "X25");
        cmd_chk(X, "R c1",          "err",         "X26");
        cmd_chk(X, "W 80 00000001", "err",         "X27");
        cmd_chk(X, "W 41 12",       "err",         "X28 malformed");
        cmd_chk(X, "R 4g",          "err",         "X29 malformed");
        chk(ux.n_wr == 4 && ux.n_rd == 5, "X30 none of X24..X29 strobed");
        chk(ux.n_bad == 0, "X31 strobes and address well behaved");
        cmd_chk(X, "R 01",          "01=0000bb80", "X32 still alive");

        reset_during(0, "X33 reset at E1: no strobe, no reply");
        cmd_chk(X, "R 1f",          "1f=1c100003", "X35 alive after reset at E1");
        reset_during(1, "X34 reset at E2: no strobe, no reply");
        cmd_chk(X, "R 1f",          "1f=1c100003", "X36 alive after reset at E2");
        cmd_chk(X, "R 04",          "04=00000003", "X37 SPI_DIV back to reset value");

        // ---------------- unit D ----------------
        cmd_chk(D, "R 1f",          "1f=1c100002", "D1 default ID");
        cmd_chk(D, "R 04",          "04=00000000", "D2 default SPI_DIV");
        cmd_chk(D, "W 04 00000005", "ok",          "D3");
        cmd_chk(D, "W 04 00000000", "ok",          "D4");
        cmd_chk(D, "R 04",          "04=00000000", "D5 no floor by default");
        cmd_chk(D, "R 40",          "err",         "D6");
        cmd_chk(D, "W 40 00000001", "err",         "D7");
        cmd_chk(D, "R 7f",          "err",         "D8");
        cmd_chk(D, "W 7f 00000001", "err",         "D9");
        chk(ud.n_wr == 0 && ud.n_rd == 0, "D10 no strobe with EXT_EN 0");

        // ---------------- units T and U ----------------
        top_checks(T, "T", "1f=1c100003", "04=00000003", "04=00000001");
        chk(mt.n_lo == 3 && mt.lo_min == 132 && mt.lo_max == 132, "T CS low 132 clocks, 3 times");
        chk(mt.n_ho == 3 && mt.ho_min == 4 && mt.ho_max == 4, "T CS hold 4 clocks");
        chk(mt.n_hi == 2 && mt.hi_min == 36 && mt.hi_max == 36, "T CS high 36 clocks");
        top_checks(U, "U", "1f=1c100002", "04=00000000", "04=00000000");
        chk(mu.n_lo == 3 && mu.lo_min == 65 && mu.lo_max == 65, "U CS low 65 clocks, 3 times");
        chk(mu.n_ho == 3 && mu.ho_min == 1 && mu.ho_max == 1, "U CS hold 1 clock");
        chk(mu.n_hi == 2 && mu.hi_min == 19 && mu.hi_max == 19, "U CS high 19 clocks");

        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("%0d checks", checks);
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("%0d of %0d checks failed (%0d expected)", errors, checks, EXPECTED_CHECKS);
            $fatal(1, "tb_rev1_ctrl_ext failed");
        end
    end

    initial begin
        #60_000_000;
        $display("FAIL: timeout");
        $fatal(1, "tb_rev1_ctrl_ext timed out");
    end

endmodule

`default_nettype wire
