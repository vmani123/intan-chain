// ============================================================================
// psram_model.sv -- one PSRAM chip for simulation (ISSI IS66WVS16M8, or the
// AP Memory substitute when ID0 = 0D). Use one instance per chip.
// ----------------------------------------------------------------------------
// The real part gives no sign when a rule is broken: a burst wraps inside its
// page, data can be lost when chip select is held too long, a mis-sampled bit
// is just a wrong bit. So this model does what the part would do AND counts
// every breach, one integer per kind, which the testbench reads by name. A
// transfer adds at most one to each count.
//
// The rules and limits are in docs/rev1/datasheets/psram.md.
//
// Known commands: one line: 66h 99h 35h 9Fh C0h. Quad: F5h 66h 99h C0h 38h
// EBh. The part knows more (03h, 0Bh, 02h, B9h, EBh and 38h on one line, 9Fh
// in quad mode). The engine never uses them, so they are reported as unknown.
//
// Read data is driven as unknown from T_OH_NS to T_ACLK_NS after each falling
// clock edge, and the lines are released as soon as chip select rises. A wrong
// sampling point therefore reads x.
//
// The model wraps inside the page for the substitute part too, although that
// part crosses a page by default: the engine's rule is the same for both.
// The wrap option set by C0h is kept across a software reset (the datasheet
// does not say what happens to it).
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module psram_model #(
    parameter int  MEM_AW     = 16,       // the memory holds 2^MEM_AW bytes, 10..24
    parameter bit  ADDR_ALIAS = 1'b0,     // 1: address bits above MEM_AW are ignored quietly
    parameter bit  PRESENT    = 1'b1,     // 0: never drives, never reports
    parameter bit  START_QPI  = 1'b0,     // 1: left in quad mode, power-up wait already over
    parameter logic [7:0] ID0 = 8'h9D,    // 0D = the substitute part
    parameter logic [7:0] ID1 = 8'h5D,
    parameter logic [7:0] ID2 = 8'h80,    // substitute: 40
    parameter int  ID_FAIL_FIRST = 0,     // the first this-many ID reads return 00 00 00
    parameter bit  QUIET      = 1'b0,     // 1: count but do not print
    parameter real T_PU_NS    = 150000.0, // no command before this time
    parameter real T_RST_NS   = 50.0,     // no command this soon after a reset
    parameter real T_CEM_NS   = 4000.0,
    parameter real T_ACLK_NS  = 7.0,      // clock fall to data valid
    parameter real T_OH_NS    = 1.5       // old data holds this long
) (
    input  wire       ce_n,
    input  wire       clk,
    inout  wire [3:0] sio,
    input  wire       other_ce_n          // the neighbour's chip select; tie to 1 if none
);

    // ---- error counts ------------------------------------------------------
    integer n_err_tcem   = 0;
    integer n_err_tcph   = 0;
    integer n_err_both   = 0;
    integer n_err_opcode = 0;
    integer n_err_toggle = 0;
    integer n_err_page   = 0;
    integer n_err_len    = 0;
    integer n_err_order  = 0;
    integer n_err_wait   = 0;
    integer n_err_timing = 0;
    integer n_err_freq   = 0;
    integer n_err_addr   = 0;
    integer n_err_xin    = 0;

    localparam int E_TCEM = 0, E_TCPH = 1, E_BOTH = 2, E_OPCODE = 3, E_TOGGLE = 4,
                   E_PAGE = 5, E_LEN = 6, E_ORDER = 7, E_WAIT = 8, E_TIMING = 9,
                   E_FREQ = 10, E_ADDR = 11, E_XIN = 12;

    reg [12:0] seen = 13'd0;              // already counted in this transfer

    task flag_err(input integer kind);
        begin
            if (PRESENT && !seen[kind]) begin
                seen[kind] = 1'b1;
                case (kind)
                    E_TCEM:   n_err_tcem   = n_err_tcem + 1;
                    E_TCPH:   n_err_tcph   = n_err_tcph + 1;
                    E_BOTH:   n_err_both   = n_err_both + 1;
                    E_OPCODE: n_err_opcode = n_err_opcode + 1;
                    E_TOGGLE: n_err_toggle = n_err_toggle + 1;
                    E_PAGE:   n_err_page   = n_err_page + 1;
                    E_LEN:    n_err_len    = n_err_len + 1;
                    E_ORDER:  n_err_order  = n_err_order + 1;
                    E_WAIT:   n_err_wait   = n_err_wait + 1;
                    E_TIMING: n_err_timing = n_err_timing + 1;
                    E_FREQ:   n_err_freq   = n_err_freq + 1;
                    E_ADDR:   n_err_addr   = n_err_addr + 1;
                    default:  n_err_xin    = n_err_xin + 1;
                endcase
                if (!QUIET)
                    $display("MODEL ERROR %m at %0.1f ns: %s", $realtime, kind_name(kind));
            end
        end
    endtask

    function [8*6-1:0] kind_name(input integer kind);
        case (kind)
            E_TCEM:   kind_name = "tcem";
            E_TCPH:   kind_name = "tcph";
            E_BOTH:   kind_name = "both";
            E_OPCODE: kind_name = "opcode";
            E_TOGGLE: kind_name = "toggle";
            E_PAGE:   kind_name = "page";
            E_LEN:    kind_name = "len";
            E_ORDER:  kind_name = "order";
            E_WAIT:   kind_name = "wait";
            E_TIMING: kind_name = "timing";
            E_FREQ:   kind_name = "freq";
            E_ADDR:   kind_name = "addr";
            default:  kind_name = "xin";
        endcase
    endfunction

    function integer err_total();
        err_total = n_err_tcem + n_err_tcph + n_err_both + n_err_opcode + n_err_toggle
                  + n_err_page + n_err_len + n_err_order + n_err_wait + n_err_timing
                  + n_err_freq + n_err_addr + n_err_xin;
    endfunction

    task clear_errors;
        begin
            n_err_tcem = 0; n_err_tcph = 0; n_err_both = 0; n_err_opcode = 0;
            n_err_toggle = 0; n_err_page = 0; n_err_len = 0; n_err_order = 0;
            n_err_wait = 0; n_err_timing = 0; n_err_freq = 0; n_err_addr = 0;
            n_err_xin = 0;
        end
    endtask

    // ---- state a testbench may read ----------------------------------------
    reg        qpi        = START_QPI;    // 1: quad mode
    reg [23:0] last_addr  = 24'd0;        // full address of the last burst
    integer    n_reads    = 0;
    integer    n_writes   = 0;
    integer    n_id       = 0;
    integer    n_reset    = 0;
    integer    n_exit     = 0;            // F5h accepted in quad mode
    integer    n_exit_spi = 0;            // the two-clock exit seen in one-line mode

    reg [7:0] mem [0:(1<<MEM_AW)-1];      // not initialised: unwritten bytes read x

    // ---- drive -------------------------------------------------------------
    reg        drv_en   = 1'b0;
    reg [3:0]  drv      = 4'h0;
    reg [3:0]  drv_mask = 4'h0;

    wire driving = PRESENT && (ce_n === 1'b0) && drv_en;

    assign sio[0] = (driving && drv_mask[0]) ? drv[0] : 1'bz;
    assign sio[1] = (driving && drv_mask[1]) ? drv[1] : 1'bz;
    assign sio[2] = (driving && drv_mask[2]) ? drv[2] : 1'bz;
    assign sio[3] = (driving && drv_mask[3]) ? drv[3] : 1'bz;

    // ---- transfer state ----------------------------------------------------
    reg        seen_high = 1'b0;          // chip select has been seen high
    reg        sel       = 1'b0;
    reg        had_xfer  = 1'b0;
    integer    nrise     = 0;             // rising edges in this transfer
    reg        xqpi      = 1'b0;          // mode at the start of the transfer
    reg [7:0]  cmd       = 8'h00;
    reg        decoded   = 1'b0;
    reg        ignore    = 1'b0;          // unknown opcode: ignore the rest
    reg        tail2     = 1'b1;          // line 0 high on the first two clocks
    reg [23:0] addr      = 24'd0;
    reg [7:0]  wbyte     = 8'h00;
    reg [3:0]  samp_mask = 4'h0;          // lines sampled on the last rising edge
    reg        wrap32    = 1'b0;
    reg        rsten     = 1'b0;          // the last transfer was a good 66h
    reg        was_reset = 1'b0;
    integer    id_reads  = 0;

    real t_fall  = 0.0;                   // chip select fell
    real t_rise  = 0.0;                   // chip select rose
    real t_clk   = -1000.0;               // last rising clock edge
    real period  = 0.0;                   // last period of the previous transfers
    real t_rst   = -1.0e9;                // end of the last reset command
    real t_chg0 = -1000.0, t_chg1 = -1000.0, t_chg2 = -1000.0, t_chg3 = -1000.0;

    reg [3:0] sio_old = 4'hz;

    // Column inside the wrap unit: 1024 bytes, or 32 after C0h.
    function [23:0] byte_addr(input integer k);
        reg [23:0] a;
        begin
            a = addr;
            if (wrap32) a[4:0] = addr[4:0] + k[4:0];
            else        a[9:0] = addr[9:0] + k[9:0];
            byte_addr = a;
        end
    endfunction

    function wrapped_to_start(input integer k);
        reg [23:0] a;
        begin
            a = byte_addr(k);
            wrapped_to_start = (k > 0) && (wrap32 ? (a[4:0] == 5'd0) : (a[9:0] == 10'd0));
        end
    endfunction

    function [7:0] id_byte(input integer k);
        if (id_reads <= ID_FAIL_FIRST) id_byte = 8'h00;
        else if (k % 8 == 0)           id_byte = ID0;
        else if (k % 8 == 1)           id_byte = ID1;
        else if (k % 8 == 2)           id_byte = ID2;
        else                           id_byte = 8'h00;
    endfunction

    // ---- input changes: hold time ------------------------------------------
    always @(sio) begin
        if (sio[0] !== sio_old[0]) begin t_chg0 = $realtime; hold_check(0); end
        if (sio[1] !== sio_old[1]) begin t_chg1 = $realtime; hold_check(1); end
        if (sio[2] !== sio_old[2]) begin t_chg2 = $realtime; hold_check(2); end
        if (sio[3] !== sio_old[3]) begin t_chg3 = $realtime; hold_check(3); end
        sio_old = sio;
    end

    task hold_check(input integer line);
        if (sel && samp_mask[line] && $realtime - t_clk < 2.0 - 0.0005) flag_err(E_TIMING);
    endtask

    // ---- chip select -------------------------------------------------------
    // A chip select that is high from the start may never make an event.
    initial #0.001 if (ce_n === 1'b1) seen_high = 1'b1;

    always @(ce_n) begin
        if (ce_n === 1'b1) begin
            seen_high = 1'b1;
            if (sel) end_transfer;
        end else if (ce_n === 1'b0 && seen_high && !sel && PRESENT) begin
            sel       = 1'b1;
            seen      = 13'd0;
            drv_en    = 1'b0;
            drv_mask  = 4'h0;
            nrise     = 0;
            xqpi      = qpi;
            cmd       = 8'h00;
            decoded   = 1'b0;
            ignore    = 1'b0;
            tail2     = 1'b1;
            addr      = 24'd0;
            samp_mask = 4'h0;
            t_fall    = $realtime;
            if (had_xfer && t_fall - t_rise < period - 0.01) flag_err(E_TCPH);
            if (!START_QPI && t_fall < T_PU_NS)              flag_err(E_WAIT);
            if (t_fall - t_rst < T_RST_NS - 0.0005)          flag_err(E_WAIT);
            if (other_ce_n === 1'b0)                         flag_err(E_BOTH);
            if (clk !== 1'b0)                                flag_err(E_TIMING);
        end
    end

    always @(other_ce_n)
        if (other_ce_n === 1'b0 && sel) flag_err(E_BOTH);

    task end_transfer;
        reg good;
        begin
            sel       = 1'b0;
            drv_en    = 1'b0;
            samp_mask = 4'h0;
            t_rise    = $realtime;
            had_xfer  = 1'b1;
            if (t_rise - t_fall > T_CEM_NS + 0.0005)           flag_err(E_TCEM);
            if (nrise > 0 && t_rise - t_clk < 2.0 - 0.0005)    flag_err(E_TIMING);

            good = 1'b0;
            if (!decoded) begin
                if (!xqpi && nrise == 2 && tail2) begin
                    n_exit_spi = n_exit_spi + 1;
                    if (rsten) flag_err(E_ORDER);
                end else begin
                    flag_err(E_LEN);
                end
            end else if (!ignore) begin
                case (cmd)
                    8'h38:   good = (nrise >= 10) && (nrise % 2 == 0);
                    8'hEB:   good = (nrise >= 16) && (nrise % 2 == 0);
                    8'h9F:   good = (nrise >= 40) && (nrise % 8 == 0);
                    default: good = (nrise == (xqpi ? 2 : 8));
                endcase
                if (!good) flag_err(E_LEN);
            end

            if (good) begin
                case (cmd)
                    8'h99: if (rsten) begin
                        qpi       = 1'b0;
                        was_reset = 1'b1;
                        t_rst     = t_rise;
                        n_reset   = n_reset + 1;
                    end
                    8'h35: qpi = 1'b1;
                    8'hF5: begin qpi = 1'b0; n_exit = n_exit + 1; end
                    8'hC0: wrap32 = ~wrap32;
                    8'h38: n_writes = n_writes + 1;
                    8'hEB: n_reads  = n_reads + 1;
                    8'h9F: n_id     = n_id + 1;
                    default: ;
                endcase
            end
            rsten = good && (cmd == 8'h66);
        end
    endtask

    // ---- rising edge: the chip samples -------------------------------------
    task decode;
        begin
            decoded = 1'b1;
            if (^cmd === 1'bx) begin
                ignore = 1'b1;                      // reported as xin already
            end else begin
                if (xqpi) begin
                    case (cmd)
                        8'hF5, 8'h66, 8'h99, 8'h38, 8'hEB: ;
                        8'hC0: flag_err(E_TOGGLE);
                        default: begin flag_err(E_OPCODE); ignore = 1'b1; end
                    endcase
                end else begin
                    case (cmd)
                        8'h66, 8'h99, 8'h35, 8'h9F: ;
                        8'hC0: flag_err(E_TOGGLE);
                        default: begin flag_err(E_OPCODE); ignore = 1'b1; end
                    endcase
                end
                if ((cmd == 8'h99) != rsten) flag_err(E_ORDER);
                if (ID0 == 8'h0D && !was_reset && cmd != 8'hF5 && cmd != 8'h66 && cmd != 8'h99)
                    flag_err(E_ORDER);
                if (cmd == 8'h9F && !ignore) id_reads = id_reads + 1;
            end
        end
    endtask

    task address_done;
        begin
            last_addr = addr;
            if (!ADDR_ALIAS && ((addr >> MEM_AW) != 24'd0)) flag_err(E_ADDR);
        end
    endtask

    always @(posedge clk) if (sel) begin : on_rise
        integer c, k;
        real    now, per;
        c   = nrise;                      // number of this clock, from 0
        now = $realtime;
        per = now - t_clk;

        if (c == 0) begin
            if (now - t_fall < 3.0 - 0.0005) flag_err(E_TIMING);
        end else begin
            if (c == 1 && had_xfer && t_fall - t_rise < per - 0.01) flag_err(E_TCPH);
            if (per < 10.0 - 0.01) flag_err(E_FREQ);
            if (ID0 == 8'h0D && decoded && cmd == 8'h9F && per < 30.0 - 0.01) flag_err(E_FREQ);
            period = per;
        end
        if (now - t_fall > T_CEM_NS + 0.0005) flag_err(E_TCEM);
        t_clk = now;
        nrise = c + 1;

        // which lines the chip samples on this clock
        if (!xqpi)                       samp_mask = (c < 8) ? 4'b0001 : 4'b0000;
        else if (c < 2)                  samp_mask = 4'b1111;
        else if (ignore)                 samp_mask = 4'b0000;
        else if (cmd == 8'h38)           samp_mask = 4'b1111;
        else if (cmd == 8'hEB && c < 8)  samp_mask = 4'b1111;
        else                             samp_mask = 4'b0000;

        if ((samp_mask[0] && now - t_chg0 < 2.5 - 0.0005) ||
            (samp_mask[1] && now - t_chg1 < 2.5 - 0.0005) ||
            (samp_mask[2] && now - t_chg2 < 2.5 - 0.0005) ||
            (samp_mask[3] && now - t_chg3 < 2.5 - 0.0005)) flag_err(E_TIMING);

        if ((samp_mask[0] && sio[0] !== 1'b0 && sio[0] !== 1'b1) ||
            (samp_mask[1] && sio[1] !== 1'b0 && sio[1] !== 1'b1) ||
            (samp_mask[2] && sio[2] !== 1'b0 && sio[2] !== 1'b1) ||
            (samp_mask[3] && sio[3] !== 1'b0 && sio[3] !== 1'b1)) flag_err(E_XIN);

        if (!xqpi) begin
            if (c < 2 && sio[0] !== 1'b1) tail2 = 1'b0;
            if (c < 8) cmd = {cmd[6:0], sio[0]};
            if (c == 7) decode;
        end else begin
            if (c < 2) cmd = {cmd[3:0], sio};
            if (c == 1) begin
                decode;
            end else if (!ignore && (cmd == 8'h38 || cmd == 8'hEB)) begin
                if (c < 8) begin
                    addr = {addr[19:0], sio};
                    if (c == 7) address_done;
                end else if (cmd == 8'h38) begin
                    k = (c - 8) / 2;
                    if (c % 2 == 0) begin
                        wbyte[7:4] = sio;
                        if (wrapped_to_start(k)) flag_err(E_PAGE);
                    end else begin
                        wbyte[3:0] = sio;
                        mem[MEM_AW'(byte_addr(k))] = wbyte;
                    end
                end else if (c >= 14 && c % 2 == 0) begin
                    if (wrapped_to_start((c - 14) / 2)) flag_err(E_PAGE);
                end
            end
        end
    end

    // ---- falling edge: the chip changes its outputs ------------------------
    always @(negedge clk) if (sel && decoded && !ignore) begin : on_fall
        integer   j;
        reg [7:0] b;
        if (xqpi && cmd == 8'hEB && nrise >= 14) begin
            j = nrise - 14;
            b = mem[MEM_AW'(byte_addr(j / 2))];
            drv_mask = 4'b1111;
            drv_en <= #(T_OH_NS) 1'b1;
            drv    <= #(T_OH_NS) 4'bxxxx;
            drv    <= #(T_ACLK_NS) ((j % 2 == 0) ? b[7:4] : b[3:0]);
        end else if (!xqpi && cmd == 8'h9F && nrise >= 32) begin
            j = nrise - 32;
            b = id_byte(j / 8);
            drv_mask = 4'b0010;
            drv_en <= #(T_OH_NS) 1'b1;
            drv    <= #(T_OH_NS) 4'bxxxx;
            drv    <= #(T_ACLK_NS) {2'b00, b[7 - (j % 8)], 1'b0};
        end
    end

endmodule

`default_nettype wire
