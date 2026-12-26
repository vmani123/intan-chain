// ============================================================================
// sd_card_model.sv -- a microSD card in SPI mode, as far as sd_spi_writer uses
// one. Testbench only.
// ----------------------------------------------------------------------------
// The model complains rather than tolerates: every breach of the protocol adds
// one to `errors` and prints a line starting MODEL ERROR. It follows the SD
// physical layer specification's SPI mode as summarised in the module's brief;
// it was written from the same reading as the design, so a passing test proves
// the logic, not that a real card agrees.
//
//   * Samples MOSI on the rising edge. Its output is unknown from each falling
//     edge until 14 ns after it, and released (z) while chip select is high or
//     no card is inserted. The testbench pulls the line up.
//   * Knows the start-up order: 74 clocks, CMD0, CMD8, CMD55 + ACMD41 until
//     ready, CMD58. CMD25 and CMD13 only after that.
//   * Checks CRC7 on every command and CRC16 on every data block.
//   * During a CMD25: a 0xFF gap, then token 0xFC, 512 bytes, CRC16; answers
//     with a data response and goes busy. Token 0xFD, one byte, busy.
//   * CMD12 between blocks ends a CMD25: a stuff byte, R1, busy. It is the
//     only thing accepted after a rejected block. With the `sticky` knob a
//     card whose chip select is raised without it ignores everything until it
//     is re-powered.
//   * Complains about: clock above 400 kHz before start-up is done or above
//     25 MHz after; MOSI changing within 5 ns of a rising edge while selected;
//     anything but 0xFF while busy or while it is answering; chip select rising
//     inside a byte, a command, a sector or an open multi-sector write; X on
//     any input.
//
// One exception to the last complaint: a card that is stuck busy can be told
// nothing, so the host is expected to drop chip select, and that is accepted.
//
// The testbench steers the model by writing the "knobs" below hierarchically.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module sd_card_model #(
    parameter int BASE_SECTOR = 2048,
    parameter int NSECT       = 64
) (
    input  wire cs_n,
    input  wire sclk,
    input  wire mosi,
    output wire miso
);

    // ---- knobs ----
    reg     inserted      = 1'b1;
    integer kind          = 0;      // 0 SDHC, 1 standard capacity v2 (CCS 0), 2 old v1
    integer acmd41_rounds = 3;      // "still busy" answers before ready
    integer busy_min_ns   = 2000;
    integer busy_max_ns   = 20000;
    integer seed          = 77;
    integer crc_err_at    = -1;     // received block number answered "CRC error"
    integer wr_err_at     = -1;     // ... "write error"
    integer bad_resp_at   = -1;     // ... a byte that is no data response
    integer stuck_at      = -1;     // ... accepted, then busy for ever
    reg     silent        = 1'b0;   // never answers a command
    reg     bad_echo      = 1'b0;   // CMD8 echoes the wrong pattern
    reg     ocr_err       = 1'b0;   // CMD58 answers with an error
    reg     cmd25_err     = 1'b0;   // CMD25 refused
    reg [7:0] status2     = 8'h00;  // second byte of the CMD13 answer
    reg     sticky        = 1'b0;   // wedged if a rejected block gets no CMD12
    reg     stuck12       = 1'b0;   // busy for ever after CMD12

    // ---- results ----
    integer errors     = 0;
    integer n_cmd0     = 0;
    integer n_acmd41   = 0;
    integer n_cmd25    = 0;
    integer n_cmd13    = 0;
    integer n_stop     = 0;
    integer n_cmd12    = 0;
    integer n_rxblk    = 0;         // data blocks received
    integer n_ok       = 0;         // data blocks accepted
    integer max_busy_ns = 0;
    reg [31:0] last_cmd25_addr = 0;
    reg [7:0]  store [0:NSECT*512-1];
    integer    nwrites [0:NSECT-1];

    // ---- protocol state ----
    reg     spi_mode, cmd8_done, app_cmd, ready, ocr_read, fast_ok, fast_pend;
    reg     need_preclk, abort_ok, gap_ok, stuck, stuck_pend, stop_busy;
    reg     rejected, wedged, c12_open;
    integer preclk, rounds_left, wmode, didx, run_blocks, ncmd;
    reg [31:0] sector;
    reg [7:0]  cbuf [0:5];
    reg [7:0]  dbuf [0:513];

    // ---- byte level ----
    reg [7:0] q [0:31];
    integer   q_head, q_tail;
    reg [7:0] cur, rxsh;
    reg       from_q, byte_busy;
    integer   bitpos;
    integer   pend_busy;            // ns of busy to start when the answer is out
    real      busy_until;
    real      t_rise = -1.0e9, t_mosi = -1.0e9;
    reg       miso_val = 1'b1;
    reg       armed = 1'b0;
    integer   i;

    assign miso = (inserted && !cs_n) ? miso_val : 1'bz;

    task automatic complain(input [8*64-1:0] what);
        begin
            errors = errors + 1;
            $display("MODEL ERROR (sd) at %0t: %0s", $time, what);
        end
    endtask

    task automatic power_cycle;
        begin
            spi_mode = 0; cmd8_done = 0; app_cmd = 0; ready = 0; ocr_read = 0;
            fast_ok = 0; fast_pend = 0; need_preclk = 1; abort_ok = 0; gap_ok = 0;
            stuck = 0; stuck_pend = 0; stop_busy = 0;
            rejected = 0; wedged = 0; c12_open = 0;
            preclk = 0; rounds_left = 0; wmode = 0; didx = 0; run_blocks = 0; ncmd = 0;
            sector = 0; q_head = 0; q_tail = 0; cur = 8'hFF; rxsh = 8'hFF;
            from_q = 0; byte_busy = 0; bitpos = 0; pend_busy = 0; busy_until = 0.0;
        end
    endtask

    task automatic unstick;
        begin
            stuck = 0; stuck_pend = 0; stuck_at = -1; busy_until = 0.0;
        end
    endtask

    function automatic busy_now(input integer dummy);
        busy_now = stuck || ($realtime < busy_until);
    endfunction

    initial begin
        power_cycle();
        for (i = 0; i < NSECT; i = i + 1) nwrites[i] = 0;
        #100 armed = 1'b1;
    end

    // ---- pin checks ----
    always @(cs_n or sclk or mosi)
        if (armed && inserted && (^{cs_n, sclk, mosi}) === 1'bx) complain("X on an input");

    always @(mosi) if (armed) begin
        if (inserted && cs_n === 1'b0 && ($realtime - t_rise) < 5.0)
            complain("MOSI changed less than 5 ns after a rising edge");
        t_mosi = $realtime;
    end

    // ---- output ----
    task automatic load_byte;
        begin
            if (q_head != q_tail) begin
                cur = q[q_head % 32]; q_head = q_head + 1; from_q = 1;
            end else begin
                from_q = 0; cur = 8'hFF;
                if (pend_busy > 0) begin busy_until = $realtime + pend_busy; pend_busy = 0; end
                if (stuck_pend) begin stuck = 1; stuck_pend = 0; end
                if (fast_pend) begin fast_ok = 1; fast_pend = 0; end
            end
            // The same 14 ns look-ahead as drive_bit, so that a byte the host
            // reads as 0xFF is never one the model counts as busy.
            byte_busy = !from_q && (stuck || ($realtime + 14.0) < busy_until);
        end
    endtask

    task automatic drive_bit;
        reg b;
        begin
            b = from_q ? cur[7 - bitpos] : ((stuck || ($realtime + 14.0) < busy_until) ? 1'b0 : 1'b1);
            miso_val  = 1'bx;
            miso_val <= #14 b;
        end
    endtask

    always @(negedge cs_n) if (armed && inserted) begin
        bitpos = 0;
        load_byte();
        drive_bit();
    end

    always @(negedge sclk) if (armed && inserted && cs_n === 1'b0) begin
        if (bitpos == 0) load_byte();
        drive_bit();
    end

    always @(posedge cs_n) if (armed && inserted) begin
        if (bitpos != 0)  complain("chip select rose in the middle of a byte");
        if (ncmd != 0)    complain("chip select rose in the middle of a command");
        if (c12_open && !abort_ok && (q_head != q_tail || pend_busy > 0 || busy_now(0)))
            complain("chip select rose before CMD12 was finished");
        if (rejected) begin
            complain("rejected block not followed by CMD12");
            if (sticky) wedged = 1;
            rejected = 0; wmode = 0;
        end else if (wmode != 0 && !abort_ok) begin
            if (wmode == 2) complain("chip select rose in the middle of a sector");
            else            complain("chip select rose with a multi-sector write open");
        end
        if (stop_busy && busy_now(0)) complain("chip select rose while busy after the stop token");
        if (abort_ok) begin wmode = 0; abort_ok = 0; pend_busy = 0; stuck_pend = 0; end
        wmode = 0; ncmd = 0; bitpos = 0; q_head = q_tail; stop_busy = 0; c12_open = 0;
    end

    // ---- input ----
    always @(posedge sclk) if (armed && inserted) begin
        if (($realtime - t_rise) < 39.9) complain("clock faster than 25 MHz");
        else if (!fast_ok && ($realtime - t_rise) < 2499.9) complain("clock faster than 400 kHz during start-up");
        t_rise = $realtime;
        if (cs_n === 1'b1) begin
            if (mosi === 1'b1) preclk = preclk + 1;
        end else begin
            if (($realtime - t_mosi) < 5.0) complain("MOSI changed less than 5 ns before a rising edge");
            rxsh = {rxsh[6:0], mosi};
            bitpos = bitpos + 1;
            if (bitpos == 8) begin
                bitpos = 0;
                got_byte(rxsh);
            end
        end
    end

    task automatic push(input [7:0] b);
        begin q[q_tail % 32] = b; q_tail = q_tail + 1; end
    endtask

    task automatic got_byte(input [7:0] b);
        begin
            if (^b === 1'bx) complain("X in a received byte");
            if (wedged) begin
                // deaf until power_cycle
            end else if (byte_busy) begin
                if (b !== 8'hFF) complain("token or command while busy");
            end else if (from_q) begin
                if (b !== 8'hFF) complain("host sent data while the card was answering");
            end else begin
                stop_busy = 0;
                case (wmode)
                    0: begin
                        if (ncmd != 0 || b[7:6] == 2'b01) begin
                            cbuf[ncmd] = b;
                            ncmd = ncmd + 1;
                            if (ncmd == 6) begin ncmd = 0; command(); end
                        end else if (b != 8'hFF) complain("junk outside a command");
                    end
                    1: begin
                        if (ncmd != 0 || b[7:6] == 2'b01) begin     // CMD12 only
                            cbuf[ncmd] = b;
                            ncmd = ncmd + 1;
                            if (ncmd == 6) begin ncmd = 0; command(); end
                        end else if (b == 8'hFF) gap_ok = 1;
                        else if (rejected) complain("token after a rejected block");
                        else if (b == 8'hFC) begin
                            if (!gap_ok) complain("no gap byte before a token");
                            wmode = 2; didx = 0;
                        end else if (b == 8'hFD) begin
                            if (!gap_ok) complain("no gap byte before the stop token");
                            if (run_blocks == 0) complain("stop token with no block written");
                            wmode = 3;
                        end else complain("bad token");
                    end
                    2: begin
                        dbuf[didx] = b;
                        didx = didx + 1;
                        if (didx == 514) block_done();
                    end
                    default: begin              // the byte after the stop token
                        if (b != 8'hFF) complain("wrong stop sequence");
                        busy_until = $realtime + rand_busy(0);
                        wmode = 0; stop_busy = 1;
                        n_stop = n_stop + 1;
                    end
                endcase
            end
        end
    endtask

    function automatic integer rand_busy(input integer dummy);
        integer r, d;
        begin
            r = $random(seed);
            if (r < 0) r = -(r + 1);
            d = busy_min_ns + r % (busy_max_ns - busy_min_ns + 1);
            if (d > max_busy_ns) max_busy_ns = d;
            rand_busy = d;
        end
    endfunction

    function automatic [6:0] crc7_of(input [39:0] v);
        reg [6:0] c; integer k;
        begin
            c = 0;
            for (k = 39; k >= 0; k = k - 1) c = {c[5:0], 1'b0} ^ ((c[6] ^ v[k]) ? 7'h09 : 7'h00);
            crc7_of = c;
        end
    endfunction

    task automatic command;
        reg [5:0] idx; reg [31:0] arg; reg was_app; integer n, k, ncr, r;
        begin
            idx = cbuf[0][5:0];
            arg = {cbuf[1], cbuf[2], cbuf[3], cbuf[4]};
            if (cbuf[5] !== {crc7_of({cbuf[0], arg}), 1'b1}) complain("wrong CRC7");
            if (wmode == 1 && idx != 12) complain("command other than CMD12 during a write");
            was_app = app_cmd; app_cmd = 0;
            if (idx == 0) n_cmd0 = n_cmd0 + 1;
            if (silent) begin
                if (idx != 0) complain("command after an unanswered CMD0");
            end else begin
                r = $random(seed); if (r < 0) r = -(r + 1);
                ncr = r % 8;                          // up to 7 bytes before the answer
                q_head = q_tail;
                for (k = 0; k < ncr; k = k + 1) push(8'hFF);
                case (idx)
                    6'd0: begin
                        if (need_preclk && preclk < 74) complain("fewer than 74 clocks before CMD0");
                        need_preclk = 0;
                        spi_mode = 1; cmd8_done = 0; ready = 0; ocr_read = 0; fast_ok = 0;
                        rounds_left = acmd41_rounds;
                        push(8'h01);
                    end
                    6'd8: begin
                        if (!spi_mode) complain("CMD8 before CMD0");
                        if (arg !== 32'h1AA) complain("CMD8 argument");
                        cmd8_done = 1;
                        if (kind == 2) push(8'h05);
                        else begin
                            push(8'h01); push(8'h00); push(8'h00); push(8'h01);
                            push(bad_echo ? 8'h55 : 8'hAA);
                        end
                    end
                    6'd55: begin
                        if (!spi_mode) complain("CMD55 before CMD0");
                        app_cmd = 1;
                        push(ready ? 8'h00 : 8'h01);
                    end
                    6'd41: begin
                        if (!was_app) complain("ACMD41 without CMD55");
                        if (!cmd8_done) complain("ACMD41 before CMD8");
                        if (arg !== 32'h4000_0000) complain("ACMD41 argument");
                        n_acmd41 = n_acmd41 + 1;
                        if (rounds_left > 0) begin rounds_left = rounds_left - 1; push(8'h01); end
                        else begin ready = 1; push(8'h00); end
                    end
                    6'd58: begin
                        if (!ready) complain("CMD58 before ready");
                        if (ocr_err) push(8'h04);
                        else begin
                            push(8'h00);
                            push(kind == 1 ? 8'h80 : 8'hC0); push(8'hFF); push(8'h80); push(8'h00);
                            ocr_read = 1;
                            if (kind == 0) fast_pend = 1;
                        end
                    end
                    6'd25: begin
                        if (!(ready && ocr_read)) complain("CMD25 before the card is ready");
                        last_cmd25_addr = arg;
                        if (cmd25_err) push(8'h40);
                        else begin
                            push(8'h00);
                            wmode = 1; sector = arg; run_blocks = 0; gap_ok = 0;
                            n_cmd25 = n_cmd25 + 1;
                        end
                    end
                    6'd13: begin
                        if (!(ready && ocr_read)) complain("CMD13 before the card is ready");
                        push(8'h00); push(status2);
                        n_cmd13 = n_cmd13 + 1;
                    end
                    6'd12: begin
                        if (wmode != 1) complain("CMD12 with no write open");
                        if (arg !== 32'h0) complain("CMD12 argument");
                        q_head = q_tail;
                        push(8'h3F);                  // stuff byte: not a response
                        for (k = 0; k < ncr; k = k + 1) push(8'hFF);
                        push(8'h00);
                        pend_busy = rand_busy(0);
                        if (stuck12) begin stuck_pend = 1; abort_ok = 1; end
                        wmode = 0; rejected = 0; c12_open = 1;
                        n_cmd12 = n_cmd12 + 1;
                    end
                    default: complain("unexpected command");
                endcase
            end
        end
    endtask

    task automatic block_done;
        reg [15:0] c; integer k, b, blk;
        reg accept;
        begin
            c = 0;
            for (k = 0; k < 512; k = k + 1)
                for (b = 7; b >= 0; b = b - 1)
                    c = {c[14:0], 1'b0} ^ ((c[15] ^ dbuf[k][b]) ? 16'h1021 : 16'h0000);
            blk = n_rxblk; n_rxblk = n_rxblk + 1;
            accept = 0;
            q_head = q_tail;
            if ({dbuf[512], dbuf[513]} !== c) begin
                complain("wrong CRC16");
                push(8'h0B); rejected = 1;
            end else if (blk == crc_err_at)  begin push(8'h0B); rejected = 1; end
            else if (blk == wr_err_at)       begin push(8'h0D); rejected = 1; end
            else if (blk == bad_resp_at)     begin push(8'h1F); rejected = 1; end
            else begin push(8'hE5); accept = 1; end
            if (accept) begin
                n_ok = n_ok + 1;
                if (sector < BASE_SECTOR || sector >= BASE_SECTOR + NSECT)
                    complain("write outside the modelled sectors");
                else begin
                    for (k = 0; k < 512; k = k + 1) store[(sector - BASE_SECTOR)*512 + k] = dbuf[k];
                    nwrites[sector - BASE_SECTOR] = nwrites[sector - BASE_SECTOR] + 1;
                end
                sector = sector + 1;
                run_blocks = run_blocks + 1;
                pend_busy = rand_busy(0);
                if (blk == stuck_at) begin stuck_pend = 1; abort_ok = 1; end
            end
            wmode = 1; gap_ok = 0;
        end
    endtask

endmodule

`default_nettype wire
