// ============================================================================
// tb_rev1_crc32.sv -- is crc32_byte the zlib CRC-32?
// ----------------------------------------------------------------------------
// Known answers computed with zlib.crc32, with the start value and the final
// inversion done here as the user of the module does them. The linearity check
// catches a step that is right on the short known strings only by chance.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_crc32;

    parameter integer SEED = 1;
    localparam integer N_CHECKS = 9;

    integer errors = 0;
    integer checks = 0;

    task automatic chk(input cond, input [8*60-1:0] name);
        begin
            checks = checks + 1;
            if (cond) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s", name); end
        end
    endtask

    reg  [31:0] crc_in;
    reg  [7:0]  data;
    wire [31:0] crc_out;

    crc32_byte dut (.crc_in(crc_in), .data(data), .crc_out(crc_out));

    reg [7:0]  msg [0:63];
    reg [31:0] state;                  // raw state after the last run

    task automatic run(input integer n);
        integer k;
        begin
            state = 32'hFFFF_FFFF;
            for (k = 0; k < n; k = k + 1) begin
                crc_in = state;
                data   = msg[k];
                #1;
                state = crc_out;
            end
        end
    endtask

    task automatic f(input [31:0] c, input [7:0] d, output [31:0] r);
        begin
            crc_in = c;
            data   = d;
            #1;
            r = crc_out;
        end
    endtask

    integer     seed, k, bad;
    reg [31:0]  a, b, r1, r2, r3, want;
    reg [7:0]   d, e;
    reg [71:0]  digits = "123456789";

    initial begin
        seed = SEED;
        $display("tb_rev1_crc32, SEED = %0d", SEED);

        for (k = 0; k < 9; k = k + 1) msg[k] = digits[8*(8-k) +: 8];
        run(9);
        chk(~state == 32'hCBF43926, "check value");
        want = ~state;

        for (k = 0; k < 4; k = k + 1) msg[9 + k] = want[8*k +: 8];
        run(13);
        chk(state == 32'hDEBB20E3, "residue");

        run(0);
        chk(~state == 32'h0000_0000, "empty");

        msg[0] = 8'h00; run(1);
        chk(~state == 32'hD202EF8D, "one zero byte");

        msg[0] = 8'hFF; run(1);
        chk(~state == 32'hFF00_0000, "one FF byte");

        for (k = 0; k < 32; k = k + 1) msg[k] = 8'h00;
        run(32);
        chk(~state == 32'h190A55AD, "32 zero bytes");

        for (k = 0; k < 32; k = k + 1) msg[k] = 8'hFF;
        run(32);
        chk(~state == 32'hFF6CAB0B, "32 FF bytes");

        for (k = 0; k < 32; k = k + 1) msg[k] = k[7:0];
        run(32);
        chk(~state == 32'h91267E8A, "ascending");

        bad = 0;
        for (k = 0; k < 200; k = k + 1) begin
            a = $random(seed);
            b = $random(seed);
            d = $random(seed);
            e = $random(seed);
            f(a, d, r1);
            f(b, e, r2);
            f(a ^ b, d ^ e, r3);
            if ((r1 ^ r2 ^ r3) !== 32'd0) bad = bad + 1;
        end
        chk(bad == 0, "linearity");

        if (errors == 0 && checks == N_CHECKS) begin
            $display("ALL CHECKS PASSED (%0d)", checks);
            $finish;
        end else begin
            $display("THERE WERE FAILURES: %0d errors, %0d of %0d checks", errors, checks, N_CHECKS);
            $fatal(1, "tb_rev1_crc32 failed");
        end
    end

endmodule

`default_nettype wire
