// ============================================================================
// tb_rev1_ring_rand.sv -- long random runs of the PSRAM ring.
// ----------------------------------------------------------------------------
// Three small rings, one of them on one chip, at least 20 laps each: random
// record types and lengths, pauses and floods, the engine held off now and
// then, the bus speed changed at random, and both readers started, stopped and
// slowed at random. The monitors in the rig are on all the time; the coverage
// checks show that the hard cases did happen. tools/rev1/check_ring.py judges
// what the readers gave out. Run other seeds with -Ptb_rev1_ring_rand.SEED=n.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_ring_rand #(
    parameter int SEED = 1
);

    localparam int EXPECTED_CHECKS = 66;

    reg clk = 1'b0;
    always #5.208 clk = !clk;

    ring_rig #(.TB("tb_rev1_ring_rand"), .NAME("a11"), .CHIP_AW(11), .IDX_SHIFT(8),
               .GUARD(128), .MEM_AW_0(11), .MEM_AW_1(11), .SEED(1000*SEED + 1))
        u_a11 (.clk_in(clk));
    ring_rig #(.TB("tb_rev1_ring_rand"), .NAME("one12"), .PRESENT1(0), .SEED(1000*SEED + 2))
        u_one (.clk_in(clk));
    ring_rig #(.TB("tb_rev1_ring_rand"), .NAME("a15"), .CHIP_AW(15), .IDX_SHIFT(11),
               .GUARD(1024), .MEM_AW_0(15), .MEM_AW_1(15), .SEED(1000*SEED + 3))
        u_a15 (.clk_in(clk));

    integer checks, errors;

    initial begin
        fork
            u_a11.random_run(24);
            u_one.random_run(24);
            u_a15.random_run(20);
        join
        checks = u_a11.checks + u_one.checks + u_a15.checks;
        errors = u_a11.errors + u_one.errors + u_a15.errors;
        $display("seed %0d: checks %0d, errors %0d (at %0.1f ms)", SEED, checks, errors,
                 $realtime / 1.0e6);
        if (errors != 0 || checks != EXPECTED_CHECKS)
            $fatal(1, "tb_rev1_ring_rand FAILED: %0d errors, %0d checks of %0d",
                   errors, checks, EXPECTED_CHECKS);
        $display("ALL CHECKS PASSED");
        $finish;
    end

    initial begin
        #600_000_000;
        $fatal(1, "tb_rev1_ring_rand: watchdog");
    end

endmodule

`default_nettype wire
