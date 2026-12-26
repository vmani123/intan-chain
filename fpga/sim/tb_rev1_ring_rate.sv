// ============================================================================
// tb_rev1_ring_rate.sv -- what rate the PSRAM ring takes, both readers on.
// ----------------------------------------------------------------------------
// The rig with two chips, 284-byte records, both readers following with ready
// always high. It proves the numbers of docs/rev1/briefs/M4.md 3.6:
//   r_gap     writer grant to writer grant is exactly one write burst plus the
//             two ticks of the arbiter whenever the writer has more to send
//   r_max     a record every 2,800 ticks at 24 MHz, 1,450 at 48 MHz: no drop
//   r_full    128 raw channels at 16.3 kS/s, a record every 5,882 ticks: both
//             readers keep up at 48 MHz; at 24 MHz only reader A does
//   r_slow    2,000 S/s: each record is out of both before the next comes
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_ring_rate;

    localparam int EXPECTED_CHECKS = 28;

    reg clk = 1'b0;
    always #5.208 clk = !clk;

    ring_rig #(.TB("tb_rev1_ring_rate"), .NAME("two"), .SEED(7)) u (.clk_in(clk));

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

    // ---- the writer's grant spacing ------------------------------------------
    integer cyc = 0, last_gnt = 0, last_len = 0;
    integer gaps = 0, gaps32 = 0, bad_gaps = 0;
    reg     more = 1'b0;            // the writer had more to send at its last grant
    integer want;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!u.rst_n) more = 1'b0;
        else if (u.c_gnt[0]) begin
            if (more) begin
                want = u.fast ? 23 + 4*last_len : 40 + 8*last_len;
                gaps = gaps + 1;
                if (last_len == 32) gaps32 = gaps32 + 1;
                if (cyc - last_gnt != want) begin
                    if (bad_gaps < 5)
                        $display("writer gap %0d, expected %0d (at %0.1f ns)",
                                 cyc - last_gnt, want, $realtime);
                    bad_gaps = bad_gaps + 1;
                end
            end
            last_gnt = cyc;
            last_len = u.c_len[0 +: 7];
            more = !u.u_ring.u_wr.pop || (u.u_ring.u_wr.dcnt > 1);
        end
    end

    task begin_run(input bit speed);
        begin
            u.start_up(32'd0);
            u.fast = speed;
            u.wait_ready;
            u.rd_start(0, 32'd0, 32'd0, 1'b1);
            u.rd_start(1, 32'd0, 32'd0, 1'b1);
        end
    endtask

    task end_run;
        begin
            u.drain;
            u.rd_end(0);
            u.rd_end(1);
        end
    endtask

    // count records of 284 bytes, one every `every` ticks
    task paced(input integer count, input integer every);
        integer k, t0;
        begin
            t0 = cyc;
            for (k = 0; k < count; k = k + 1) begin
                while (cyc - t0 < k * every) @(negedge clk);
                u.push(8'd0, 256, 0);
            end
            while (cyc - t0 < count * every) @(negedge clk);
        end
    endtask

    task r_gap(input bit speed);
        integer g, g32, b, k;
        begin
            begin_run(speed);
            g = gaps; g32 = gaps32; b = bad_gaps;
            for (k = 0; k < 7; k = k + 1) u.push(8'd0, 256, 0);
            end_run;
            chk(gaps - g >= 60 && gaps32 - g32 >= 48, "r_gap enough intervals");
            chk(bad_gaps == b, "r_gap write time exact");
        end
    endtask

    task r_max(input bit speed, input integer every);
        begin
            begin_run(speed);
            paced(200, every);
            chk(u.ring_drops == 0, speed ? "r_max48 no drop" : "r_max24 no drop");
            chk(u.busy_a && u.busy_b, "r_max both reading");
            $display("r_max %0d MHz: a record every %0d ticks, lost a %0d, b %0d",
                     speed ? 48 : 24, every, u.lost_a, u.lost_b);
            end_run;
        end
    endtask

    integer out_a, out_b, k, t0, late;

    initial begin
        r_gap(1'b0);
        r_gap(1'b1);
        r_max(1'b0, 2800);
        r_max(1'b1, 1450);

        // 16.3 kS/s raw at 48 MHz
        begin_run(1'b1);
        out_a = u.n_out_a; out_b = u.n_out_b;
        paced(200, 5882);
        u.wait_caught(2'b11);
        chk(u.ring_drops == 0, "r_full48 no drop");
        chk(u.lost_a == 0 && u.lost_b == 0, "r_full48 no loss");
        chk(u.n_out_a == out_a + 200 && u.n_out_b == out_b + 200, "r_full48 all out");
        end_run;

        // the same at 24 MHz: reader B cannot keep up
        begin_run(1'b0);
        out_a = u.n_out_a;
        paced(200, 5882);
        u.wait_caught(2'b01);
        chk(u.ring_drops == 0, "r_full24 no drop");
        chk(u.lost_a == 0 && u.n_out_a == out_a + 200, "r_full24 A keeps up");
        chk(u.lost_b != 0, "r_full24 B loses");
        $display("r_full24: reader B lost %0d of %0d bytes", u.lost_b, 200*284);
        end_run;

        // 2,000 S/s
        begin_run(1'b0);
        out_a = u.n_out_a; out_b = u.n_out_b;
        late = 0;
        t0 = cyc;
        for (k = 0; k < 30; k = k + 1) begin
            while (cyc - t0 < k * 48000) @(negedge clk);
            if (u.n_out_a != out_a + k || u.n_out_b != out_b + k) late = late + 1;
            u.push(8'd0, 256, 0);
        end
        u.wait_caught(2'b11);
        chk(late == 0, "r_slow24 each out before next");
        chk(u.ring_drops == 0 && u.lost_a == 0 && u.lost_b == 0, "r_slow24 no drop, loss");
        chk(u.n_out_a == out_a + 30 && u.n_out_b == out_b + 30, "r_slow24 all out");
        end_run;

        u.finish_rig;
        checks = checks + u.checks;
        errors = errors + u.errors;
        $display("checks %0d, errors %0d (at %0.1f ms)", checks, errors, $realtime / 1.0e6);
        if (errors != 0 || checks != EXPECTED_CHECKS)
            $fatal(1, "tb_rev1_ring_rate FAILED: %0d errors, %0d checks of %0d",
                   errors, checks, EXPECTED_CHECKS);
        $display("ALL CHECKS PASSED");
        $finish;
    end

    initial begin
        #400_000_000;
        $fatal(1, "tb_rev1_ring_rate: watchdog");
    end

endmodule

`default_nettype wire
