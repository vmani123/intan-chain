// ============================================================================
// tb_rev1_ring.sv -- the PSRAM ring, directed cases.
// ----------------------------------------------------------------------------
// Six rigs run side by side, one per start-up result: two chips, one chip in
// either place, a chip with a broken data line, a half-size part, and none.
// All run the start-up and wrap cases; the rest run on the two-chip rig.
// A seventh rig takes the stream offset past 2^31 bytes.
// The files the first six write are judged by tools/rev1/check_ring.py, which
// the manifest runs afterwards. The seventh's offsets jump, so its files are
// not judged.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_ring;

    localparam int EXPECTED_CHECKS = 239;

    reg clk = 1'b0;
    always #5.208 clk = !clk;

    ring_rig #(.NAME("two"), .SEED(101)) u_two (.clk_in(clk));
    ring_rig #(.NAME("one0"), .PRESENT1(0), .SEED(202)) u_one0 (.clk_in(clk));
    ring_rig #(.NAME("one1"), .PRESENT0(0), .SEED(303)) u_one1 (.clk_in(clk));
    ring_rig #(.NAME("bad1"), .STUCK1(1), .SEED(404)) u_bad1 (.clk_in(clk));
    ring_rig #(.NAME("sub1"), .ID0_1(8'h0D), .MEM_AW_1(11), .SEED(505)) u_sub1 (.clk_in(clk));
    ring_rig #(.NAME("none"), .PRESENT0(0), .PRESENT1(0), .SEED(606)) u_none (.clk_in(clk));

    ring_rig #(.NAME("far"), .SEED(707)) u_far (.clk_in(clk));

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

    // ---- the two-chip rig: ring of 8,192 bytes ---------------------------------
    integer    i, j, n, drops, out, sk, torn0;
    reg [31:0] base, lost, x, o0, o1, o2, o3, o4, o5, tgt;
    integer    w1;
    reg        reading;

    task poke(input [31:0] off, input [7:0] val);
        begin
            if (off[12]) u_two.u_m1.mem[off[11:0]] = val;
            else         u_two.u_m0.mem[off[11:0]] = val;
        end
    endtask

    function [7:0] peek(input [31:0] off);
        peek = off[12] ? u_two.u_m1.mem[off[11:0]] : u_two.u_m0.mem[off[11:0]];
    endfunction

    task push_n(input integer count, input integer plen);
        integer k;
        begin
            for (k = 0; k < count; k = k + 1) u_two.push(8'd0, plen, 0);
        end
    endtask

    // records without a drop, as fast as the FIFO allows, for `bytes` bytes
    integer pace = 0;          // clocks left to the readers after each record

    task flow(input [31:0] bytes, input integer pmax);
        reg [31:0] from;
        begin
            from = u_two.off_next;
            while (u_two.off_next - from < bytes) begin
                u_two.wait_room(284);
                u_two.push_rand(pmax, 0);
                repeat (pace) @(negedge clk);
            end
        end
    endtask

    task c_fit;
        begin
            u_two.drain;
            base = u_two.off_next;
            drops = u_two.ring_drops;
            u_two.hold = 1'b1;
            push_n(7, 256);
            u_two.push(8'd0, 32, 0);                    // 60 bytes: 2,048 in all
            x = u_two.off_next;
            u_two.push(8'd0, 0, 0);
            repeat (5) @(negedge clk);
            chk(u_two.ring_drops == drops + 1, "c_fit one drop");
            chk(u_two.ring_drop_off === x && u_two.ring_drop_len == 28, "c_fit which");
            u_two.hold = 1'b0;
            u_two.drain;
            chk(u_two.wr_done_off == x, "c_fit eight taken");
            out = u_two.n_out_a; lost = u_two.lost_a;
            u_two.rd_start(0, base, x, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_out_a == out + 8 && u_two.lost_a == lost, "c_fit read back");
        end
    endtask

    task c_hole;
        begin
            u_two.drain;
            sk = u_two.n_skip_a; drops = u_two.ring_drops;
            u_two.rd_start(0, u_two.wr_done_off, 32'd0, 1'b1);
            // a hole of one record between two taken ones, then two in a row
            u_two.hold = 1'b1;
            push_n(7, 256);
            u_two.push(8'd0, 256, 0);
            u_two.push(8'd0, 0, 0);
            push_n(2, 256);
            u_two.hold = 1'b0;
            u_two.drain;
            chk(u_two.ring_drops == drops + 3, "c_hole three drops");
            for (i = 0; i < 4; i = i + 1) u_two.push_rand(200, 1);
            u_two.wait_caught(2'b01);
            chk(u_two.n_skip_a > sk, "c_hole follower skips");

            // a hole at the end of the stream
            u_two.hold = 1'b1;
            push_n(7, 256);
            x = u_two.off_next;
            u_two.push(8'd0, 256, 0);
            u_two.hold = 1'b0;
            u_two.drain;
            u_two.wait_caught(2'b01);
            repeat (6000) @(negedge clk);
            chk(u_two.wr_done_off == x && u_two.cur_a == x, "c_hole waits at the end");
            sk = u_two.n_skip_a; out = u_two.n_out_a;
            u_two.push(8'd0, 100, 0);
            u_two.wait_caught(2'b01);
            chk(u_two.n_skip_a == sk + 1 && u_two.n_out_a == out + 1, "c_hole then jumps");

            // longer than a block and longer than the ring
            u_two.hold = 1'b1;
            push_n(40, 256);
            u_two.hold = 1'b0;
            u_two.drain;
            for (i = 0; i < 3; i = i + 1) begin
                u_two.push_rand(100, 1);
                u_two.wait_caught(2'b01);
            end
            chk(u_two.cur_a == u_two.off_next, "c_hole long");
            u_two.rd_end(0);

            // a range over a hole with several blocks of records behind it
            u_two.drain;
            base = u_two.off_next;
            u_two.push(8'd0, 100, 0);
            u_two.hold = 1'b1;
            push_n(8, 256);
            u_two.hold = 1'b0;
            u_two.drain;
            for (i = 0; i < 12; i = i + 1) begin
                u_two.wait_room(284);
                u_two.push(8'd0, 100, 0);
            end
            u_two.drain;
            out = u_two.n_out_b; lost = u_two.lost_b;
            u_two.rd_start(1, base, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(1);
            chk(u_two.lost_b != lost && u_two.n_out_b > out + 8, "c_hole range");
        end
    endtask

    // A start in the middle of a hole, at an address where a record of the lap
    // before begins. Only the offset field tells that it is an old one.
    task c_hole_mid;
        reg [31:0] h;
        begin
            flow_fixed(9216);
            u_two.drain;
            u_two.hold = 1'b1;
            push_n(16, 100);                            // 2,048 bytes, all taken
            h = u_two.off_next;
            push_n(10, 100);                            // the hole
            u_two.hold = 1'b0;
            u_two.drain;
            push_n(4, 100);
            u_two.drain;
            x = h + 128;
            chk(peek(x) == 8'h5A && peek(x + 1) == 8'hA5 &&
                {peek(x + 23), peek(x + 22), peek(x + 21), peek(x + 20)} == x - 32'd8192,
                "c_hole_mid old record there");
            out = u_two.n_out_a; sk = u_two.n_skip_a;
            u_two.rd_start(0, x, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_skip_a == sk + 1 && u_two.sfrom_a === x &&
                u_two.sto_a - h >= 32'd1280 && u_two.n_out_a <= out + 4, "c_hole_mid skipped");
        end
    endtask

    task flow_fixed(input [31:0] bytes);
        reg [31:0] from;
        begin
            from = u_two.off_next;
            while (u_two.off_next - from < bytes) begin
                u_two.wait_room(128);
                u_two.push(8'd0, 100, 0);
            end
        end
    endtask

    task c_old;
        begin
            u_two.drain;
            sk = u_two.cov_age; out = u_two.n_out_b;
            u_two.ready_pb = 1;
            u_two.rd_start(1, u_two.oldest_off, 32'd0, 1'b1);
            pace = 1600;
            flow(3 * 8192, 256);
            pace = 0;
            chk(u_two.cov_age > sk, "c_old skip by age");
            u_two.ready_pb = 8;
            u_two.drain;
            u_two.wait_caught(2'b10);
            chk(u_two.n_out_b > out, "c_old records out");
            u_two.rd_end(1);
        end
    endtask

    // Starts inside the guard with an idle writer: the reader must not read
    // there, and the search must land 2*GUARD away from the writer. One start
    // does not show that: the next indexed record is often far enough anyway.
    task c_guard;
        integer k, skips, near;
        begin
            flow(9000, 4);
            u_two.drain;
            x = u_two.oldest_within(32'd8192);
            chk(u_two.u_ring.u_wr.wr_head - x > 32'd8192 - 32'd256, "c_guard set-up");
            sk = u_two.n_skip_a; out = u_two.n_out_a;
            u_two.rd_start(0, x, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_skip_a == sk + 1 && u_two.sfrom_a === x, "c_guard skips");
            chk(u_two.u_ring.u_wr.wr_head - u_two.sto_a <= 32'd8192 - 32'd512, "c_guard lands");
            chk(u_two.n_out_a > out && u_two.cur_a == u_two.wr_done_off, "c_guard rest");

            skips = 0; near = 0;
            for (k = 0; k < 40; k = k + 1) begin
                flow(300, 256);
                u_two.drain;
                x = u_two.oldest_within(32'd8192);
                sk = u_two.n_skip_a;
                u_two.rd_start(0, x, u_two.wr_done_off, 1'b0);
                u_two.rd_wait(0);
                if (u_two.n_skip_a != sk) begin
                    skips = skips + 1;
                    if (u_two.u_ring.u_wr.wr_head - u_two.sto_a > 32'd8192 - 32'd512)
                        near = near + 1;
                end
            end
            chk(skips >= 20, "c_guard many skips");
            chk(near == 0, "c_guard all land clear");
        end
    endtask

    task c_oldest;
        integer k, ok;
        begin
            u_two.drain;
            lost = u_two.lost_a; out = u_two.n_out_a;
            base = u_two.off_next;
            reading = 1'b1;
            fork
                begin
                    while (reading) begin
                        u_two.push_rand(256, 0);
                        repeat (2500) @(negedge clk);
                    end
                end
                begin
                    for (k = 0; k < 100; k = k + 1) begin
                        repeat ({$random(u_two.seed_g)} % 8000) @(negedge clk);
                        @(negedge clk);
                        u_two.rd_start(0, u_two.oldest_off, u_two.oldest_off + 4, 1'b0);
                        u_two.rd_wait(0);
                    end
                    reading = 1'b0;
                end
            join
            chk(u_two.lost_a == lost, "c_oldest no loss");
            chk(u_two.n_out_a == out + 100, "c_oldest every record");
            chk(u_two.off_next - base >= 2 * 8192, "c_oldest two laps");
        end
    endtask

    task c_buf;
        integer k;
        begin
            u_two.drain;
            u_two.rd_start(0, u_two.wr_done_off, 32'd0, 1'b1);
            out = u_two.n_out_a; sk = u_two.n_skip_a; k = u_two.n_a;
            u_two.push(8'd0, 256, 0);
            while (u_two.n_a < k + 10) @(negedge clk);
            u_two.low_a = 1'b1;
            flow(2 * 8192, 256);
            u_two.drain;
            chk(u_two.n_out_a == out && u_two.valid_a === 1'b1, "c_buf held");
            u_two.low_a = 1'b0;
            while (u_two.n_out_a == out) @(negedge clk);
            chk(u_two.n_skip_a == sk && u_two.n_a == k + 284, "c_buf record whole");
            u_two.wait_caught(2'b01);
            chk(u_two.n_skip_a > sk, "c_buf then a skip");
            u_two.rd_end(0);
        end
    endtask

    task c_torn;
        integer k;
        begin
            torn0 = u_two.cov_torn;
            for (k = 0; k < 60; k = k + 1) begin
                u_two.drain;
                x = u_two.oldest_within(32'd8192 - 32'd256);
                u_two.rd_start(0, x, x + 4, 1'b0);
                push_n(7, 256);
                u_two.rd_wait(0);
            end
            chk(u_two.cov_torn > torn0, "c_torn R_POST exit taken");
        end
    endtask

    // clocks reader A spends checking a whole loaded record at offset post_at
    reg [31:0] post_at = 32'hFFFF_FFFF;
    integer    n_post = 0;
    always @(posedge clk)
        if (u_two.u_ring.u_rda.state == 4'd4 && u_two.cur_a === post_at) n_post = n_post + 1;

    // one damaged record in a group of five
    task bad_case(input integer kind);
        reg [31:0] first;
        integer    k, plen, n0;
        begin
            u_two.drain;
            first = u_two.off_next;
            for (k = 0; k < 5; k = k + 1) begin
                plen = (k == 4) ? 4 : 100;
                u_two.push(8'd0, plen, 0);
                if (k == ((kind == 4) ? 4 : 2)) tgt = u_two.off_next - ((k == 4) ? 32 : 128);
            end
            u_two.drain;
            case (kind)
                0: poke(tgt, 8'h5B);                              // magic
                1: poke(tgt + 20, peek(tgt + 20) ^ 8'h04);        // offset byte 0
                2: begin                                          // payload_len 257
                    poke(tgt + 18, 8'h01); poke(tgt + 19, 8'h01);
                end
                3: poke(tgt + 18, 8'd60);                         // smaller, legal
                4: begin                                          // 256 in the last one
                    poke(tgt + 18, 8'h00); poke(tgt + 19, 8'h01);
                end
                5: poke(tgt + 40, peek(tgt + 40) ^ 8'h80);        // payload
                6: poke(tgt + 125, peek(tgt + 125) ^ 8'h01);      // CRC
                default: poke(tgt + 23, peek(tgt + 23) ^ 8'h01);  // offset byte 3
            endcase
            $fwrite(u_two.fe, "BAD %0h\n", tgt);
            lost = u_two.lost_a; out = u_two.n_out_a;
            post_at = tgt; n0 = n_post;
            u_two.rd_start(0, first, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            if (kind == 2) chk(n_post == n0, "c_bad 257 left at the header");
            chk(u_two.lost_a != lost && u_two.n_out_a <= out + 4 &&
                u_two.cur_a == u_two.wr_done_off, "c_bad record left out");
            if (kind == 5 || kind == 6)
                chk(u_two.lost_a == lost + 128 && u_two.n_out_a == out + 4, "c_bad that one only");
            if (kind == 4)
                chk(u_two.lost_a == lost + 32 && u_two.n_out_a == out + 4, "c_bad last one only");
        end
    endtask

    task c_range;
        begin
            u_two.drain;
            o0 = u_two.off_next; u_two.push(8'd4, 0, 0);       // 28 bytes
            o1 = u_two.off_next; u_two.push(8'd0, 64, 0);
            o2 = u_two.off_next; u_two.push(8'd3, 14, 0);
            o3 = u_two.off_next; u_two.push(8'd2, 250, 0);
            o4 = u_two.off_next; u_two.push(8'd5, 28, 0);
            o5 = u_two.off_next; u_two.push(8'd4, 12, 0);
            u_two.drain;
            lost = u_two.lost_a; out = u_two.n_out_a;
            u_two.rd_start(0, o2, o2, 1'b0);
            u_two.rd_wait(0);
            u_two.rd_start(0, o3, o1, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_out_a == out && u_two.lost_a == lost, "c_range empty ranges");
            u_two.rd_start(0, o0, o2 + 4, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_out_a == out + 3 && u_two.cur_a == o3, "c_range to inside a record");
            u_two.rd_start(0, o4, u_two.wr_done_off + 1000, 1'b0);
            repeat (6000) @(negedge clk);
            chk(u_two.busy_a && u_two.n_out_a == out + 5, "c_range waits for data");
            u_two.push(8'd0, 8, 0);
            repeat (6000) @(negedge clk);
            chk(u_two.busy_a && u_two.n_out_a == out + 6, "c_range gets the data");
            u_two.rd_end(0);
            chk(u_two.lost_a == lost, "c_range no loss");
            u_two.rd_start(0, o1 + 1, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.lost_a != lost && u_two.cur_a == u_two.wr_done_off, "c_range odd from");
            lost = u_two.lost_a;
            u_two.rd_start(0, o3 + 4, o3 + 8, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.lost_a == lost + 4 && u_two.cur_a == o3 + 8, "c_range jump stops at to");
            // fewer than 28 bytes are left: no read may be asked (m_done)
            lost = u_two.lost_a; out = u_two.n_out_a;
            u_two.rd_start(0, u_two.wr_done_off - 4, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.lost_a == lost + 4 && u_two.n_out_a == out &&
                u_two.cur_a == u_two.wr_done_off, "c_range last bytes");
        end
    endtask

    task wait_state(input [3:0] s);
        begin
            while (u_two.u_ring.u_rda.state != s) @(negedge clk);
        end
    endtask

    integer dones = 0;
    always @(posedge clk) if (u_two.done_a) dones = dones + 1;

    task c_stop;
        integer d0;
        begin
            u_two.drain;
            base = u_two.wr_done_off;
            for (i = 0; i < 10; i = i + 1) u_two.push_rand(120, 0);
            u_two.drain;
            lost = u_two.lost_a; out = u_two.n_out_a; d0 = dones;
            // waiting at the head
            u_two.rd_start(0, u_two.wr_done_off, 32'd0, 1'b1);
            repeat (50) @(negedge clk);
            u_two.rd_stop(0);
            u_two.rd_wait(0);
            chk(u_two.cur_a == u_two.wr_done_off && u_two.n_out_a == out, "c_stop waiting");
            // at once after start
            u_two.rd_start(0, base, 32'd0, 1'b1);
            u_two.rd_stop(0);
            u_two.rd_wait(0);
            chk(u_two.cur_a == base && u_two.n_out_a == out, "c_stop before the load");
            // loading
            u_two.rd_start(0, u_two.cur_a, 32'd0, 1'b1);
            wait_state(4'd3);
            u_two.rd_stop(0);
            u_two.rd_wait(0);
            chk(u_two.cur_a == base && u_two.n_out_a == out, "c_stop loading");
            // between load and send
            u_two.rd_start(0, u_two.cur_a, 32'd0, 1'b1);
            wait_state(4'd4);
            u_two.rd_stop(0);
            u_two.rd_wait(0);
            chk(u_two.cur_a == base && u_two.n_out_a == out, "c_stop after the load");
            // sending, with a consumer that pauses
            u_two.ready_pa = 2;
            u_two.rd_start(0, u_two.cur_a, 32'd0, 1'b1);
            while (u_two.valid_a !== 1'b1) @(negedge clk);
            repeat (10) @(negedge clk);
            u_two.rd_stop(0);
            u_two.rd_wait(0);
            u_two.ready_pa = 8;
            chk(u_two.n_out_a == out + 1 && u_two.cur_a != base, "c_stop sending");
            // stop together with start
            @(negedge clk);
            u_two.from_a = base; u_two.follow_a = 1'b1;
            u_two.start_a = 1'b1; u_two.stop_a = 1'b1;
            @(negedge clk);
            u_two.start_a = 1'b0; u_two.stop_a = 1'b0;
            repeat (10) @(negedge clk);
            chk(!u_two.busy_a, "c_stop with start");
            // the rest; a start while busy is ignored
            u_two.rd_start(0, u_two.cur_a, u_two.wr_done_off, 1'b0);
            u_two.rd_start(0, base, 32'd0, 1'b1);
            u_two.rd_wait(0);
            chk(u_two.n_out_a == out + 10 && u_two.lost_a == lost &&
                u_two.cur_a == u_two.wr_done_off, "c_stop nothing lost");
            chk(dones == d0 + 6, "c_stop one done each");
            // start again in the clock after done
            u_two.from_a = base; u_two.to_a = base + 4; u_two.follow_a = 1'b0;
            u_two.start_a = 1'b1;
            @(negedge clk);
            u_two.start_a = 1'b0;
            while (u_two.done_a !== 1'b1) @(negedge clk);
            u_two.start_a = 1'b1;
            @(negedge clk);
            u_two.start_a = 1'b0;
            chk(u_two.busy_a === 1'b1, "c_stop start after done");
            u_two.rd_wait(0);
        end
    endtask

    // push some records and read them back from offset 0
    task push_and_read(input [8*32-1:0] name);
        begin
            x = u_two.off_next;
            for (i = 0; i < 6; i = i + 1) u_two.push_rand(200, 1);
            u_two.drain;
            out = u_two.n_out_a; sk = u_two.n_skip_a;
            u_two.rd_start(0, 32'd0, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_out_a == out + 6 && u_two.n_skip_a == sk + 1 &&
                u_two.sto_a === x, name);
        end
    endtask

    task to_chips(input [1:0] chips);
        begin
            while (!(u_two.ring_chips === chips &&
                     u_two.ring_ready === (chips != 2'b00))) @(negedge clk);
            repeat (10) @(negedge clk);
        end
    endtask

    task c_ovr;
        integer k, valid;
        begin
            u_two.drain;
            u_two.chips_ovr = 2'b01;
            u_two.chips_ovr_en = 1'b1;
            repeat (200) @(negedge clk);
            chk(u_two.ring_chips == 2'b11 && u_two.ring_ready, "c_ovr not stopped");
            u_two.rd_start(0, u_two.wr_done_off, 32'd0, 1'b1);
            u_two.stopped = 1'b1;
            repeat (200) @(negedge clk);
            chk(u_two.ring_chips == 2'b11 && u_two.ring_ready, "c_ovr reader busy");
            u_two.rd_end(0);
            to_chips(2'b01);
            chk(u_two.ring_bytes_log2 == 12 && !u_two.u_ring.wr_any &&
                u_two.oldest_off == u_two.wr_done_off, "c_ovr ring emptied");
            w1 = u_two.u_m1.n_writes;
            push_and_read("c_ovr one chip");
            chk(u_two.u_m1.n_writes == w1, "c_ovr chip 1 unused");
            u_two.chips_ovr = 2'b11;
            to_chips(2'b11);
            push_and_read("c_ovr two chips again");
            u_two.chips_ovr = 2'b00;
            to_chips(2'b00);
            drops = u_two.ring_drops;
            u_two.push_rand(64, 0);
            u_two.push_rand(64, 0);
            repeat (10) @(negedge clk);
            chk(u_two.ring_drops == drops + 2 && u_two.ring_bytes_log2 == 0, "c_ovr no chip");
            u_two.stopped = 1'b0;
            u_two.chips_ovr_en = 1'b0;
            repeat (200) @(negedge clk);
            chk(u_two.ring_chips == 2'b00, "c_ovr kept while running");
            u_two.stopped = 1'b1;
            to_chips(2'b11);
            push_and_read("c_ovr back");

            // stopped falls while the ring is being emptied: the chips asked
            // for when it began are still taken
            u_two.chips_ovr = 2'b01;
            u_two.chips_ovr_en = 1'b1;
            while (u_two.ring_ready !== 1'b0) @(negedge clk);
            u_two.stopped = 1'b0;
            while (u_two.ring_ready !== 1'b1) @(negedge clk);
            chk(u_two.ring_chips == 2'b01, "c_ovr choice kept");
            push_and_read("c_ovr choice reads");

            // the index is emptied, and the first record of the new filling
            // gets an entry although the record before it shares its block
            u_two.push(8'd4, 4, 0);
            if ((u_two.off_next - 32'd32) >> 9 != u_two.off_next >> 9) u_two.push(8'd4, 4, 0);
            u_two.drain;
            u_two.stopped = 1'b1;
            u_two.chips_ovr = 2'b11;
            to_chips(2'b11);
            valid = 0;
            for (k = 0; k < 16; k = k + 1)
                if (u_two.u_ring.u_wr.g_ix[0].u_ix.mem[k][30] !== 1'b0) valid = valid + 1;
            chk(valid == 0, "c_ovr index emptied");
            push_and_read("c_ovr index reads");
            // x: the first of those records
            out = u_two.n_out_a;
            chk(u_two.u_ring.u_wr.g_ix[0].u_ix.mem[x[12:9]] === {1'b1, x[31:2]},
                "c_ovr first record indexed");

            // the override comes while a record is still coming in
            fork
                u_two.push(8'd0, 256, 3);
                begin
                    repeat (60) @(negedge clk);
                    u_two.chips_ovr = 2'b01;
                end
            join
            to_chips(2'b01);
            chk(!u_two.u_ring.wr_any && u_two.oldest_off == u_two.wr_done_off,
                "c_ovr record coming in");
            push_and_read("c_ovr after it");
            u_two.chips_ovr_en = 1'b0;
            to_chips(2'b11);
        end
    endtask

    task c_clear;
        begin
            u_two.drain;
            chk(u_two.ring_drops != 0 && u_two.lost_a != 0 && u_two.lost_b != 0, "c_clear set-up");
            @(negedge clk);
            u_two.clear = 1'b1;
            @(negedge clk);
            u_two.clear = 1'b0;
            chk(u_two.ring_drops == 0 && u_two.lost_a == 0 && u_two.lost_b == 0, "c_clear zero");
            // the clear wins over a count in the same clock
            u_two.hold = 1'b1;
            push_n(7, 256);
            u_two.clear = 1'b1;
            push_n(1, 256);
            repeat (5) @(negedge clk);
            u_two.clear = 1'b0;
            chk(u_two.ring_drops == 0, "c_clear wins");
            u_two.hold = 1'b0;
            u_two.drain;
        end
    endtask

    // the record lengths of both sessions of c_stale
    function integer stale_len(input integer k);
        stale_len = (k * 37 + 5) % 201;
    endfunction

    task c_stale;
        integer k, count;
        begin
            // first session: less than one lap, so that each address holds
            // the record that has that offset
            u_two.stopped = 1'b0;
            u_two.start_up(32'd0);
            u_two.wait_ready;
            count = 0;
            while (u_two.off_next < 8192 - 600) begin
                u_two.wait_room(284);
                u_two.push(8'd0, stale_len(count), 0);
                count = count + 1;
            end
            u_two.drain;
            u_two.push(8'd0, 256, 0);
            while (!(u_two.b_gnt === 1'b1 && u_two.b_we)) @(negedge clk);
            repeat (30) @(negedge clk);
            chk(u_two.cs_n != 2'b11, "c_stale in a burst");
            chk(u_two.u_m0.err_total() == 0 && u_two.u_m1.err_total() == 0, "c_stale before reset");
            // the reset cuts the burst, which the model reports
            $display("c_stale: a reset cuts a burst on purpose; one model report follows");
            u_two.rst_n = 1'b0;
            repeat (10) @(negedge clk);
            u_two.u_m0.clear_errors;
            u_two.u_m1.clear_errors;

            // second session: the same lengths, other payloads, and a hole
            u_two.start_up(32'd0);
            u_two.rd_start(0, 32'd0, 32'd0, 1'b1);
            repeat (100) @(negedge clk);
            chk(u_two.busy_a && !u_two.ring_ready, "c_stale start before ready");
            u_two.wait_ready;
            for (k = 0; k < count; k = k + 1) begin
                if (k == 12) begin u_two.drain; u_two.hold = 1'b1; end
                if (k == 34) begin u_two.hold = 1'b0; u_two.drain; end
                if (!u_two.hold) u_two.wait_room(284);
                u_two.push(8'd0, stale_len(k), 0);
            end
            u_two.wait_caught(2'b01);
            chk(u_two.ring_drops != 0 && u_two.lost_a != 0, "c_stale hole skipped");
            u_two.rd_end(0);
        end
    endtask

    task c_wrap32;
        begin
            // the last session has records just below 2^32; this one starts
            // above 0, so those offsets are before its first_off. Address 0 of
            // each chip is left out: the line test writes there.
            u_two.start_up(32'hFFFF_F100);
            u_two.wait_ready;
            for (i = 0; i < 4; i = i + 1) u_two.push(8'd0, 100, 0);
            u_two.drain;
            u_two.start_up(32'h0000_0100);
            u_two.wait_ready;
            for (i = 0; i < 4; i = i + 1) u_two.push(8'd0, 60, 0);
            u_two.drain;
            out = u_two.n_out_a; sk = u_two.n_skip_a;
            u_two.rd_start(0, 32'hFFFF_F100, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.n_skip_a == sk + 1 && u_two.sto_a === 32'h100 &&
                u_two.n_out_a == out + 4, "c_wrap32 before first_off");
            u_two.start_up(32'hFFFF_E000);
            u_two.wait_ready;
            for (i = 0; i < 4; i = i + 1) u_two.push_rand(200, 0);
            u_two.drain;
            out = u_two.n_out_a;
            u_two.rd_start(0, 32'hFFFF_D000, u_two.wr_done_off, 1'b0);
            u_two.rd_wait(0);
            chk(u_two.sto_a === 32'hFFFF_E000 && u_two.n_out_a == out + 4, "c_wrap32 first_off");
            u_two.c_wrap(3);
            chk(u_two.wr_done_off < 32'h8000_0000, "c_wrap32 crossed");
            // a slow reader across 2^32
            u_two.start_up(32'hFFFF_C000);
            u_two.wait_ready;
            flow(12000, 256);
            sk = u_two.cov_age; out = u_two.n_out_b;
            u_two.ready_pb = 1;
            u_two.rd_start(1, u_two.oldest_off, 32'd0, 1'b1);
            pace = 1600;
            flow(3 * 8192, 256);
            pace = 0;
            u_two.ready_pb = 8;
            u_two.drain;
            u_two.wait_caught(2'b10);
            chk(u_two.cov_age > sk && u_two.n_out_b > out, "c_wrap32 slow reader");
            u_two.rd_end(1);
        end
    endtask

    // The writer's list of pending records and holes is full before the FIFO
    // is: at 24 MHz with both readers busy, a 284-byte record that does not fit
    // (dropped, so a hole) alternates with an empty one of 28 bytes (taken),
    // and each pair takes two entries. The list has 128.
    integer max_dcnt = 0;
    always @(posedge clk)
        if (u_two.rst_n && u_two.u_ring.u_wr.dcnt > max_dcnt)
            max_dcnt = u_two.u_ring.u_wr.dcnt;

    task c_desc;
        integer k, lim0, drop0, taken, big, big_taken, back;
        reg     writing;
        begin
            u_two.start_up(32'd0);
            u_two.wait_ready;
            u_two.fast = 1'b0;
            lim0 = u_two.cov_lim; drop0 = u_two.n_drop;
            big = 0; big_taken = 0;
            max_dcnt = 0;
            writing = 1'b1;
            fork
                begin
                    push_n(10, 256);
                    u_two.drain;
                    for (k = 0; k < 1500 && u_two.cov_lim < lim0 + 8; k = k + 1) begin
                        if (u_two.held > 2048 - 284) begin
                            u_two.push(8'd0, 256, 0);
                            big = big + 1;
                            if (u_two.r_acc[u_two.nrec - 1]) big_taken = big_taken + 1;
                        end
                        u_two.push(8'd4, 0, 0);
                    end
                    u_two.drain;
                    writing = 1'b0;
                end
                while (writing) begin
                    u_two.rd_start(0, u_two.oldest_off, u_two.wr_done_off, 1'b0);
                    u_two.rd_wait(0);
                end
                while (writing) begin
                    u_two.rd_start(1, u_two.oldest_off, u_two.wr_done_off, 1'b0);
                    u_two.rd_wait(1);
                end
            join
            taken = 0;
            for (i = 0; i < u_two.nrec; i = i + 1)
                if (u_two.r_acc[i]) begin
                    taken = taken + 1;
                    x = u_two.r_off[i] + u_two.r_len[i];
                end
            $display("c_desc: %0d records, %0d taken, %0d refused, %0d of them with FIFO space, list up to %0d",
                     u_two.nrec, taken, u_two.nrec - taken, u_two.cov_lim - lim0, max_dcnt);
            chk(u_two.cov_lim > lim0, "c_desc refused by the limit");
            chk(max_dcnt > 126 && max_dcnt <= 128, "c_desc list within 128");
            chk(big > 0 && big_taken == 0, "c_desc long ones refused");
            chk(u_two.ring_drops == u_two.nrec - taken &&
                u_two.n_drop - drop0 == u_two.nrec - taken, "c_desc drop count");
            chk(u_two.wr_done_off == x, "c_desc last one written");
            // every taken record still in the ring, each read by its offset
            out = u_two.n_out_a; sk = u_two.n_skip_a; lost = u_two.lost_a;
            back = 0;
            for (i = 0; i < u_two.nrec; i = i + 1)
                if (u_two.r_acc[i] &&
                    u_two.u_ring.u_wr.wr_head - u_two.r_off[i] <= 32'd8192 - 32'd512) begin
                    u_two.rd_start(0, u_two.r_off[i], u_two.r_off[i] + 4, 1'b0);
                    u_two.rd_wait(0);
                    back = back + 1;
                end
            chk(back >= 16, "c_desc records to read back");
            chk(u_two.n_out_a == out + back && u_two.n_skip_a == sk && u_two.lost_a == lost,
                "c_desc every one read back");
        end
    endtask

    // The stream runs on past 2^31 bytes: first_off has to be given up after
    // one lap, or every start would jump back to it.
    task c_far;
        integer   k, n0, s0;
        reg [31:0] from;
        begin
            u_far.start_up(32'd0);
            u_far.wait_ready;
            u_far.fast = 1'b1;
            for (k = 0; k < 4; k = k + 1) begin
                if (k > 0) u_far.off_next = u_far.off_next + 32'h5000_0000;
                from = u_far.off_next;
                while (u_far.off_next - from < 9000) begin
                    u_far.wait_room(284);
                    u_far.push_rand(256, 0);
                end
                u_far.drain;
                if (k == 0) chk(u_far.u_ring.first_vld === 1'b0, "c_far first_off given up");
                n0 = u_far.n_out_a; s0 = u_far.n_skip_a;
                u_far.rd_start(0, u_far.oldest_off, u_far.wr_done_off, 1'b0);
                u_far.rd_wait(0);
                chk(u_far.n_skip_a == s0 && u_far.n_out_a > n0 + 10, "c_far read back");
            end
            u_far.finish_rig;
        end
    endtask

    task run_two;
        integer k;
        begin
            u_two.c_cfg_early(2'b11, 1'b0, 5'd13, 2'b00);
            u_two.c_wrap(4);
            c_fit;
            c_hole;
            c_hole_mid;
            u_two.fast = 1'b1;                          // the long cases at 48 MHz
            c_old;
            c_guard;
            c_oldest;
            c_buf;
            c_torn;
            for (k = 0; k < 8; k = k + 1) bad_case(k);
            u_two.fast = 1'b0;
            c_range;
            c_stop;
            c_ovr;
            c_clear;
            u_two.fast = 1'b1;
            c_stale;
            c_wrap32;
            c_desc;
            u_two.finish_rig;
        end
    endtask

    initial begin
        fork
            run_two;
            c_far;
            begin
                u_one0.c_cfg_early(2'b01, 1'b0, 5'd12, 2'b00);
                u_one0.c_wrap(4);
                // an override cannot bring in an absent chip
                u_one0.stopped = 1'b1;
                u_one0.chips_ovr = 2'b11;
                u_one0.chips_ovr_en = 1'b1;
                repeat (500) @(negedge clk);
                chk(u_one0.ring_chips == 2'b01 && u_one0.ring_ready, "c_ovr absent chip");
                u_one0.finish_rig;
            end
            begin
                u_one1.c_cfg_early(2'b10, 1'b0, 5'd12, 2'b00);
                u_one1.c_wrap(4);
                u_one1.finish_rig;
            end
            begin
                u_bad1.c_cfg_early(2'b01, 1'b0, 5'd12, 2'b10);
                u_bad1.c_wrap(4);
                u_bad1.finish_rig;
            end
            begin
                u_sub1.c_cfg_early(2'b11, 1'b1, 5'd12, 2'b00);
                u_sub1.c_wrap(4);
                chk(u_sub1.max_addr0 < 2048 && u_sub1.max_addr0 > 1024, "sub1 chip 0 half used");
                u_sub1.finish_rig;
            end
            begin
                u_none.c_cfg_early(2'b00, 1'b0, 5'd0, 2'b00);
                u_none.finish_rig;
            end
        join
        checks = checks + u_two.checks + u_one0.checks + u_one1.checks + u_bad1.checks
                 + u_sub1.checks + u_none.checks + u_far.checks;
        errors = errors + u_two.errors + u_one0.errors + u_one1.errors + u_bad1.errors
                 + u_sub1.errors + u_none.errors + u_far.errors;
        $display("checks %0d, errors %0d (at %0.1f ms)", checks, errors, $realtime / 1.0e6);
        if (errors != 0 || checks != EXPECTED_CHECKS)
            $fatal(1, "tb_rev1_ring FAILED: %0d errors, %0d checks of %0d",
                   errors, checks, EXPECTED_CHECKS);
        $display("ALL CHECKS PASSED");
        $finish;
    end

    initial begin
        #400_000_000;
        $fatal(1, "tb_rev1_ring: watchdog");
    end

endmodule

`default_nettype wire
