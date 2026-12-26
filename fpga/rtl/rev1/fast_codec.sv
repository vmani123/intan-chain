// ============================================================================
// fast_codec.sv -- one 128-channel sample in, its coded payload out.
// ----------------------------------------------------------------------------
// The coder of docs/rev1/CODEC.md, bit-exact with tools/rev1/codec_ref.py, on
// the clock schedule of its section 9: one channel every 6 clocks, channels 0
// to N_CH-1, no multiplier, no divider. A pass is started by `start`, reads the
// sample from the store of emg_stage, moves the state of every channel on and
// fills a payload buffer. A keyframe pass (`key`) sets the state from the
// sample instead and writes no code.
//
// WHY ONE CHANNEL AT A TIME, 6 CLOCKS EACH
//   A channel is finished with its state before the next is read, so there are
//   no hazards and no forwarding. Only the code register and the byte packer
//   run on into the next channel's clocks.
//
// WHY THE STEPS ARE SPLIT THE WAY THEY ARE
//   The state block RAM has no output register, so its output is the slowest
//   source. Clock 1 does only one compare on each of two paths, and the final
//   compare waits for clock 2. `dcost` and `dA` take the old cost and A off the
//   RAM early, and the packed byte is registered before the payload RAM.
//
// WHY THE PASS NEVER ENDS EARLY
//   The state must move on even when the sample turns out too long to send
//   coded, so all channels are always done. Bytes past MAX_BYTES are counted
//   but not written. The pass time is the same for every sample: `done` is
//   high 6*N_CH + 8 clocks after `start` (776 for 128 channels).
//
// The state memory is not cleared: a keyframe writes it before it is used.
// ============================================================================

`default_nettype none

module fast_codec #(
    parameter int N_CH      = 128,              // channels per sample: a power of two
    parameter int MAX_BYTES = 252               // longest payload that is sent coded
) (
    input  wire                     clk,        // 96 MHz
    input  wire                     rst_n,      // synchronous, active low

    input  wire                     start,      // strobe: code the sample now in the store. Only when !busy
    input  wire                     key,        // with start: 1 = keyframe pass (set the state, no code)
    output wire                     busy,       // a pass is running (first clock after start, up to done)

    // sample store, read port. One clock of latency; data must hold until the next smp_en
    output wire                     smp_en,     // high in clock 0 of each channel only
    output wire [$clog2(N_CH)-1:0]  smp_ch,     // 0, 1, ... N_CH-1
    input  wire signed [15:0]       smp_data,

    // result, valid from done until the next start
    output reg                      done,       // strobe: the pass has ended, the payload is readable
    output reg                      fits,       // payload is at most MAX_BYTES. Meaningless after a keyframe pass
    output reg  [8:0]               len,        // payload bytes, ceil(bits / 8), up to 448

    // payload buffer, read port. One clock of latency, holds until the next rd_en
    input  wire                     rd_en,
    input  wire [7:0]               rd_addr,    // 0 to MAX_BYTES-1
    output reg  [7:0]               rd_data
);

    localparam int CHW = $clog2(N_CH);

    localparam [20:0] COST_INIT = 21'd64;       // cost[2] starts at 0 instead
    localparam [19:0] A_INIT    = 20'd1024;
    localparam [15:0] QMAX      = 16'd12;       // this many zeros mean "escape"

    // ---- sequencer --------------------------------------------------------
    localparam [1:0] IDLE = 2'd0, RUN = 2'd1, TAIL = 2'd2;

    reg [1:0]     state;
    reg [2:0]     ph;               // 0..5 in RUN, 0..6 in TAIL
    reg [CHW-1:0] c;                // channel
    reg           key_r;

    wire run   = (state == RUN);
    wire go    = start && (state == IDLE);
    wire flush = (state == TAIL) && (ph == 3'd6);

    assign busy   = (state != IDLE);
    assign smp_en = run && (ph == 3'd0);
    assign smp_ch = c;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE;
            ph    <= '0;
            c     <= '0;
            key_r <= 1'b0;
            done  <= 1'b0;
        end else begin
            done <= flush;
            case (state)
                IDLE: if (start) begin
                    state <= RUN;
                    ph    <= '0;
                    c     <= '0;
                    key_r <= key;
                end
                RUN: if (ph == 3'd5) begin
                    ph <= '0;
                    if (c == {CHW{1'b1}}) state <= TAIL;
                    else                  c <= c + 1'b1;
                end else begin
                    ph <= ph + 3'd1;
                end
                TAIL: if (flush) begin
                    state <= IDLE;
                    ph    <= '0;
                end else begin
                    ph <= ph + 3'd1;
                end
                default: state <= IDLE;
            endcase
        end
    end

    // ---- state memory -----------------------------------------------------
    // x1 [15:0], A [35:16], cost[0..3] from bit 36, 21 bits each.
    (* ram_style = "block" *) reg [119:0] st_mem [0:N_CH-1];
    reg  [119:0] st_q;              // read in phase 0, holds through phase 5
    wire         st_we = run && (ph == 3'd5);
    wire [119:0] st_wd;

    always @(posedge clk) begin
        if (st_we)  st_mem[c] <= st_wd;
        if (smp_en) st_q      <= st_mem[c];
    end

    wire signed [15:0] x1   = st_q[15:0];
    wire [19:0]        a_q  = st_q[35:16];
    wire [20:0]        cost0 = st_q[56:36];
    wire [20:0]        cost1 = st_q[77:57];
    wire [20:0]        cost2 = st_q[98:78];
    wire [20:0]        cost3 = st_q[119:99];

    // ---- clock 1: pairwise winners, k, gains, the step for the next one ---
    reg [20:0] win01, win23;        // smaller cost of each pair
    reg [1:0]  j01, j23;
    reg [3:0]  k;
    reg signed [16:0] left;         // step of the channel before, this sample
    reg signed [16:0] g1, g2, g3;

    wire signed [18:0] left19 = {{2{left[16]}}, left};
    wire signed [18:0] left3  = left19 + (left19 <<< 1);

    reg [3:0] k_now;                // bitlen(A >> 5)
    integer   b;
    always @* begin
        k_now = 4'd0;
        for (b = 5; b < 20; b = b + 1)
            if (a_q[b]) k_now = 4'(b - 4);
    end

    always @(posedge clk) begin
        if (run && ph == 3'd1) begin
            // the second of a pair only if strictly smaller: a tie keeps the lower j
            if (cost1 < cost0) begin win01 <= cost1; j01 <= 2'd1; end
            else               begin win01 <= cost0; j01 <= 2'd0; end
            if (cost3 < cost2) begin win23 <= cost3; j23 <= 2'd3; end
            else               begin win23 <= cost2; j23 <= 2'd2; end
            k  <= k_now;
            g1 <= left >>> 1;
            g2 <= left3[18:2];
            g3 <= left;
        end
    end

    always @(posedge clk) begin
        if (!rst_n)                 left <= '0;
        else if (go)                left <= '0;
        else if (run && ph == 3'd1) left <= {smp_data[15], smp_data} - {x1[15], x1};
    end

    // ---- clock 2: the winner and the four predictions ---------------------
    function [15:0] clamp16(input signed [17:0] v);
        if      (v > 18'sd32767)  clamp16 = 16'h7FFF;
        else if (v < -18'sd32768) clamp16 = 16'h8000;
        else                      clamp16 = v[15:0];
    endfunction

    wire signed [17:0] x1w = {{2{x1[15]}}, x1};

    reg [1:0]         best;
    reg signed [15:0] p0, p1, p2, p3;

    always @(posedge clk) begin
        if (run && ph == 3'd2) begin
            best <= (win23 < win01) ? j23 : j01;
            p0   <= x1;
            p1   <= clamp16(x1w + $signed({g1[16], g1}));
            p2   <= clamp16(x1w + $signed({g2[16], g2}));
            p3   <= clamp16(x1w + $signed({g3[16], g3}));
        end
    end

    // ---- clock 3: the four differences, not wrapped -----------------------
    wire signed [16:0] xw = {smp_data[15], smp_data};

    reg signed [16:0] r0, r1, r2, r3;

    always @(posedge clk) begin
        if (run && ph == 3'd3) begin
            r0 <= xw - $signed({p0[15], p0});
            r1 <= xw - $signed({p1[15], p1});
            r2 <= xw - $signed({p2[15], p2});
            r3 <= xw - $signed({p3[15], p3});
        end
    end

    // ---- clock 4: magnitudes, the folded error, the decayed old values ----
    function [15:0] mag(input signed [16:0] v);
        mag = v[16] ? 16'(-v) : v[15:0];
    endfunction

    // the low 16 bits of the difference ARE wrap16(x - P)
    wire [15:0] e = (best == 2'd0) ? r0[15:0]
                  : (best == 2'd1) ? r1[15:0]
                  : (best == 2'd2) ? r2[15:0]
                  :                  r3[15:0];

    reg [15:0] m0, m1, m2, m3;
    reg [15:0] u;
    reg [20:0] dcost0, dcost1, dcost2, dcost3;
    reg [19:0] da;

    always @(posedge clk) begin
        if (run && ph == 3'd4) begin
            m0     <= mag(r0);
            m1     <= mag(r1);
            m2     <= mag(r2);
            m3     <= mag(r3);
            u      <= {e[14:0], 1'b0} ^ {16{e[15]}};
            dcost0 <= cost0 - (cost0 >> 5);
            dcost1 <= cost1 - (cost1 >> 5);
            dcost2 <= cost2 - (cost2 >> 5);
            dcost3 <= cost3 - (cost3 >> 5);
            da     <= a_q - (a_q >> 4);
        end
    end

    // ---- clock 5: new state; q --------------------------------------------
    // No update can overflow (CODEC.md section 3), so nothing saturates.
    wire [20:0] ncost0 = dcost0 + {5'd0, m0};
    wire [20:0] ncost1 = dcost1 + {5'd0, m1};
    wire [20:0] ncost2 = dcost2 + {5'd0, m2};
    wire [20:0] ncost3 = dcost3 + {5'd0, m3};
    wire [19:0] na     = da + {4'd0, u};

    assign st_wd = key_r
                 ? {COST_INIT, 21'd0, COST_INIT, COST_INIT, A_INIT, smp_data}
                 : {ncost3, ncost2, ncost1, ncost0, na, smp_data};

    reg [15:0] q;
    reg        q_v;                 // high in clock 6: q, u and k make a code

    always @(posedge clk) begin
        if (st_we) q <= u >> k;
    end

    always @(posedge clk) begin
        if (!rst_n) q_v <= 1'b0;
        else        q_v <= st_we && !key_r;
    end

    // ---- clock 6: the code ------------------------------------------------
    // The leading zeros need no logic: shifting `acc` by `length` makes them.
    wire        esc  = (q >= QMAX);
    wire [16:0] one  = 17'd1 << k;
    wire [16:0] low  = {1'b0, u} & (one - 17'd1);

    reg [16:0] value;
    reg [4:0]  length;
    reg        code_v;

    always @(posedge clk) begin
        if (q_v) begin
            value  <= esc ? {1'b0, u} : (one | low);
            length <= esc ? 5'd28 : q[4:0] + 5'd1 + {1'b0, k};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) code_v <= 1'b0;
        else        code_v <= q_v;
    end

    // ---- clock 7 on: the byte packer --------------------------------------
    reg [34:0] acc;                 // bits above `nw` are old and never read
    reg [5:0]  nw;                  // bits waiting
    reg [11:0] total;               // bits of this pass
    reg [8:0]  bidx;                // bytes made, also those past MAX_BYTES
    reg [7:0]  byte_r;
    reg        pay_we;
    reg [7:0]  pay_wa;

    wire take_byte  = !code_v && (nw >= 6'd8);
    wire flush_byte = flush && (nw != 6'd0) && !take_byte;

    wire [7:0] full_byte = 8'(acc >> (nw - 6'd8));
    wire [7:0] last_byte = 8'(acc[7:0] << (4'd8 - {1'b0, nw[2:0]}));

    always @(posedge clk) begin
        if (go)          acc <= '0;
        else if (code_v) acc <= (acc << length) | {18'd0, value};
        if (take_byte)       byte_r <= full_byte;
        else if (flush_byte) byte_r <= last_byte;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            nw     <= '0;
            total  <= '0;
            bidx   <= '0;
            pay_we <= 1'b0;
            pay_wa <= '0;
        end else begin
            pay_we <= 1'b0;
            if (go) begin
                nw    <= '0;
                total <= '0;
                bidx  <= '0;
            end else if (code_v) begin
                nw    <= nw + {1'b0, length};
                total <= total + {7'd0, length};
            end else if (take_byte || flush_byte) begin
                nw     <= take_byte ? nw - 6'd8 : 6'd0;
                bidx   <= bidx + 9'd1;
                pay_we <= (bidx < 9'(MAX_BYTES));
                pay_wa <= bidx[7:0];
            end
        end
    end

    // settled long before `done`
    always @(posedge clk) begin
        fits <= (total <= 12'(8 * MAX_BYTES));
        len  <= 9'((total + 12'd7) >> 3);
    end

    // ---- the payload buffer -----------------------------------------------
    (* ram_style = "block" *) reg [7:0] pay_mem [0:MAX_BYTES-1];

    always @(posedge clk) begin
        if (pay_we) pay_mem[pay_wa] <= byte_r;
        if (rd_en)  rd_data         <= pay_mem[rd_addr];
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n) begin
            if (start && busy)
                $fatal(1, "fast_codec: start while busy");
            if (code_v && nw > 6'd7)
                $fatal(1, "fast_codec: a code arrives with %0d bits waiting", nw);
            if (pay_we && {1'b0, pay_wa} >= 9'(MAX_BYTES))
                $fatal(1, "fast_codec: payload write at %0d", pay_wa);
        end
    end
    // synthesis translate_on

endmodule

`default_nettype wire
