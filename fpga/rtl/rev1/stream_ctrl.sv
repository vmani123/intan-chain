// ============================================================================
// stream_ctrl.sv -- the one place that holds policy.
// ----------------------------------------------------------------------------
// It decides when the link may send, which old bytes ring reader A sends again,
// when a card session runs on ring reader B, and it makes the TIME and STATUS
// records. It moves no record bytes of the ring: it only starts and stops the
// two readers. The brief is docs/rev1/briefs/M6B.md.
//
// OFFSETS WRAP
//   A stream offset is 32 bits. Offsets are never compared with "<": the
//   difference is registered and its top bit read. That is right only while the
//   two are less than 2^31 apart (63 minutes of stream), so every offset that is
//   kept and compared is dragged along with oldest_off ("ageing"). ack_off is
//   only reported.
//
// A STUCK READER
//   Reader A cannot stop while the link does not take the record it holds, and
//   its offset then stands still. Once oldest_off is 2^30 past it, the run is
//   stopped and marked stale: the range is aged as if the reader were idle, and
//   where the run ends is ignored. That one record may then be both sent and
//   counted as lost.
//
// ONE ENGINE FOR THE RANGE
//   Every write to the backfill range, the queued range and the ACK goes through
//   one engine that does one job in three clocks: pick, subtract, act. Events
//   can then never collide and no path holds more than one 32-bit subtract.
//
// THE ORDER OF A CARD SESSION
//   Open: sess_start, then reader B once sess_open is seen. Close: rdb_stop,
//   then sess_stop after rdb_done. Session lost: rdb_stop together with
//   sd_drain, because reader B finishes its record and the writer is gone.
//
// WIRING IN THE TOP
//   rec_mux sources            {st_*, tm_*, sens_*, emg_*}: TIME is 2, STATUS 3
//   ring_top.rda_follow        0
//   ring_top.rdb_follow        1
//   ring_top.rdb_to            0
//   ring_top.rdb_ready         sd_spi_writer.d_ready || sd_drain
//   sd_spi_writer.d_valid      rdb_valid && !sd_drain
//   sd_spi_writer.sess_s0_off, sess_unix_s    from here
//   sd_spi_writer.init_go, sector_load and enable come from the register block.
//
// There is no memory in this module.
// ============================================================================

`default_nettype none

module stream_ctrl #(
    parameter int CLK_HZ    = 96_000_000,  // ticks per second, for the wall clock; a multiple of 1000
    parameter int TAIL_CLKS = 192_000      // 2 ms: after streaming stops, the last records are still on their way to the ring
) (
    input  wire        clk,               // 96 MHz
    input  wire        rst_n,             // synchronous, active low

    // settings (levels, from the register block)
    input  wire        enable,            // streaming is on
    input  wire        clear,             // strobe: zero backfill_lost and the n_ counters, nothing else
    input  wire [31:0] tick,              // free-running time base
    input  wire [1:0]  link_src,          // link up comes from: 0 always up, 1 LINK message, 2 link pin, 3 as 0
    input  wire        link_pin_inv,      // 0: pin low = up; 1: pin high = up
    input  wire [1:0]  sd_mode,           // 0 off, 1 record everything, 2 spill, 3 as 0
    input  wire [31:0] spill_ticks,       // how long down (or up again) before a spill session opens (or closes)
    input  wire [31:0] status_period,     // ticks between STATUS records; 0 = never
    input  wire        rng_go,            // strobe: take rng_from, rng_to as if a RANGE message had come
    input  wire [31:0] rng_from,
    input  wire [31:0] rng_to,

    // levels, already synchronised
    input  wire        link_pin,          // sdio_d[2]
    input  wire        esp_ready,         // high = the ESP can take a transfer

    // messages, from backchan_rx (same names there unless noted)
    input  wire        ack_stb,
    input  wire [31:0] ack_msg_off,       // backchan_rx.ack_off
    input  wire        range_stb,
    input  wire [31:0] range_from,
    input  wire [31:0] range_to,          // not included
    input  wire        time_stb,
    input  wire [31:0] time_unix_s,
    input  wire [15:0] time_ms,           // not range-checked by the sender
    input  wire [31:0] time_tick,         // tick at which the message's first byte arrived
    input  wire        link_stb,
    input  wire [7:0]  link_state,        // 0 down, 1 up, others ignored

    // link_tx
    output reg         link_en,           // sending makes sense
    input  wire        live_drop,         // one clock: a live record was not taken
    input  wire [31:0] drop_off,          // its offset, valid with live_drop
    input  wire [10:0] drop_len,          // its length, valid with live_drop

    // ring_top, status
    input  wire        ring_tested,
    input  wire        ring_ready,
    input  wire [1:0]  ring_chips,
    input  wire        ring_half,
    input  wire [1:0]  ring_test_fail,
    input  wire [31:0] wr_done_off,       // end of the last record completely written
    input  wire [31:0] oldest_off,        // oldest offset worth starting a reader at

    // ring_top, reader A (backfill). rda_follow is tied to 0 outside
    output reg         rda_start,
    output reg  [31:0] rda_from,          // held from rda_start on
    output reg  [31:0] rda_to,
    output reg         rda_stop,
    input  wire        rda_done,
    input  wire [31:0] rda_cur,
    input  wire        rda_skip,
    input  wire [31:0] rda_skip_from,
    input  wire [31:0] rda_skip_to,

    // ring_top, reader B (card). rdb_follow is tied to 1, rdb_to to 0 outside
    output reg         rdb_start,
    output reg  [31:0] rdb_from,
    output reg         rdb_stop,
    input  wire        rdb_busy,
    input  wire        rdb_done,
    input  wire [31:0] rdb_cur,

    // sd_spi_writer
    input  wire        sd_enable,         // the same level that drives its enable
    input  wire        card_present,
    input  wire        sd_init_ok,        // its init_ok
    input  wire        sd_busy,           // its busy
    input  wire        sess_open,
    input  wire [7:0]  sd_err,            // its err_code
    output reg         sess_start,
    output reg         sess_stop,
    output reg  [31:0] sess_s0_off,       // held from sess_start on
    output reg  [31:0] sess_unix_s,       // held from sess_start on; 0 = time not known
    output reg         sd_drain,          // reader B's bytes are to be thrown away

    // counters of other modules, for STATUS only
    input  wire [31:0] live_drops,        // link_tx
    input  wire [31:0] ring_drops,        // ring_top
    input  wire [31:0] sd_sector,         // sd_spi_writer.next_sector
    input  wire [31:0] emg_overruns,      // emg_stage
    input  wire [31:0] emg_seq,           // rec_mux, for TIME

    // record source 2, TIME (DESIGN 4.2)
    output wire        tm_req,
    output wire [7:0]  tm_type,           // 4
    output wire [7:0]  tm_flags,          // 0
    output wire [15:0] tm_nch,            // 0
    output wire [31:0] tm_tcap,
    output wire [8:0]  tm_plen,           // 12
    input  wire        tm_gnt,
    output wire        tm_valid,
    input  wire        tm_ready,
    output wire [7:0]  tm_data,

    // record source 3, STATUS
    output wire        st_req,
    output wire [7:0]  st_type,           // 5
    output wire [7:0]  st_flags,          // 0
    output wire [15:0] st_nch,            // 0
    output wire [31:0] st_tcap,
    output wire [8:0]  st_plen,           // 32
    input  wire        st_gnt,
    output wire        st_valid,
    input  wire        st_ready,
    output wire [7:0]  st_data,

    // status, for the register block
    output reg  [31:0] ack_off,           // the last ACK accepted, as sent
    output reg  [31:0] bf_from,           // backfill range [bf_from, bf_to)
    output reg  [31:0] bf_to,
    output reg         bf_pending,        // the range is not empty
    output reg         q_pending,         // a RANGE is waiting
    output reg  [31:0] q_from,
    output reg  [31:0] q_to,
    output reg  [31:0] backfill_lost,     // bytes asked for or dropped that can no longer be sent; wraps
    output reg  [31:0] n_ranges,          // ranges taken: started by a drop or moved out of the queue
    output reg  [31:0] n_replaced,        // queued ranges overwritten by a newer one
    output reg  [31:0] n_clipped,         // ranges that were cut, each counted once
    output reg  [31:0] n_sess,            // card sessions opened
    output reg  [31:0] n_sess_err,        // card sessions that ended with sd_err not 0
    output reg  [31:0] n_ignored,         // messages not acted on
    output wire [31:0] state              // see the state word below
);

    generate
        if (CLK_HZ % 1000 != 0) begin : g_chk_khz
            $error("stream_ctrl: CLK_HZ must be a multiple of 1000");
        end
        if (CLK_HZ < 96_000) begin : g_chk_hz
            $error("stream_ctrl: CLK_HZ must be at least 96000");
        end
        if (TAIL_CLKS < 16) begin : g_chk_tail
            $error("stream_ctrl: TAIL_CLKS must be at least 16");
        end
    endgenerate

    // ------------------------------------------------------------- link state
    reg  link_msg;
    wire src_up = (link_src == 2'd1) ? link_msg
                : (link_src == 2'd2) ? (link_pin == link_pin_inv)
                :                      1'b1;
    wire down = !src_up || !esp_ready;

    reg        lk_down, lk_long;
    reg [31:0] lk_cnt;
    wire       down_long = lk_down && lk_long;
    wire       up_long   = !lk_down && lk_long;

    always @(posedge clk) begin
        if (!rst_n) begin
            link_msg <= 1'b1;
            link_en  <= 1'b0;
            lk_down  <= 1'b0;
            lk_long  <= 1'b0;
            lk_cnt   <= 32'd0;
        end else begin
            if (link_stb && link_state == 8'd1) link_msg <= 1'b1;
            if (link_stb && link_state == 8'd0) link_msg <= 1'b0;
            link_en <= enable && src_up;
            if (!enable) begin
                lk_down <= 1'b0;
                lk_long <= 1'b0;
                lk_cnt  <= 32'd0;
            end else if (down != lk_down) begin
                lk_down <= down;
                lk_long <= 1'b0;
                lk_cnt  <= 32'd0;
            end else if (lk_cnt >= spill_ticks) begin
                lk_long <= 1'b1;
            end else begin
                lk_cnt <= lk_cnt + 32'd1;
            end
        end
    end

    // ------------------------------------------------------- capture registers
    // A strobe stores its fields and sets a flag. The engine clears the flag
    // when it picks the job; a strobe in that clock sets it again.
    localparam [3:0] J_NONE = 4'd0,
                     J_DROP = 4'd1,
                     J_DONE = 4'd2,
                     J_ACK  = 4'd3,
                     J_PROM = 4'd4,
                     J_MSG  = 4'd5,
                     J_INJ  = 4'd6,
                     J_AGEB = 4'd7,
                     J_FOLL = 4'd8,
                     J_AGEQ = 4'd9,
                     J_AGEK = 4'd10,
                     J_STRT = 4'd11;

    localparam [1:0] E_PICK = 2'd0, E_SUB = 2'd1, E_ACT = 2'd2;

    localparam [2:0] A_IDLE = 3'd0,
                     A_GO   = 3'd1,
                     A_SET  = 3'd2,
                     A_RUN  = 3'd3,
                     A_STOP = 3'd4,
                     A_DONE = 3'd5;

    reg [2:0]  a_state;
    reg [1:0]  e_step;
    reg [1:0]  turn;
    reg        a_stale;                  // this run's rda_cur is too old to compare
    reg [31:0] d_old;                    // oldest_off - rda_cur

    reg        drp_f, ack_f, msg_f, inj_f;
    reg [31:0] drp_off, ack_p, msg_from, msg_to, inj_from, inj_to;
    reg [10:0] drp_len;

    // ---- the job chosen in E_PICK ----
    reg [3:0] pick;
    always @* begin
        if      (drp_f)                                        pick = J_DROP;
        else if (a_state == A_DONE)                            pick = J_DONE;
        else if (ack_f)                                        pick = J_ACK;
        else if (q_pending && !bf_pending && a_state == A_IDLE) pick = J_PROM;
        else if (msg_f)                                        pick = J_MSG;
        else if (inj_f)                                        pick = J_INJ;
        else begin
            case (turn)
                2'd0: pick = (bf_pending && (a_state == A_IDLE
                                             || (a_state == A_STOP && a_stale))) ? J_AGEB
                           : (bf_pending && (a_state == A_RUN || a_state == A_STOP)) ? J_FOLL
                           : J_NONE;
                2'd1: pick = q_pending ? J_AGEQ : J_NONE;
                2'd2: pick = J_AGEK;
                default: pick = (bf_pending && a_state == A_IDLE) ? J_STRT : J_NONE;
            endcase
        end
    end
    wire is_event = drp_f || a_state == A_DONE || ack_f
                 || (q_pending && !bf_pending && a_state == A_IDLE) || msg_f || inj_f;
    wire picking  = (e_step == E_PICK);
    wire a_stuck  = (d_old[31:30] == 2'b01);    // oldest_off 2^30 or more past rda_cur

    // A new flag bit per kind of strobe.
    always @(posedge clk) begin
        if (!rst_n) begin
            drp_f    <= 1'b0;
            ack_f    <= 1'b0;
            msg_f    <= 1'b0;
            inj_f    <= 1'b0;
            drp_off  <= 32'd0;
            drp_len  <= 11'd0;
            ack_p    <= 32'd0;
            msg_from <= 32'd0;
            msg_to   <= 32'd0;
            inj_from <= 32'd0;
            inj_to   <= 32'd0;
        end else begin
            if (picking && pick == J_DROP) drp_f <= 1'b0;
            if (picking && pick == J_ACK)  ack_f <= 1'b0;
            if (picking && pick == J_MSG)  msg_f <= 1'b0;
            if (picking && pick == J_INJ)  inj_f <= 1'b0;
            if (live_drop) begin
                drp_f   <= 1'b1;
                drp_off <= drop_off;
                drp_len <= drop_len;
            end
            if (ack_stb) begin
                ack_f <= 1'b1;
                ack_p <= ack_msg_off;
            end
            if (range_stb) begin
                msg_f    <= 1'b1;
                msg_from <= range_from;
                msg_to   <= range_to;
            end
            if (rng_go) begin
                inj_f    <= 1'b1;
                inj_from <= rng_from;
                inj_to   <= rng_to;
            end
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n) begin
            if (live_drop && drp_f && !(picking && pick == J_DROP))
                $fatal(1, "stream_ctrl: a drop was not taken before the next");
            if (ack_stb && ack_f && !(picking && pick == J_ACK))
                $fatal(1, "stream_ctrl: an ACK was not taken before the next");
            if (range_stb && msg_f && !(picking && pick == J_MSG))
                $fatal(1, "stream_ctrl: a RANGE was not taken before the next");
            if (rng_go && inj_f && !(picking && pick == J_INJ))
                $fatal(1, "stream_ctrl: an injected range was not taken before the next");
        end
    end
    // synthesis translate_on

    // ------------------------------------------------------------- the engine
    reg [3:0]  job;
    reg [31:0] p, x_from, x_to, wd_q;
    reg [31:0] ack_eff;
    reg [31:0] d_from, d_to, d_len, d_ack, d_wd, d_x, d_ov;
    reg        bf_cut, q_cut;
    reg        cut_v, ign_eng;
    reg [31:0] cut_amt;

    wire on_q = (job == J_PROM) || (job == J_AGEQ);
    wire [31:0] r_from = on_q ? q_from : bf_from;
    wire [31:0] r_to   = on_q ? q_to   : bf_to;

    wire from_ahead = !d_from[31] && d_from != 32'd0;
    wire to_ahead   = !d_to[31]   && d_to   != 32'd0;
    wire to_at      = !d_to[31];
    wire to_behind  = d_to[31];
    wire ack_ahead  = !d_ack[31]  && d_ack  != 32'd0;
    wire wd_ahead   = !d_wd[31]   && d_wd   != 32'd0;
    wire x_ahead    = !d_x[31]    && d_x    != 32'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            e_step     <= E_PICK;
            turn       <= 2'd0;
            job        <= J_NONE;
            p          <= 32'd0;
            x_from     <= 32'd0;
            x_to       <= 32'd0;
            wd_q       <= 32'd0;
            d_from     <= 32'd0;
            d_to       <= 32'd0;
            d_len      <= 32'd0;
            d_ack      <= 32'd0;
            d_wd       <= 32'd0;
            d_x        <= 32'd0;
            d_ov       <= 32'd0;
            d_old      <= 32'd0;
            a_stale    <= 1'b0;
            ack_eff    <= 32'd0;
            ack_off    <= 32'd0;
            bf_from    <= 32'd0;
            bf_to      <= 32'd0;
            bf_pending <= 1'b0;
            q_pending  <= 1'b0;
            q_from     <= 32'd0;
            q_to       <= 32'd0;
            bf_cut     <= 1'b0;
            q_cut      <= 1'b0;
            cut_v      <= 1'b0;
            cut_amt    <= 32'd0;
            ign_eng    <= 1'b0;
            n_ranges   <= 32'd0;
            n_replaced <= 32'd0;
            n_clipped  <= 32'd0;
            a_state    <= A_IDLE;
            rda_start  <= 1'b0;
            rda_from   <= 32'd0;
            rda_to     <= 32'd0;
            rda_stop   <= 1'b0;
        end else begin
            rda_start <= 1'b0;
            rda_stop  <= 1'b0;
            cut_v     <= 1'b0;
            ign_eng   <= 1'b0;
            d_ov      <= bf_from - rda_cur;
            d_old     <= oldest_off - rda_cur;

            // ---- reader A ----------------------------------------------------
            case (a_state)
                A_GO:  a_state <= A_SET;
                A_SET: a_state <= A_RUN;
                A_RUN: if (rda_done) begin
                    a_state <= A_DONE;
                end else if (!link_en || !bf_pending || (!d_ov[31] && d_ov != 32'd0) || a_stuck) begin
                    rda_stop <= 1'b1;
                    a_state  <= A_STOP;
                end
                A_STOP: if (rda_done) a_state <= A_DONE;
                default: ;                         // A_IDLE and A_DONE: the engine
            endcase
            // also when the run was already stopping for another reason
            if ((a_state == A_RUN || a_state == A_STOP) && a_stuck) a_stale <= 1'b1;

            // ---- the engine --------------------------------------------------
            case (e_step)
                E_PICK: begin
                    job    <= pick;
                    wd_q   <= wr_done_off;
                    x_from <= 32'd0;
                    x_to   <= 32'd0;
                    case (pick)
                        J_DROP: begin
                            p      <= drp_off + 32'(drp_len);
                            x_from <= drp_off;
                            x_to   <= drp_off + 32'(drp_len);
                        end
                        J_DONE, J_FOLL: p <= rda_cur;
                        J_ACK:          p <= ack_p;
                        J_PROM, J_STRT: p <= wr_done_off;
                        J_MSG: begin
                            x_from <= msg_from;
                            x_to   <= msg_to;
                        end
                        J_INJ: begin
                            x_from <= inj_from;
                            x_to   <= inj_to;
                        end
                        default: p <= oldest_off;
                    endcase
                    if (!is_event) turn <= turn + 2'd1;
                    e_step <= E_SUB;
                end

                E_SUB: begin
                    d_from <= p - r_from;
                    d_to   <= p - r_to;
                    d_len  <= r_to - r_from;
                    d_ack  <= p - ack_eff;
                    d_wd   <= p - wd_q;
                    d_x    <= x_to - x_from;
                    e_step <= E_ACT;
                end

                default: begin                     // E_ACT
                    e_step <= E_PICK;
                    case (job)
                        J_DROP: if (!ring_ready) begin
                            cut_v   <= 1'b1;
                            cut_amt <= d_x;
                        end else if (!bf_pending) begin
                            bf_from    <= x_from;
                            bf_to      <= x_to;
                            bf_pending <= 1'b1;
                            bf_cut     <= 1'b0;
                            n_ranges   <= n_ranges + 32'd1;
                        end else if (to_ahead) begin
                            bf_to <= p;
                        end

                        J_DONE: begin
                            a_state <= A_IDLE;
                            if (bf_pending && !a_stale) begin
                                if (to_at) begin
                                    bf_from    <= bf_to;
                                    bf_pending <= 1'b0;
                                end else if (from_ahead) begin
                                    bf_from <= p;
                                end
                            end
                        end

                        J_ACK: if (!ring_ready) begin
                            ack_off <= p;
                        end else if (wd_ahead) begin
                            ign_eng <= 1'b1;
                        end else begin
                            ack_off <= p;
                            if (ack_ahead) ack_eff <= p;
                            if (bf_pending && from_ahead) begin
                                if (to_at) begin
                                    bf_from    <= bf_to;
                                    bf_pending <= 1'b0;
                                end else begin
                                    bf_from <= p;
                                end
                            end
                        end

                        J_PROM: begin
                            q_pending <= 1'b0;
                            bf_cut    <= q_cut;
                            if (to_behind && !q_cut) begin
                                n_clipped <= n_clipped + 32'd1;
                                bf_cut    <= 1'b1;
                            end
                            if (!(to_behind && !from_ahead)) begin
                                bf_from    <= q_from;
                                bf_to      <= to_behind ? p : q_to;
                                bf_pending <= 1'b1;
                                n_ranges   <= n_ranges + 32'd1;
                                // age the new range before it can be started
                                turn       <= 2'd0;
                            end
                        end

                        J_MSG, J_INJ: if (!x_ahead) begin
                            ign_eng <= 1'b1;
                        end else begin
                            q_from    <= x_from;
                            q_to      <= x_to;
                            q_pending <= 1'b1;
                            q_cut     <= 1'b0;
                            if (q_pending) n_replaced <= n_replaced + 32'd1;
                        end

                        J_AGEB: if (from_ahead) begin
                            cut_v <= 1'b1;
                            if (!bf_cut) n_clipped <= n_clipped + 32'd1;
                            bf_cut <= 1'b1;
                            if (to_at) begin
                                cut_amt    <= d_len;
                                bf_from    <= bf_to;
                                bf_pending <= 1'b0;
                            end else begin
                                cut_amt <= d_from;
                                bf_from <= p;
                            end
                        end

                        J_AGEQ: if (from_ahead) begin
                            cut_v <= 1'b1;
                            if (!q_cut) n_clipped <= n_clipped + 32'd1;
                            q_cut <= 1'b1;
                            if (to_at) begin
                                cut_amt   <= d_len;
                                q_pending <= 1'b0;
                            end else begin
                                cut_amt <= d_from;
                                q_from  <= p;
                            end
                        end

                        J_FOLL: if (from_ahead && to_behind) bf_from <= p;

                        J_AGEK: if (ack_ahead) ack_eff <= p;

                        J_STRT: if (link_en && ring_ready && from_ahead) begin
                            rda_start <= 1'b1;
                            rda_from  <= bf_from;
                            rda_to    <= to_behind ? p : bf_to;
                            a_state   <= A_GO;
                            a_stale   <= 1'b0;
                        end

                        default: ;
                    endcase
                end
            endcase

            if (clear) begin
                cut_v      <= 1'b0;
                n_ranges   <= 32'd0;
                n_replaced <= 32'd0;
                n_clipped  <= 32'd0;
            end
        end
    end

    // ------------------------------------------------------------ lost bytes
    // Two accumulators that never share a clock, and their registered sum.
    reg        skp_v;
    reg [31:0] skp_amt, lost_skip, lost_cut;

    always @(posedge clk) begin
        if (!rst_n) begin
            skp_v         <= 1'b0;
            skp_amt       <= 32'd0;
            lost_skip     <= 32'd0;
            lost_cut      <= 32'd0;
            backfill_lost <= 32'd0;
        end else begin
            skp_v   <= rda_skip;
            skp_amt <= rda_skip_to - rda_skip_from;
            if (skp_v) lost_skip <= lost_skip + skp_amt;
            if (cut_v) lost_cut  <= lost_cut + cut_amt;
            backfill_lost <= lost_skip + lost_cut;
            if (clear) begin
                skp_v         <= 1'b0;
                lost_skip     <= 32'd0;
                lost_cut      <= 32'd0;
                backfill_lost <= 32'd0;
            end
        end
    end

    // ------------------------------------------------------------ wall clock
    localparam int          MS     = CLK_HZ / 1000;
    localparam logic [16:0] MS_W   = 17'(MS);
    localparam logic [31:0] SECOND = 32'(CLK_HZ);

    reg [31:0] sec, ref_tick, age_q;
    reg        time_known, age_ok;
    reg        w1, w2;                     // the message's second and third clock
    reg [31:0] w_unix, w_tick;
    reg [9:0]  w_ms;
    reg [26:0] w_prod;

    wire [31:0] unix_now = time_known ? sec : 32'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            sec        <= 32'd0;
            ref_tick   <= 32'd0;
            age_q      <= 32'd0;
            time_known <= 1'b0;
            age_ok     <= 1'b0;
            w1         <= 1'b0;
            w2         <= 1'b0;
            w_unix     <= 32'd0;
            w_tick     <= 32'd0;
            w_ms       <= 10'd0;
            w_prod     <= 27'd0;
        end else begin
            w1     <= time_stb;
            w2     <= w1;
            age_q  <= tick - ref_tick;
            age_ok <= 1'b1;
            if (time_stb) begin
                w_unix <= time_unix_s;
                w_tick <= time_tick;
                w_ms   <= (time_ms > 16'd999) ? 10'd999 : time_ms[9:0];
            end
            if (w1) w_prod <= w_ms * MS_W;   // 10 x 17 bits, in 27
            if (w2) begin
                sec        <= w_unix;
                ref_tick   <= w_tick - 32'(w_prod);
                time_known <= 1'b1;
                age_ok     <= 1'b0;        // age_q is from the old ref_tick
            end else if (time_known && age_ok && age_q >= SECOND) begin
                sec      <= sec + 32'd1;
                ref_tick <= ref_tick + SECOND;
                age_ok   <= 1'b0;
            end
        end
    end

    // ---------------------------------------------------------- card sessions
    localparam [2:0] C_OFF   = 3'd0,
                     C_OPEN  = 3'd1,
                     C_REC   = 3'd2,
                     C_TAIL  = 3'd3,
                     C_STOP  = 3'd4,
                     C_CLOSE = 3'd5,
                     C_DRAIN = 3'd6;

    reg [2:0]  c_state;
    reg [1:0]  c_mode;
    reg [31:0] c_cnt;                      // wait for sess_open; the tail
    reg        tail_end;                   // end_off has been taken
    reg        tail_cmp;                   // d_tail is that of end_off
    reg [31:0] end_off, d_tail;

    wire card_ok = sd_enable && card_present && sd_init_ok && sd_err == 8'd0
                   && !sd_busy && !sess_open;
    wire want1 = enable && sd_mode == 2'd1;
    wire want2 = enable && sd_mode == 2'd2 && down_long;
    wire err_count = !sess_open && sd_err != 8'd0;
    // in the tail only a change of mode ends it early
    wire mode_left = sd_mode != c_mode
                  || (c_state == C_REC && c_mode == 2'd2 && up_long);

    always @(posedge clk) begin
        if (!rst_n) begin
            c_state     <= C_OFF;
            c_mode      <= 2'd0;
            c_cnt       <= 32'd0;
            tail_end    <= 1'b0;
            tail_cmp    <= 1'b0;
            end_off     <= 32'd0;
            d_tail      <= 32'd0;
            sess_start  <= 1'b0;
            sess_stop   <= 1'b0;
            sess_s0_off <= 32'd0;
            sess_unix_s <= 32'd0;
            sd_drain    <= 1'b0;
            rdb_start   <= 1'b0;
            rdb_from    <= 32'd0;
            rdb_stop    <= 1'b0;
            n_sess      <= 32'd0;
            n_sess_err  <= 32'd0;
        end else begin
            sess_start <= 1'b0;
            sess_stop  <= 1'b0;
            rdb_start  <= 1'b0;
            rdb_stop   <= 1'b0;
            d_tail     <= rdb_cur - end_off;
            tail_cmp   <= tail_end;

            case (c_state)
                C_OFF: if ((want1 || want2) && card_ok && ring_ready && !rdb_busy) begin
                    c_mode      <= want1 ? 2'd1 : 2'd2;
                    sess_s0_off <= want1 ? wr_done_off : ack_eff;
                    sess_unix_s <= unix_now;
                    sess_start  <= 1'b1;
                    c_cnt       <= 32'd0;
                    c_state     <= C_OPEN;
                end

                C_OPEN: if (sess_open) begin
                    rdb_start <= 1'b1;
                    rdb_from  <= sess_s0_off;
                    n_sess    <= n_sess + 32'd1;
                    c_state   <= C_REC;
                end else if (c_cnt == 32'd7) begin
                    c_state <= C_OFF;       // the writer did not take sess_start
                end else begin
                    c_cnt <= c_cnt + 32'd1;
                end

                C_REC, C_TAIL: if (!sess_open) begin
                    rdb_stop <= 1'b1;
                    sd_drain <= 1'b1;
                    if (err_count) n_sess_err <= n_sess_err + 32'd1;
                    c_state  <= C_DRAIN;
                end else if (mode_left) begin
                    rdb_stop <= 1'b1;
                    c_state  <= C_STOP;
                end else if (c_state == C_REC) begin
                    if (!enable) begin
                        c_cnt    <= 32'd0;
                        tail_end <= 1'b0;
                        tail_cmp <= 1'b0;
                        c_state  <= C_TAIL;
                    end
                end else if (!tail_end) begin
                    if (c_cnt >= 32'(TAIL_CLKS) - 32'd1) begin
                        end_off  <= wr_done_off;
                        tail_end <= 1'b1;
                    end else begin
                        c_cnt <= c_cnt + 32'd1;
                    end
                end else if (tail_cmp && !d_tail[31]) begin
                    rdb_stop <= 1'b1;
                    c_state  <= C_STOP;
                end

                C_STOP: if (!sess_open) begin
                    if (err_count) n_sess_err <= n_sess_err + 32'd1;
                    if (rdb_done) begin
                        c_state <= C_OFF;
                    end else begin
                        sd_drain <= 1'b1;
                        c_state  <= C_DRAIN;
                    end
                end else if (rdb_done) begin
                    sess_stop <= 1'b1;
                    c_state   <= C_CLOSE;
                end

                C_CLOSE: if (!sess_open) begin
                    if (err_count) n_sess_err <= n_sess_err + 32'd1;
                    c_state <= C_OFF;
                end

                C_DRAIN: if (rdb_done) begin
                    sd_drain <= 1'b0;
                    c_state  <= C_OFF;
                end

                default: c_state <= C_OFF;
            endcase

            if (clear) begin
                n_sess     <= 32'd0;
                n_sess_err <= 32'd0;
            end
        end
    end

    // ------------------------------------------------- messages not acted on
    wire ign_link = link_stb && link_state > 8'd1;
    wire tm_busy, st_busy;
    wire ign_time = time_stb && enable && tm_busy;

    always @(posedge clk) begin
        if (!rst_n)                               n_ignored <= 32'd0;
        else if (clear)                           n_ignored <= 32'd0;
        else if (ign_eng || ign_link || ign_time) n_ignored <= n_ignored + 32'd1;
    end

    // ------------------------------------------------------------ state word
    assign state = {sd_err,                       // 31:24
                    time_known,                   // 23
                    down_long,                    // 22
                    sess_open,                    // 21
                    sd_init_ok,                   // 20
                    card_present,                 // 19
                    c_state,                      // 18:16
                    sd_mode,                      // 15:14
                    ring_test_fail,               // 13:12
                    ring_tested,                  // 11
                    ring_half,                    // 10
                    ring_chips,                   // 9:8
                    ring_ready,                   // 7
                    q_pending,                    // 6
                    (a_state != A_IDLE),          // 5
                    bf_pending,                   // 4
                    enable,                       // 3
                    src_up,                       // 2
                    esp_ready,                    // 1
                    link_en};                     // 0

    // --------------------------------------------------------- TIME and STATUS
    wire tm_load = time_stb && enable && !tm_busy;

    reg [31:0] st_cnt;
    wire       st_due  = enable && status_period != 32'd0 && st_cnt >= status_period - 32'd1;
    wire       st_load = st_due && !st_busy;

    always @(posedge clk) begin
        if (!rst_n)                                  st_cnt <= 32'd0;
        else if (!enable || status_period == 32'd0)  st_cnt <= 32'd0;
        else if (st_due)                             st_cnt <= 32'd0;
        else                                         st_cnt <= st_cnt + 32'd1;
    end

    assign tm_type  = 8'd4;
    assign tm_flags = 8'd0;
    assign tm_nch   = 16'd0;
    assign tm_plen  = 9'd12;
    assign st_type  = 8'd5;
    assign st_flags = 8'd0;
    assign st_nch   = 16'd0;
    assign st_plen  = 9'd32;

    stream_ctrl_src #(.BYTES(12)) u_time (
        .clk(clk), .rst_n(rst_n), .load(tm_load),
        .data({emg_seq, 16'd0, time_ms, time_unix_s}), .tcap(time_tick),
        .busy(tm_busy), .s_req(tm_req), .s_tcap(tm_tcap), .s_gnt(tm_gnt),
        .s_valid(tm_valid), .s_ready(tm_ready), .s_data(tm_data));

    stream_ctrl_src #(.BYTES(32)) u_status (
        .clk(clk), .rst_n(rst_n), .load(st_load),
        .data({emg_overruns, state, sd_sector, backfill_lost,
               ring_drops, live_drops, oldest_off, ack_off}),
        .tcap(tick),
        .busy(st_busy), .s_req(st_req), .s_tcap(st_tcap), .s_gnt(st_gnt),
        .s_valid(st_valid), .s_ready(st_ready), .s_data(st_data));

endmodule

// ----------------------------------------------------------------------------
// stream_ctrl_src -- one record source of fixed length (DESIGN 4.2).
// ----------------------------------------------------------------------------
// The whole payload is taken into flip-flops at load, so it is complete before
// s_req rises. A request is never withdrawn before its grant.
// ----------------------------------------------------------------------------
module stream_ctrl_src #(
    parameter int BYTES = 12
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               load,       // strobe; ignored while busy
    input  wire [8*BYTES-1:0] data,       // byte 0 at [7:0]; taken with load
    input  wire [31:0]        tcap,       // taken with load
    output wire               busy,       // s_req or bytes left
    output reg                s_req,
    output reg  [31:0]        s_tcap,
    input  wire               s_gnt,
    output reg                s_valid,
    input  wire               s_ready,
    output wire [7:0]         s_data      // low byte of a shift register
);

    localparam int CW = $clog2(BYTES + 1);

    reg [8*BYTES-1:0] sh;
    reg [CW-1:0]      left;

    assign busy   = s_req || s_valid;
    assign s_data = sh[7:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            s_req   <= 1'b0;
            s_valid <= 1'b0;
            s_tcap  <= 32'd0;
            sh      <= '0;
            left    <= '0;
        end else begin
            if (s_gnt) s_req <= 1'b0;
            if (s_valid && s_ready) begin
                sh   <= sh >> 8;
                left <= left - 1'b1;
                if (left == CW'(1)) s_valid <= 1'b0;
            end
            if (load && !busy) begin
                s_req   <= 1'b1;
                s_valid <= 1'b1;
                s_tcap  <= tcap;
                sh      <= data;
                left    <= CW'(BYTES);
            end
        end
    end

endmodule

`default_nettype wire
