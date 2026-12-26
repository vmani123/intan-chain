// ============================================================================
// sens_reader.sv -- the IMU and the magnetometer: set-up, sampling, records.
// ----------------------------------------------------------------------------
// DESIGN.md section 5.6. The module is a small script player, not chip-specific
// logic: every register number and value is in sens_script.svh, and the bus
// itself is sens_spi.sv (mode 3, with the data-line rules that keep the shared
// lines from looking like I2C; see its header).
//
// THREE PARTS THAT RUN SIDE BY SIDE:
//
//   TRIGGERS   per device: an interrupt edge, a period timer or the watchdog
//              marks the device "pending" and stores the tick.
//   BUS        one sequencer owns the bus. It plays the set-up lists after
//              init_go, then serves sample reads (IMU first), the after-read
//              writes, and the host's pass-through access.
//   RECORDS    offers each finished reading to rec_mux (DESIGN.md 4.2). It does
//              not use the bus, so one record can wait while the other device
//              is read.
//
// A DEVICE HOLDS ONE READING AT A TIME. From the trigger until rec_mux has taken
// the last byte, a further trigger of the same device is dropped and counted in
// `overruns`; the older reading is kept. This needs no second buffer and cannot
// mix two readings.
//
// THE CLEAR THAT MUST NOT BE LOST. The magnetometer's interrupt stays high until
// it is written clear, and a line that stays high makes no further edge. So
// whenever an edge is dropped, and whenever triggering by interrupt starts (end
// of set-up, device enabled, period set back to 0), the device's after-read list
// is sent on its own. For the IMU that list is empty.
//
// PIN 9 of the IMU is an output of the IMU until the set-up list changes that,
// so imu_sync_oe is low after reset and after every init_go, and rises only
// when the list says so. A pass-through write that resets the IMU or writes
// bank 1 register 7B behind the list's back is the host's responsibility.
//
// TWO RULES FOR THE HOST. (1) A pass-through write to the IMU's bank register
// (76h) moves the sample burst to the wrong bank until 76h is written back to 0,
// so the host must do both. (2) imu_clkin_en must not change without a new
// init_go: the pin follows it at once, but the chip's pin and clock settings
// are only made by the set-up list.
//
// t_cap LATENCY. In interrupt mode t_cap is the value of `tick` in the clock in
// which the second synchroniser flip-flop first shows the line high: two clocks
// after the module input changes, three after the pin when the board top has
// one flip-flop on the pad. In period and watchdog mode it is the tick at which
// the timer ran out.
//
// PASS-THROUGH is served after samples, but not for ever: once two sample reads
// have gone ahead of it, it goes next.
// ============================================================================

`default_nettype none

module sens_reader #(
    parameter int CLK_HZ   = 96_000_000,
    parameter int SCLK_DIV = 48,           // bus clock = clk / (2*DIV): 1 MHz
    parameter int US_DIV   = CLK_HZ / 1_000_000,  // clocks per microsecond of a script wait
    parameter int MOSI_DLY = 4             // clocks from a falling bus edge to a MOSI change
) (
    input  wire        clk,
    input  wire        rst_n,
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,           // asynchronous
    input  wire        mag_int,            // asynchronous
    output reg         imu_sync_o,         // the IMU's pin 9: low, or a 32 kHz clock (imu_clkin_en)
    output reg         imu_sync_oe,        // low until the set-up list has made pin 9 an input of the chip
    input  wire        imu_en,
    input  wire        mag_en,
    input  wire        imu_clkin_en,       // 1: 32 kHz on pin 9 and the external-clock set-up entries
    input  wire        init_go,            // strobe: run the set-up list for the enabled devices
    input  wire [31:0] imu_period,         // ticks between reads; 0 = read on the interrupt line
    input  wire [31:0] mag_period,
    input  wire [31:0] wd_ticks,           // interrupt mode: read anyway after this long with no edge; 0 = off
    input  wire [31:0] tick,
    input  wire        pt_go,              // host pass-through: one register access
    input  wire        pt_dev,             // 0 IMU, 1 magnetometer
    input  wire        pt_read,
    input  wire [7:0]  pt_reg,
    input  wire [7:0]  pt_wdata,
    output reg         pt_busy,
    output reg  [7:0]  pt_rdata,
    output reg         s_req,              // record source, section 4.2 (source 1)
    output wire [7:0]  s_type,             // 3
    output wire [7:0]  s_flags,            // 0
    output reg  [15:0] s_nch,              // device: 0 IMU, 1 magnetometer
    output reg  [31:0] s_tcap,
    output reg  [8:0]  s_plen,
    input  wire        s_gnt,
    output reg         s_valid,
    input  wire        s_ready,
    output wire [7:0]  s_data,
    output reg  [7:0]  imu_id,             // identity bytes read during set-up
    output reg  [7:0]  mag_id,
    output reg         imu_id_ok,          // the identity byte was the expected one
    output reg         mag_id_ok,
    output reg         init_done,
    output reg  [31:0] imu_count,
    output reg  [31:0] mag_count,
    output reg  [31:0] overruns,           // a reading was ready while the last was still waiting
    output reg  [31:0] timeouts            // reads started by the watchdog, not by an interrupt
);

`include "sens_script.svh"

    // ---- bus engine -------------------------------------------------------
    reg        x_go, x_dev;
    reg  [3:0] x_n;
    reg  [7:0] x_b0, x_b1;
    wire       x_rx_valid, x_done;
    wire [3:0] x_rx_idx;
    wire [7:0] x_rx_byte;

    sens_spi #(.SCLK_DIV(SCLK_DIV), .MOSI_DLY(MOSI_DLY)) u_spi (
        .clk(clk), .rst_n(rst_n),
        .go(x_go), .dev(x_dev), .nbytes(x_n), .b0(x_b0), .b1(x_b1),
        .rx_valid(x_rx_valid), .rx_idx(x_rx_idx), .rx_byte(x_rx_byte), .done(x_done),
        .sclk(sens_sclk), .mosi(sens_mosi), .imu_cs_n(imu_cs_n), .mag_cs_n(mag_cs_n),
        .imu_miso(imu_miso), .mag_miso(mag_miso)
    );

    // ---- pin 9: 32 kHz for the IMU ----------------------------------------
    localparam int SYNC_HALF = CLK_HZ / 32_000 / 2;          // 1500 at 96 MHz
    localparam int SYNC_W    = $clog2(SYNC_HALF);

    reg [SYNC_W-1:0] sync_cnt;

    // The clock (or the low level) runs all the time; whether it reaches the pin
    // is imu_sync_oe, which the sequencer below sets from the script.

    always @(posedge clk) begin
        if (!rst_n || !imu_clkin_en) begin
            sync_cnt   <= '0;
            imu_sync_o <= 1'b0;
        end else if (sync_cnt == SYNC_W'(SYNC_HALF - 1)) begin
            sync_cnt   <= '0;
            imu_sync_o <= !imu_sync_o;
        end else begin
            sync_cnt <= sync_cnt + 1'b1;
        end
    end

    // ---- interrupt lines ----------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg imu_int_meta, imu_int_sync;
    (* ASYNC_REG = "TRUE" *) reg mag_int_meta, mag_int_sync;
    reg imu_int_prev, mag_int_prev;

    always @(posedge clk) begin
        if (!rst_n) begin
            imu_int_meta <= 1'b0; imu_int_sync <= 1'b0; imu_int_prev <= 1'b0;
            mag_int_meta <= 1'b0; mag_int_sync <= 1'b0; mag_int_prev <= 1'b0;
        end else begin
            imu_int_meta <= imu_int1; imu_int_sync <= imu_int_meta; imu_int_prev <= imu_int_sync;
            mag_int_meta <= mag_int;  mag_int_sync <= mag_int_meta; mag_int_prev <= mag_int_sync;
        end
    end

    // ---- triggers, one set per device ---------------------------------------
    // Bit 0 of every pair is the IMU, bit 1 the magnetometer.
    wire [1:0] rise = {mag_int_sync & ~mag_int_prev, imu_int_sync & ~imu_int_prev};
    wire [1:0] en   = {mag_en, imu_en};

    reg  [1:0] per_mode;                    // the period register is not zero
    reg        wd_on;                       // wd_ticks is not zero
    reg  [31:0] per_cnt0, per_cnt1;         // count down to the next timed read
    reg  [31:0] wd_cnt0, wd_cnt1;           // count down to the watchdog
    // "The counter is at 1 (or 0)", kept in a flip-flop beside each counter so
    // that no 32-bit comparison sits in front of the trigger logic.
    reg  [1:0]  per_end, wd_end;

    // The same flag for the value the counter will have after one decrement.
    function automatic last_next(input [31:0] c);
        last_next = (c[31:2] == 30'd0) && (c[1:0] != 2'b11);       // c <= 2
    endfunction

    reg  [1:0] pend;                        // triggered, not yet read
    reg  [1:0] busy;                        // being read
    reg  [1:0] ready;                       // read, not yet completely taken
    reg  [31:0] tcap0, tcap1;

    wire [1:0] full       = pend | busy | ready;
    wire [1:0] active_int = {2{init_done}} & en & ~per_mode;
    wire [1:0] active_per = {2{init_done}} & en &  per_mode;
    wire [1:0] edge_t = active_int & rise;
    wire [1:0] per_t  = active_per & per_end;
    // The watchdog waits while the device still holds a reading, so that
    // `timeouts` counts reads it really starts.
    wire [1:0] wd_t   = active_int & {2{wd_on}} & wd_end & ~full & ~rise;
    wire [1:0] trig   = edge_t | per_t | wd_t;

    reg  [1:0] act_int_q;                   // to see triggering by interrupt start
    reg  [1:0] drop_q, wd_q;                // counted one clock later

    always @(posedge clk) begin
        if (!rst_n) begin
            per_mode <= 2'b00;
            wd_on    <= 1'b0;
            per_cnt0 <= 32'd0; per_cnt1 <= 32'd0;
            wd_cnt0  <= 32'd0; wd_cnt1  <= 32'd0;
            per_end  <= 2'b00; wd_end   <= 2'b00;
            drop_q   <= 2'b00; wd_q     <= 2'b00;
            act_int_q <= 2'b00;
            overruns <= 32'd0;
            timeouts <= 32'd0;
        end else begin
            per_mode <= {mag_period != 32'd0, imu_period != 32'd0};
            wd_on    <= (wd_ticks != 32'd0);

            if (!active_per[0] || per_end[0]) begin
                per_cnt0 <= imu_period;            per_end[0] <= (imu_period[31:1] == 31'd0);
            end else begin
                per_cnt0 <= per_cnt0 - 32'd1;      per_end[0] <= last_next(per_cnt0);
            end
            if (!active_per[1] || per_end[1]) begin
                per_cnt1 <= mag_period;            per_end[1] <= (mag_period[31:1] == 31'd0);
            end else begin
                per_cnt1 <= per_cnt1 - 32'd1;      per_end[1] <= last_next(per_cnt1);
            end

            if (!active_int[0] || !wd_on || trig[0]) begin
                wd_cnt0 <= wd_ticks;               wd_end[0] <= (wd_ticks[31:1] == 31'd0);
            end else if (!wd_end[0]) begin
                wd_cnt0 <= wd_cnt0 - 32'd1;        wd_end[0] <= last_next(wd_cnt0);
            end
            if (!active_int[1] || !wd_on || trig[1]) begin
                wd_cnt1 <= wd_ticks;               wd_end[1] <= (wd_ticks[31:1] == 31'd0);
            end else if (!wd_end[1]) begin
                wd_cnt1 <= wd_cnt1 - 32'd1;        wd_end[1] <= last_next(wd_cnt1);
            end

            act_int_q <= active_int;
            drop_q    <= trig & full;
            wd_q      <= wd_t;
            overruns  <= overruns + {30'd0, {1'b0, drop_q[0]} + {1'b0, drop_q[1]}};
            timeouts  <= timeouts + {30'd0, {1'b0, wd_q[0]} + {1'b0, wd_q[1]}};
        end
    end

    // ---- the bus sequencer --------------------------------------------------
    localparam [2:0] M_IDLE = 3'd0, M_FETCH = 3'd1, M_EXEC = 3'd2, M_WAIT = 3'd3,
                     M_XFER = 3'd4, M_SMP   = 3'd5, M_PT   = 3'd6;
    localparam int US_W = (US_DIV > 1) ? $clog2(US_DIV) : 1;

    reg [2:0]  state;
    reg [5:0]  pc;
    reg [29:0] entry;
    reg        in_init;                     // playing a set-up list, not an after-read list
    reg [1:0]  list_n;                      // 0 prologue, 1 IMU set-up, 2 magnetometer set-up
    reg        cur_dev;
    reg        make_ready;                  // the after-read list follows a sample read
    reg        init_req;
    reg        run_imu, run_mag, run_clkin; // latched at init_go
    reg [US_W-1:0] us_pre;
    reg [15:0] us_left;
    reg [1:0]  clr_pend;                    // send the after-read list on its own

    wire [1:0]  e_kind  = entry[29:28];
    wire [1:0]  e_cond  = entry[27:26];
    wire        e_id    = entry[25];
    wire        e_oe    = entry[24];
    wire [7:0]  e_reg   = entry[23:16];
    wire [15:0] e_data  = entry[15:0];

    reg        pt_wait;                     // accepted, not started
    reg        pt_dev_q, pt_read_q;
    reg [6:0]  pt_reg_q;
    reg [7:0]  pt_wdata_q;
    reg [1:0]  pt_skips;                    // sample reads that went ahead of it

    // Readings. Written by the sequencer, read by the record side; the two never
    // use the same half at once, because a device that is `ready` is not read.
    reg [7:0] rbuf [0:31];
    wire [3:0] smp_pos = x_rx_idx - 4'd1;

    always @(posedge clk)
        if (state == M_SMP && x_rx_valid && x_rx_idx != 4'd0)
            rbuf[{cur_dev, smp_pos}] <= x_rx_byte;

    // ---- record side state --------------------------------------------------
    localparam [1:0] R_IDLE = 2'd0, R_REQ = 2'd1, R_DATA = 2'd2;

    reg [1:0] rstate;
    reg       rec_dev;
    reg [3:0] rd_idx;

    assign s_type  = 8'd3;
    assign s_flags = 8'd0;
    assign s_data  = rbuf[{rec_dev, rd_idx}];

    wire take_last = (rstate == R_DATA) && s_ready &&
                     (rd_idx == (rec_dev ? MAG_SMP_N : IMU_SMP_N) - 4'd1);

    always @(posedge clk) begin
        if (!rst_n) begin
            state      <= M_IDLE;
            pc         <= 6'd0;
            entry      <= 30'd0;
            in_init    <= 1'b0;
            list_n     <= 2'd0;
            cur_dev    <= 1'b0;
            make_ready <= 1'b0;
            init_req   <= 1'b0;
            run_imu    <= 1'b0;
            run_mag    <= 1'b0;
            run_clkin  <= 1'b0;
            us_pre     <= '0;
            us_left    <= 16'd0;
            x_go       <= 1'b0;
            x_dev      <= 1'b0;
            x_n        <= 4'd0;
            x_b0       <= 8'd0;
            x_b1       <= 8'd0;
            pend       <= 2'b00;
            busy       <= 2'b00;
            ready      <= 2'b00;
            clr_pend   <= 2'b00;
            tcap0      <= 32'd0;
            tcap1      <= 32'd0;
            pt_busy    <= 1'b0;
            pt_wait    <= 1'b0;
            pt_dev_q   <= 1'b0;
            pt_read_q  <= 1'b0;
            pt_reg_q   <= 7'd0;
            pt_wdata_q <= 8'd0;
            pt_rdata   <= 8'd0;
            pt_skips   <= 2'd0;
            imu_id     <= 8'd0;
            mag_id     <= 8'd0;
            imu_id_ok  <= 1'b0;
            mag_id_ok  <= 1'b0;
            init_done  <= 1'b0;
            imu_sync_oe <= 1'b0;
        end else begin
            x_go <= 1'b0;

            case (state)
                // ------------------------------------------------------------
                M_IDLE: begin
                    if (init_req) begin
                        init_req  <= 1'b0;
                        in_init   <= 1'b1;
                        list_n    <= 2'd0;
                        cur_dev   <= 1'b0;
                        pc        <= L_IMU_PROLOGUE;
                        imu_id    <= 8'd0;
                        mag_id    <= 8'd0;
                        imu_id_ok <= 1'b0;
                        mag_id_ok <= 1'b0;
                        state     <= M_FETCH;
                    end else if (init_done && !init_go) begin
                        if (pt_wait && pt_skips[1]) begin
                            pt_wait  <= 1'b0;
                            pt_skips <= 2'd0;
                            x_go     <= 1'b1;
                            x_dev    <= pt_dev_q;
                            x_n      <= 4'd2;
                            x_b0     <= {pt_read_q, pt_reg_q};
                            x_b1     <= pt_read_q ? 8'd0 : pt_wdata_q;
                            state    <= M_PT;
                        end else if (pend != 2'b00) begin
                            cur_dev <= !pend[0];
                            x_go    <= 1'b1;
                            x_dev   <= !pend[0];
                            x_n     <= (pend[0] ? IMU_SMP_N : MAG_SMP_N) + 4'd1;
                            x_b0    <= {1'b1, pend[0] ? IMU_SMP_REG : MAG_SMP_REG};
                            x_b1    <= 8'd0;
                            if (pend[0]) begin pend[0] <= 1'b0; busy[0] <= 1'b1; end
                            else         begin pend[1] <= 1'b0; busy[1] <= 1'b1; end
                            if (pt_wait && !pt_skips[1]) pt_skips <= pt_skips + 2'd1;
                            state <= M_SMP;
                        end else if (clr_pend != 2'b00) begin
                            cur_dev    <= !clr_pend[0];
                            pc         <= clr_pend[0] ? L_IMU_AFTER : L_MAG_AFTER;
                            in_init    <= 1'b0;
                            make_ready <= 1'b0;
                            if (clr_pend[0]) clr_pend[0] <= 1'b0;
                            else             clr_pend[1] <= 1'b0;
                            state <= M_FETCH;
                        end else if (pt_wait) begin
                            pt_wait  <= 1'b0;
                            pt_skips <= 2'd0;
                            x_go     <= 1'b1;
                            x_dev    <= pt_dev_q;
                            x_n      <= 4'd2;
                            x_b0     <= {pt_read_q, pt_reg_q};
                            x_b1     <= pt_read_q ? 8'd0 : pt_wdata_q;
                            state    <= M_PT;
                        end
                    end
                end
                // ------------------------------------------------------------
                M_FETCH: begin
                    entry <= sens_rom(pc);
                    state <= M_EXEC;
                end
                M_EXEC: begin
                    pc <= pc + 6'd1;
                    if (in_init && init_req) begin
                        state <= M_IDLE;                  // start again
                    end else if (e_kind == K_END) begin
                        if (!in_init) begin
                            if (make_ready) begin
                                busy[cur_dev]  <= 1'b0;
                                ready[cur_dev] <= 1'b1;
                            end
                            state <= M_IDLE;
                        end else if (list_n == 2'd0 && run_imu) begin
                            list_n <= 2'd1;
                            pc     <= L_IMU_MAIN;
                            state  <= M_FETCH;
                        end else if (list_n != 2'd2 && run_mag) begin
                            list_n  <= 2'd2;
                            cur_dev <= 1'b1;
                            pc      <= L_MAG_MAIN;
                            state   <= M_FETCH;
                        end else begin
                            init_done <= 1'b1;
                            state     <= M_IDLE;
                        end
                    end else if ((e_cond == IF_CLKIN && !run_clkin) ||
                                 (e_cond == IF_NOCLK &&  run_clkin)) begin
                        state <= M_FETCH;
                    end else if (e_kind == K_WAIT) begin
                        us_pre  <= '0;
                        us_left <= e_data;
                        state   <= (e_data == 16'd0) ? M_FETCH : M_WAIT;
                    end else begin
                        x_go  <= 1'b1;
                        x_dev <= cur_dev;
                        x_n   <= 4'd2;
                        x_b0  <= {e_kind == K_CHECK, e_reg[6:0]};
                        x_b1  <= (e_kind == K_CHECK) ? 8'd0 : e_data[7:0];
                        state <= M_XFER;
                    end
                end
                M_WAIT: begin
                    if (init_req) begin
                        state <= M_IDLE;
                    end else if (us_pre == US_W'(US_DIV - 1)) begin
                        us_pre  <= '0;
                        us_left <= us_left - 16'd1;
                        if (us_left == 16'd1) state <= M_FETCH;
                    end else begin
                        us_pre <= us_pre + 1'b1;
                    end
                end
                M_XFER: begin
                    if (e_kind == K_CHECK && e_id && x_rx_valid && x_rx_idx == 4'd1) begin
                        if (cur_dev) begin
                            mag_id    <= x_rx_byte;
                            mag_id_ok <= ((x_rx_byte ^ e_data[7:0]) & e_data[15:8]) == 8'd0;
                        end else begin
                            imu_id    <= x_rx_byte;
                            imu_id_ok <= ((x_rx_byte ^ e_data[7:0]) & e_data[15:8]) == 8'd0;
                        end
                    end
                    if (x_done) begin
                        // Not once init_go has come, even earlier in this same
                        // transfer: the restarted prologue begins with a soft
                        // reset, which makes pin 9 an output of the IMU again.
                        if (e_oe && !init_req) imu_sync_oe <= 1'b1;
                        state <= M_FETCH;
                    end
                end
                // ------------------------------------------------------------
                M_SMP: if (x_done) begin
                    pc         <= cur_dev ? L_MAG_AFTER : L_IMU_AFTER;
                    in_init    <= 1'b0;
                    make_ready <= 1'b1;
                    if (cur_dev) clr_pend[1] <= 1'b0;     // this list clears it
                    else         clr_pend[0] <= 1'b0;
                    state <= M_FETCH;
                end
                M_PT: begin
                    if (x_rx_valid && x_rx_idx == 4'd1 && pt_read_q) pt_rdata <= x_rx_byte;
                    if (x_done) begin
                        pt_busy <= 1'b0;
                        state   <= M_IDLE;
                    end
                end
                default: state <= M_IDLE;
            endcase

            // ---- triggers (after the sequencer, so a set wins over a clear) --
            if (trig[0] && !full[0]) begin pend[0] <= 1'b1; tcap0 <= tick; end
            if (trig[1] && !full[1]) begin pend[1] <= 1'b1; tcap1 <= tick; end
            if ((edge_t[0] && full[0]) || (active_int[0] && !act_int_q[0])) clr_pend[0] <= 1'b1;
            if ((edge_t[1] && full[1]) || (active_int[1] && !act_int_q[1])) clr_pend[1] <= 1'b1;

            if (take_last) begin
                if (rec_dev) ready[1] <= 1'b0;
                else         ready[0] <= 1'b0;
            end

            if (pt_go && !pt_busy) begin
                pt_busy    <= 1'b1;
                pt_wait    <= 1'b1;
                pt_dev_q   <= pt_dev;
                pt_read_q  <= pt_read;
                pt_reg_q   <= pt_reg[6:0];
                pt_wdata_q <= pt_wdata;
                pt_skips   <= 2'd0;
            end

            // ---- init_go: drop what is pending, start over -------------------
            if (init_go) begin
                init_req  <= 1'b1;
                init_done <= 1'b0;
                imu_sync_oe <= 1'b0;              // a soft reset is coming
                pend      <= 2'b00;
                clr_pend  <= 2'b00;
                imu_id_ok <= 1'b0;
                mag_id_ok <= 1'b0;
                run_imu   <= imu_en;
                run_mag   <= mag_en;
                run_clkin <= imu_clkin_en;
            end
        end
    end

    // ---- records ------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            rstate    <= R_IDLE;
            rec_dev   <= 1'b0;
            rd_idx    <= 4'd0;
            s_req     <= 1'b0;
            s_valid   <= 1'b0;
            s_nch     <= 16'd0;
            s_tcap    <= 32'd0;
            s_plen    <= 9'd0;
            imu_count <= 32'd0;
            mag_count <= 32'd0;
        end else begin
            case (rstate)
                R_IDLE: if (ready != 2'b00) begin
                    rec_dev <= !ready[0];
                    rd_idx  <= 4'd0;
                    s_req   <= 1'b1;
                    s_nch   <= {15'd0, !ready[0]};
                    s_tcap  <= ready[0] ? tcap0 : tcap1;
                    s_plen  <= {5'd0, ready[0] ? IMU_SMP_N : MAG_SMP_N};
                    rstate  <= R_REQ;
                end
                R_REQ: if (s_gnt) begin
                    s_req   <= 1'b0;
                    s_valid <= 1'b1;
                    rstate  <= R_DATA;
                end
                R_DATA: if (take_last) begin
                    s_valid <= 1'b0;
                    if (rec_dev) mag_count <= mag_count + 32'd1;
                    else         imu_count <= imu_count + 32'd1;
                    rstate <= R_IDLE;
                end else if (s_ready) begin
                    rd_idx <= rd_idx + 4'd1;
                end
                default: rstate <= R_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
