// ============================================================================
// rev1_core.sv -- the whole Rev1 design at 96 MHz, without the pads.
// ----------------------------------------------------------------------------
//   spi_master / pattern_gen -> emg_stage(fast_codec) --+
//   sens_reader ----------------------------------------+-> rec_mux -+-> ring_top <-> psram_qpi
//   stream_ctrl TIME, STATUS ---------------------------+            +-> link_tx  -> ESP
//   ring reader A -> link_tx (backfill)     ring reader B -> sd_spi_writer
//   backchan_rx -> stream_ctrl (policy)     ctrl_regs -> rev1_regs (all settings)
//
// The ports are single-ended, one set per outside device, and there is no
// vendor cell, so the core simulates alone against models of everything. The
// board top adds the clock, the reset, one flip-flop per pad and the port
// select.
//
// This module holds almost no logic of its own. The front (control, sources,
// link check, MISO monitor, sample timer) is that of fpga/rtl/rx/rx_top.sv,
// which is not edited; the datagram path is replaced by the Rev1 record path.
//
// ONE TIME BASE
//   `tick` stamps t_cap (emg_stage, sens_reader, STATUS), t_tx (link_tx), the
//   TIME message's arrival (backchan_rx) and the card header. The host gets
//   every difference with no clock-domain guesswork.
//
// LIVE FIRST
//   rec_mux pushes each record to ring_top and link_tx at once, with no ready.
//   What link_tx cannot take it reports, and stream_ctrl has it read back from
//   the ring later. The report is gated with stream_en: a disabled link_tx
//   refuses every record, and without the gate a board that had sampled for a
//   minute would start by sending a ring full of old records.
//
// VERSION-2 REGISTERS 10 TO 14, AS MEANT ON REV1
//   FRAMES  = EMG records since the last seq restart
//   DGRAMS  = transfers finished
//   FIFO_HIGH = 0
//   OVERRUNS  = samples due while the source was busy + emg_overruns
//   STALLS  = clocks with something to send, the link wanted, the ESP not ready
//   CTRL bit 1 clears them, together with the Rev1 clear strobes' targets.
//
// SYNCHRONISERS
//   Each asynchronous input is synchronised by the module that uses it
//   (uart_rx, link_shift, backchan_rx, sd_spi_writer, sens_reader), except the
//   link level pin and the copy of esp_ready that stream_ctrl and STALLS use,
//   which are here. link_shift keeps its own copy of esp_ready; no decision
//   uses both, so a clock between them does not matter.
// ============================================================================

`default_nettype none

module rev1_core #(
    parameter int CLK_HZ         = 96_000_000,
    parameter int BAUD           = 115_200,       // debug UART
    parameter int BC_BAUD        = 115_200,       // back channel; CLK_HZ/BC_BAUD must be >= 32
    parameter int BC_GAP_CLKS    = CLK_HZ / 50,   // backchan_rx.GAP_CLKS
    parameter int N_CH           = 128,
    parameter bit HAS_EMU        = 1'b0,          // the top has on-chip emulators: CAPS bit 8, MODE bit 3
    // Only a testbench changes the ones below.
    parameter int CHIP_AW        = 24,            // bytes per PSRAM chip = 2**CHIP_AW
    parameter int RING_IDX_SHIFT = 16,            // ring_top.IDX_SHIFT
    parameter int RING_GUARD     = 8192,          // ring_top.GUARD
    parameter int PSRAM_WAIT_PU  = 19200,         // psram_qpi.WAIT_PU_CLKS
    parameter int PSRAM_WAIT_RST = 19200,         // psram_qpi.WAIT_RST_CLKS
    parameter int SC_CLK_HZ      = CLK_HZ,        // stream_ctrl.CLK_HZ (wall clock only)
    parameter int SC_TAIL_CLKS   = 192_000,       // stream_ctrl.TAIL_CLKS
    parameter int SD_MS_HZ       = CLK_HZ,        // sd_spi_writer.CLK_HZ (scales its millisecond limits)
    parameter int SD_INIT_DIV    = 120,           // sd_spi_writer.INIT_DIV
    parameter int SD_FAST_DIV    = 4,             // sd_spi_writer.FAST_DIV
    parameter int SENS_US_DIV    = CLK_HZ / 1_000_000   // sens_reader.US_DIV
) (
    input  wire        clk,            // 96 MHz
    input  wire        rst_n,          // synchronous, active low

    // debug UART
    input  wire        uart_rx_i,      // asynchronous; synchronised in uart_rx
    output wire        uart_tx_o,

    // headstage SPI, before port_sel
    output wire        spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        miso0,          // chip 0, timed from our own sclk
    input  wire        miso1,          // chip 1
    output wire        port_ovr_en,    // to port_sel.ovr_en
    output wire [1:0]  port_ovr,       // to port_sel.ovr_port
    input  wire [1:0]  active_port,    // from port_sel

    // ESP link
    output wire        qspi_sclk,
    output wire        qspi_cs_n,
    output wire [3:0]  qspi_dq_out,
    output wire        qspi_dq_oe,     // 1 = drive all four
    input  wire        esp_ready,      // asynchronous
    input  wire [3:1]  sdio_d,         // asynchronous. [1] back channel, [2] link level, [3] spare

    // PSRAM, one bus, two chip selects
    output wire        buf_sclk,
    output wire [1:0]  buf_cs_n,
    output wire [3:0]  buf_dq_out,
    output wire        buf_dq_oe,      // 1 = drive all four
    input  wire [3:0]  buf_dq_in,      // timed from our own clock

    // card, SPI mode
    output wire        sd_sclk,
    output wire        sd_mosi,
    output wire        sd_cs_n,
    output wire        sd_oe,          // 1 = the top may drive sd_mosi and sd_cs_n (= sd_enable)
    input  wire        sd_miso,        // timed from our own clock
    input  wire        sd_cd_n,        // asynchronous, as on the pin; polarity applied here

    // sensors
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,       // asynchronous; synchronised in sens_reader
    input  wire        mag_int,        // asynchronous; synchronised in sens_reader
    output wire        imu_sync_o,
    output wire        imu_sync_oe,    // 1 = drive

    // lamps and the emulator switch
    output wire        run_o,          // CTRL.run
    output wire        link_fail,      // headstage link check failing; always 0 in pattern mode
    output wire        xfer_pulse,     // one clock per finished ESP transfer
    output wire [31:0] mode_o          // MODE; the top uses bit 3 with WITH_EMU
);

    localparam int CHW        = $clog2(N_CH);
    localparam int CAP_TAPS   = 78;    // CONTRACTS.md section 5
    localparam int DIAG_DEPTH = 64;
    localparam int DAW        = $clog2(DIAG_DEPTH);

    // ---------------- reset ----------------
    // One registered copy of rst_n per large block: a single net to every
    // flip-flop of the design is the longest route on the chip. DONT_TOUCH
    // keeps synthesis from merging the equal copies again. All of them change
    // on the same edge, so the blocks leave reset together, one clock after
    // rst_n.
    (* DONT_TOUCH = "TRUE" *) reg rst_n_front = 1'b0;  // tick, sources, checks, counters
    (* DONT_TOUCH = "TRUE" *) reg rst_n_regs  = 1'b0;  // ctrl_regs, rev1_regs, the UARTs
    (* DONT_TOUCH = "TRUE" *) reg rst_n_emg   = 1'b0;  // emg_stage, rec_mux
    (* DONT_TOUCH = "TRUE" *) reg rst_n_sens  = 1'b0;  // sens_reader
    (* DONT_TOUCH = "TRUE" *) reg rst_n_ring  = 1'b0;  // ring_top, psram_qpi
    (* DONT_TOUCH = "TRUE" *) reg rst_n_link  = 1'b0;  // link_tx
    (* DONT_TOUCH = "TRUE" *) reg rst_n_sc    = 1'b0;  // stream_ctrl, backchan_rx
    (* DONT_TOUCH = "TRUE" *) reg rst_n_sd    = 1'b0;  // sd_spi_writer
    always @(posedge clk) begin
        rst_n_front <= rst_n;
        rst_n_regs  <= rst_n;
        rst_n_emg   <= rst_n;
        rst_n_sens  <= rst_n;
        rst_n_ring  <= rst_n;
        rst_n_link  <= rst_n;
        rst_n_sc    <= rst_n;
        rst_n_sd    <= rst_n;
    end

    wire rst = ~rst_n_regs;            // ctrl_regs and the UARTs reset high

    // ---------------- time base ----------------
    reg [31:0] tick;
    always @(posedge clk) begin
        if (!rst_n_front) tick <= 32'd0;
        else        tick <= tick + 32'd1;
    end

    // ---------------- synchronisers ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] rdy_sync;      // esp_ready, reset: not ready
    (* ASYNC_REG = "TRUE" *) reg [1:0] lpin_sync;     // sdio_d[2], reset: high = link down
    always @(posedge clk) begin
        if (!rst_n_front) begin
            rdy_sync  <= 2'b00;
            lpin_sync <= 2'b11;
        end else begin
            rdy_sync  <= {rdy_sync[0], esp_ready};
            lpin_sync <= {lpin_sync[0], sdio_d[2]};
        end
    end
    wire esp_ready_s = rdy_sync[1];
    wire link_pin    = lpin_sync[1];

    // ---------------- settings and status (registers 40 to 7F) ----------------
    wire        ext_wr, ext_rd, ext_ack;
    wire [7:0]  ext_addr;
    wire [31:0] ext_wdata, ext_rdata;

    wire        stream_en, bc_en, clr_counters, clr_emg, codec_en;
    wire [15:0] key_interval;
    wire        link_busy;
    wire [31:0] emg_overruns, emg_keyframes, emg_raw_fallbacks, emg_seq;

    wire        psram_fast, ring_ovr_en;
    wire [3:0]  psram_rd_phase;
    wire [1:0]  ring_ovr;
    wire        ring_ready, ring_tested, ring_half, psram_init_done;
    wire [1:0]  psram_chip_ok, ring_chips, ring_test_fail;
    wire [4:0]  ring_bytes_log2;
    wire        rda_busy, rdb_busy;
    wire [47:0] psram_id;
    wire [31:0] wr_done_off, oldest_off, ring_drops, rda_cur, rda_lost, rdb_cur, rdb_lost;

    wire [3:0]  xfer_recs;
    wire        xfer_fixed;
    wire [7:0]  qspi_div;
    wire [31:0] xfer_timeout, xfers_sent, recs_live, recs_backfill, live_drops, bytes_sent;
    wire [31:0] bc_msgs_good, bc_msgs_unknown, bc_err_crc, bc_err_frame;

    wire        sd_enable, sd_cd_inv, sd_init_go, sd_sector_load;
    wire [31:0] sd_sector_in;
    wire        sd_card_present, sd_init_ok, sd_is_sdhc, sd_busy, sd_sess_open;
    wire [7:0]  sd_err_code;
    wire [31:0] sd_next_sector, sd_sectors_written, sd_max_busy_ticks;

    wire        imu_en, mag_en, imu_clkin_en, sens_init_go;
    wire [31:0] imu_period, mag_period, sens_wd_ticks;
    wire [7:0]  pt_wdata, pt_reg;
    wire        pt_dev, pt_read, pt_go;
    wire [7:0]  imu_id, mag_id, pt_rdata;
    wire        imu_id_ok, mag_id_ok, sens_init_done, pt_busy;
    wire [31:0] imu_count, mag_count, sens_overruns, sens_timeouts;

    wire [1:0]  link_src, sd_mode;
    wire        link_pin_inv, rng_go;
    wire [31:0] spill_ticks, status_period, rng_from, rng_to;
    wire [31:0] sc_state, ack_off, bf_from, bf_to, q_from, q_to, backfill_lost;
    wire [31:0] n_ranges, n_ignored, n_clipped, n_replaced, n_sess, n_sess_err;

    // ---------------- control interface ----------------
    wire [7:0]  urx_data, utx_data;
    wire        urx_valid, utx_send, utx_ready;
    wire [31:0] ctrl, sample_period, phase_select, mode, spi_div;
    wire        clear_stb;             // CTRL bit 1

    reg  [31:0] q_dgrams, q_stalls, ov_reg;
    wire [31:0] overruns_total = ov_reg + emg_overruns;

    // diagnostic list, host side
    wire [DAW-1:0]      diag_ptr;
    wire [DAW:0]        diag_len;
    wire                diag_cmd_we, diag_go_req;
    wire [15:0]         diag_cmd_wdata, diag_cmd_rd;
    wire [63:0]         diag_res_rd;
    wire [CAP_TAPS-1:0] diag_raw0_rd, diag_raw1_rd;
    reg                 diag_done_f, diag_rejected;
    wire                sm_diag_busy;

    // link check and MISO monitor counters (declared here, kept further down)
    reg  [31:0] spi_cycles, link_checks, link_last0, link_last1;
    reg  [15:0] lerr0a, lerr0b, lerr1a, lerr1b;
    reg  [31:0] miso_edges0, miso_edges1;
    reg  [3:0]  miso_seen;             // {m1 high, m1 low, m0 high, m0 low}
    wire [1:0]  miso_now;
    wire        loopback = mode[3] && HAS_EMU;

    wire [31:0] miso_stat = {23'd0, loopback, 2'b00, miso_now, miso_seen};
    wire [31:0] caps      = {8'd0, 8'(CAP_TAPS), 7'd0, HAS_EMU, qspi_div};

    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_urx (
        .clk(clk), .rst(rst), .rx(uart_rx_i),
        .data(urx_data), .valid(urx_valid));

    ctrl_regs #(.CAP_TAPS(CAP_TAPS), .ID_VALUE(32'h1C10_0003),
                .SPI_DIV_RESET(3), .SPI_DIV_MIN(1), .EXT_EN(1'b1)) u_ctrl (
        .clk(clk), .rst(rst),
        .rx_data(urx_data), .rx_valid(urx_valid),
        .tx_data(utx_data), .tx_send(utx_send), .tx_ready(utx_ready),
        .ctrl(ctrl), .sample_period(sample_period),
        .phase_select(phase_select), .mode(mode), .spi_div(spi_div),
        .clear_counters_stb(clear_stb),
        .diag_ptr(diag_ptr), .diag_len(diag_len),
        .diag_cmd_we(diag_cmd_we), .diag_cmd_wdata(diag_cmd_wdata),
        .diag_go_stb(diag_go_req),
        .frames(emg_seq), .dgrams(q_dgrams), .fifo_high(32'd0),
        .overruns(overruns_total), .stalls(q_stalls),
        .spi_cycles(spi_cycles), .link_checks(link_checks),
        .link_err0({lerr0b, lerr0a}), .link_err1({lerr1b, lerr1a}),
        .link_last0(link_last0), .link_last1(link_last1),
        .miso_stat(miso_stat),
        .miso_edges0(miso_edges0), .miso_edges1(miso_edges1),
        .caps(caps),
        .diag_status({diag_rejected, diag_done_f, sm_diag_busy}),
        .diag_cmd_rd(diag_cmd_rd),
        .diag_res0(diag_res_rd[31:0]), .diag_res1(diag_res_rd[63:32]),
        .diag_raw0(diag_raw0_rd), .diag_raw1(diag_raw1_rd),
        .ext_wr(ext_wr), .ext_rd(ext_rd), .ext_addr(ext_addr), .ext_wdata(ext_wdata),
        .ext_ack(ext_ack), .ext_rdata(ext_rdata));

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_utx (
        .clk(clk), .rst(rst), .data(utx_data), .send(utx_send),
        .busy(), .ready(utx_ready), .tx(uart_tx_o));

    wire run     = ctrl[0];
    wire use_pat = mode[2];

    assign mode_o = mode;
    assign run_o  = run;

    // ---------------- sources ----------------
    reg            start;
    wire           sm_valid, sm_done, sm_busy;
    wire [CHW-1:0] sm_ch;
    wire signed [15:0] sm_value;

    // A list while `run` is set would steal sweep slots and leave the host
    // reading frames with holes in them, so that `go` is refused outright.
    // One that arrives while a list is already playing is ignored, status
    // and all, which is also what spi_master does with it.
    wire diag_go = diag_go_req && !run && !sm_diag_busy;

    wire                sm_cycle, sm_link_stb, sm_diag_done;
    wire [63:0]         sm_link_words;
    wire [DAW-1:0]      sm_cmd_addr, sm_wr_addr;
    wire [15:0]         sm_cmd;
    wire                sm_wr_en;
    wire [63:0]         sm_wr_res;
    wire [CAP_TAPS-1:0] sm_wr_raw0, sm_wr_raw1;

    spi_master #(.N_CH(N_CH), .DIAG_DEPTH(DIAG_DEPTH), .TAPS(CAP_TAPS),
                 .CS_HOLD(2)) u_spi (
        .clk(clk), .rst_n(rst_n_front),
        .start(start && !use_pat), .phase_select(phase_select[3:0]),
        .spi_div(spi_div[3:0]),
        .diag_go(diag_go), .diag_len(diag_len),
        .diag_cmd_addr(sm_cmd_addr), .diag_cmd(sm_cmd),
        .diag_wr_en(sm_wr_en), .diag_wr_addr(sm_wr_addr),
        .diag_wr_res(sm_wr_res), .diag_wr_raw0(sm_wr_raw0), .diag_wr_raw1(sm_wr_raw1),
        .diag_busy(sm_diag_busy), .diag_done(sm_diag_done),
        .link_stb(sm_link_stb), .link_words(sm_link_words),
        .cycle_stb(sm_cycle),
        .cs_n(spi_cs_n), .sclk(spi_sclk), .mosi(spi_mosi),
        .miso0(miso0), .miso1(miso1),
        .valid(sm_valid), .ch(sm_ch), .value(sm_value),
        .sample_done(sm_done), .busy(sm_busy));

    diag_mem #(.DEPTH(DIAG_DEPTH), .TAPS(CAP_TAPS)) u_diag (
        .clk(clk),
        .ptr(diag_ptr), .cmd_we(diag_cmd_we), .cmd_wdata(diag_cmd_wdata),
        .cmd_rd(diag_cmd_rd), .res_rd(diag_res_rd),
        .raw0_rd(diag_raw0_rd), .raw1_rd(diag_raw1_rd),
        .seq_addr(sm_cmd_addr), .seq_cmd(sm_cmd),
        .res_we(sm_wr_en), .res_waddr(sm_wr_addr), .res_wdata(sm_wr_res),
        .raw0_wdata(sm_wr_raw0), .raw1_wdata(sm_wr_raw1));

    // DIAG_CTRL status: done means "the list started by the last go finished",
    // so every go that is not ignored clears it, refused or not.
    always @(posedge clk) begin
        if (!rst_n_front) begin
            diag_done_f   <= 1'b0;
            diag_rejected <= 1'b0;
        end else begin
            if (diag_go_req && !sm_diag_busy) begin
                diag_rejected <= run;
                diag_done_f   <= 1'b0;
            end
            if (sm_diag_done) diag_done_f <= 1'b1;
        end
    end

    wire        pg_valid, pg_done, pg_busy;
    wire [CHW-1:0] pg_ch;
    wire signed [15:0] pg_value;

    pattern_gen #(.N_CH(N_CH)) u_pat (
        .clk(clk), .rst_n(rst_n_front),
        .start(start && use_pat), .realistic(mode[0]),
        .valid(pg_valid), .ch(pg_ch), .value(pg_value),
        .done(pg_done), .busy(pg_busy));

    wire               src_valid = use_pat ? pg_valid : sm_valid;
    wire [CHW-1:0]     src_ch    = use_pat ? pg_ch    : sm_ch;
    wire signed [15:0] src_value = use_pat ? pg_value : sm_value;
    wire               src_done  = use_pat ? pg_done  : sm_done;
    wire               src_busy  = use_pat ? pg_busy  : sm_busy;

    // ---------------- record sources ----------------
    // Packed as {STATUS, TIME, SENSOR, EMG}: source 0 is the EMG and wins.
    wire [3:0]   m_req, m_gnt, m_valid, m_ready;
    wire [31:0]  m_type, m_flags, m_data;
    wire [63:0]  m_nch;
    wire [127:0] m_tcap;
    wire [35:0]  m_plen;
    wire         seq_clr;

    emg_stage #(.N_CH(N_CH)) u_emg (
        .clk(clk), .rst_n(rst_n_emg), .clear(clear_stb || clr_emg),
        .valid(src_valid), .ch(src_ch), .value(src_value), .sample_done(src_done),
        .tick(tick), .flag_realistic(mode[0]), .flag_codec(1'b0),
        .codec_en(codec_en), .key_interval(key_interval), .seq_clr(seq_clr),
        .s_req(m_req[0]), .s_type(m_type[7:0]), .s_flags(m_flags[7:0]),
        .s_nch(m_nch[15:0]), .s_tcap(m_tcap[31:0]), .s_plen(m_plen[8:0]),
        .s_gnt(m_gnt[0]), .s_valid(m_valid[0]), .s_ready(m_ready[0]), .s_data(m_data[7:0]),
        .emg_overruns(emg_overruns), .emg_keyframes(emg_keyframes),
        .emg_raw_fallbacks(emg_raw_fallbacks));

    sens_reader #(.CLK_HZ(CLK_HZ), .US_DIV(SENS_US_DIV)) u_sens (
        .clk(clk), .rst_n(rst_n_sens),
        .sens_sclk(sens_sclk), .sens_mosi(sens_mosi), .imu_cs_n(imu_cs_n), .mag_cs_n(mag_cs_n),
        .imu_miso(imu_miso), .mag_miso(mag_miso), .imu_int1(imu_int1), .mag_int(mag_int),
        .imu_sync_o(imu_sync_o), .imu_sync_oe(imu_sync_oe),
        .imu_en(imu_en), .mag_en(mag_en), .imu_clkin_en(imu_clkin_en), .init_go(sens_init_go),
        .imu_period(imu_period), .mag_period(mag_period), .wd_ticks(sens_wd_ticks), .tick(tick),
        .pt_go(pt_go), .pt_dev(pt_dev), .pt_read(pt_read), .pt_reg(pt_reg),
        .pt_wdata(pt_wdata), .pt_busy(pt_busy), .pt_rdata(pt_rdata),
        .s_req(m_req[1]), .s_type(m_type[15:8]), .s_flags(m_flags[15:8]),
        .s_nch(m_nch[31:16]), .s_tcap(m_tcap[63:32]), .s_plen(m_plen[17:9]),
        .s_gnt(m_gnt[1]), .s_valid(m_valid[1]), .s_ready(m_ready[1]), .s_data(m_data[15:8]),
        .imu_id(imu_id), .mag_id(mag_id), .imu_id_ok(imu_id_ok), .mag_id_ok(mag_id_ok),
        .init_done(sens_init_done), .imu_count(imu_count), .mag_count(mag_count),
        .overruns(sens_overruns), .timeouts(sens_timeouts));

    wire        prs_valid, prs_sop, prs_eop;
    wire [7:0]  prs_data;
    wire [10:0] prs_len;
    wire [31:0] prs_off;

    rec_mux #(.NSRC(4)) u_mux (
        .clk(clk), .rst_n(rst_n_emg), .seq_clr(seq_clr),
        .s_req(m_req), .s_type(m_type), .s_flags(m_flags), .s_nch(m_nch),
        .s_tcap(m_tcap), .s_plen(m_plen), .s_gnt(m_gnt), .s_valid(m_valid),
        .s_ready(m_ready), .s_data(m_data),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off), .emg_seq(emg_seq));

    // ---------------- ring ----------------
    wire        link_en, live_drop;
    wire [31:0] drop_off;
    wire [10:0] drop_len;
    wire        rda_start, rda_stop, rda_done, rda_skip, rda_valid, rda_ready, rda_sop, rda_eop;
    wire [31:0] rda_from, rda_to, rda_skip_from, rda_skip_to;
    wire [7:0]  rda_data;
    wire [10:0] rda_len;
    wire        rdb_start, rdb_stop, rdb_done, rdb_valid, rdb_ready;
    wire [31:0] rdb_from;
    wire [7:0]  rdb_data;
    wire        b_req, b_we, b_chip, b_gnt, b_wpop, b_rvalid, b_done;
    wire [CHIP_AW-1:0] b_addr;
    wire [6:0]  b_len;
    wire [7:0]  b_wdata, b_rdata;

    // A chip override empties the ring, so it may only act while nothing can be
    // producing records. ring_top itself also waits for both readers.
    reg stopped;
    always @(posedge clk) begin
        if (!rst_n_front) stopped <= 1'b0;
        else        stopped <= !run && !stream_en && !imu_en && !mag_en;
    end

    ring_top #(.CHIP_AW(CHIP_AW), .IDX_SHIFT(RING_IDX_SHIFT), .GUARD(RING_GUARD)) u_ring (
        .clk(clk), .rst_n(rst_n_ring), .stopped(stopped),
        .chips_ovr_en(ring_ovr_en), .chips_ovr(ring_ovr),
        .clear(clear_stb || clr_counters),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off),
        .ring_drop(), .ring_drop_off(), .ring_drop_len(),
        .rda_start(rda_start), .rda_from(rda_from), .rda_to(rda_to), .rda_follow(1'b0),
        .rda_stop(rda_stop), .rda_busy(rda_busy), .rda_done(rda_done), .rda_cur(rda_cur),
        .rda_skip(rda_skip), .rda_skip_from(rda_skip_from), .rda_skip_to(rda_skip_to),
        .rda_lost(rda_lost), .rda_valid(rda_valid), .rda_ready(rda_ready),
        .rda_data(rda_data), .rda_sop(rda_sop), .rda_eop(rda_eop), .rda_len(rda_len),
        .rdb_start(rdb_start), .rdb_from(rdb_from), .rdb_to(32'd0), .rdb_follow(1'b1),
        .rdb_stop(rdb_stop), .rdb_busy(rdb_busy), .rdb_done(rdb_done), .rdb_cur(rdb_cur),
        .rdb_skip(), .rdb_skip_from(), .rdb_skip_to(), .rdb_lost(rdb_lost),
        .rdb_valid(rdb_valid), .rdb_ready(rdb_ready), .rdb_data(rdb_data),
        .rdb_sop(), .rdb_eop(), .rdb_len(),
        .ring_tested(ring_tested), .ring_ready(ring_ready), .ring_chips(ring_chips),
        .ring_half(ring_half), .ring_test_fail(ring_test_fail),
        .ring_bytes_log2(ring_bytes_log2), .wr_done_off(wr_done_off),
        .oldest_off(oldest_off), .ring_drops(ring_drops),
        .init_done(psram_init_done), .chip_ok(psram_chip_ok), .chip_id(psram_id),
        .b_req(b_req), .b_we(b_we), .b_chip(b_chip), .b_addr(b_addr), .b_len(b_len),
        .b_gnt(b_gnt), .b_wdata(b_wdata), .b_wpop(b_wpop), .b_rdata(b_rdata),
        .b_rvalid(b_rvalid), .b_done(b_done));

    psram_qpi #(.CHIP_AW(CHIP_AW), .WAIT_PU_CLKS(PSRAM_WAIT_PU),
                .WAIT_RST_CLKS(PSRAM_WAIT_RST)) u_psram (
        .clk(clk), .rst_n(rst_n_ring), .fast(psram_fast), .rd_phase(psram_rd_phase),
        .init_done(psram_init_done), .chip_ok(psram_chip_ok), .chip_id(psram_id),
        .req(b_req), .we(b_we), .chip(b_chip), .addr(b_addr), .len(b_len), .gnt(b_gnt),
        .wdata(b_wdata), .wpop(b_wpop), .rdata(b_rdata), .rvalid(b_rvalid), .done(b_done),
        .sclk(buf_sclk), .cs_n(buf_cs_n), .dq_out(buf_dq_out), .dq_oe(buf_dq_oe),
        .dq_in(buf_dq_in));

    // ---------------- ESP link ----------------
    link_tx u_link (
        .clk(clk), .rst_n(rst_n_link), .tick(tick),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop), .prs_eop(prs_eop),
        .prs_len(prs_len), .prs_off(prs_off),
        .bf_valid(rda_valid), .bf_ready(rda_ready), .bf_data(rda_data), .bf_sop(rda_sop),
        .bf_eop(rda_eop), .bf_len(rda_len),
        .esp_ready(esp_ready), .link_en(link_en), .enable(stream_en),
        .xfer_recs(xfer_recs), .xfer_timeout(xfer_timeout), .qspi_div(qspi_div),
        .xfer_fixed(xfer_fixed),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n), .qspi_dq_out(qspi_dq_out),
        .qspi_dq_oe(qspi_dq_oe),
        .live_drop(live_drop), .drop_off(drop_off), .drop_len(drop_len),
        .xfers_sent(xfers_sent), .recs_live(recs_live), .recs_backfill(recs_backfill),
        .live_drops(live_drops), .bytes_sent(bytes_sent),
        .xfer_pulse(xfer_pulse), .busy(link_busy));

    // ---------------- messages from the ESP, and policy ----------------
    wire        ack_stb, range_stb, time_stb, link_stb;
    wire [31:0] bc_ack_off, bc_range_from, bc_range_to, bc_time_unix_s, bc_time_tick;
    wire [15:0] bc_time_ms;
    wire [7:0]  bc_link_state;

    backchan_rx #(.CLK_HZ(CLK_HZ), .BAUD(BC_BAUD), .GAP_CLKS(BC_GAP_CLKS)) u_bc (
        .clk(clk), .rst_n(rst_n_sc), .enable(bc_en), .clear(clear_stb || clr_counters),
        .rx(sdio_d[1]), .tick(tick),
        .ack_stb(ack_stb), .ack_off(bc_ack_off),
        .range_stb(range_stb), .range_from(bc_range_from), .range_to(bc_range_to),
        .time_stb(time_stb), .time_unix_s(bc_time_unix_s), .time_ms(bc_time_ms),
        .time_tick(bc_time_tick), .link_stb(link_stb), .link_state(bc_link_state),
        .msgs_good(bc_msgs_good), .msgs_unknown(bc_msgs_unknown),
        .err_crc(bc_err_crc), .err_frame(bc_err_frame));

    wire        sess_start, sess_stop, sd_drain, sd_d_ready;
    wire [31:0] sess_s0_off, sess_unix_s;

    stream_ctrl #(.CLK_HZ(SC_CLK_HZ), .TAIL_CLKS(SC_TAIL_CLKS)) u_sc (
        .clk(clk), .rst_n(rst_n_sc), .enable(stream_en), .clear(clear_stb || clr_counters),
        .tick(tick), .link_src(link_src), .link_pin_inv(link_pin_inv), .sd_mode(sd_mode),
        .spill_ticks(spill_ticks), .status_period(status_period),
        .rng_go(rng_go), .rng_from(rng_from), .rng_to(rng_to),
        .link_pin(link_pin), .esp_ready(esp_ready_s),
        .ack_stb(ack_stb), .ack_msg_off(bc_ack_off),
        .range_stb(range_stb), .range_from(bc_range_from), .range_to(bc_range_to),
        .time_stb(time_stb), .time_unix_s(bc_time_unix_s), .time_ms(bc_time_ms),
        .time_tick(bc_time_tick), .link_stb(link_stb), .link_state(bc_link_state),
        .link_en(link_en), .live_drop(live_drop && stream_en), .drop_off(drop_off),
        .drop_len(drop_len),
        .ring_tested(ring_tested), .ring_ready(ring_ready), .ring_chips(ring_chips),
        .ring_half(ring_half), .ring_test_fail(ring_test_fail),
        .wr_done_off(wr_done_off), .oldest_off(oldest_off),
        .rda_start(rda_start), .rda_from(rda_from), .rda_to(rda_to), .rda_stop(rda_stop),
        .rda_done(rda_done), .rda_cur(rda_cur), .rda_skip(rda_skip),
        .rda_skip_from(rda_skip_from), .rda_skip_to(rda_skip_to),
        .rdb_start(rdb_start), .rdb_from(rdb_from), .rdb_stop(rdb_stop),
        .rdb_busy(rdb_busy), .rdb_done(rdb_done), .rdb_cur(rdb_cur),
        .sd_enable(sd_enable), .card_present(sd_card_present), .sd_init_ok(sd_init_ok),
        .sd_busy(sd_busy), .sess_open(sd_sess_open), .sd_err(sd_err_code),
        .sess_start(sess_start), .sess_stop(sess_stop), .sess_s0_off(sess_s0_off),
        .sess_unix_s(sess_unix_s), .sd_drain(sd_drain),
        .live_drops(live_drops), .ring_drops(ring_drops), .sd_sector(sd_next_sector),
        .emg_overruns(emg_overruns), .emg_seq(emg_seq),
        .tm_req(m_req[2]), .tm_type(m_type[23:16]), .tm_flags(m_flags[23:16]),
        .tm_nch(m_nch[47:32]), .tm_tcap(m_tcap[95:64]), .tm_plen(m_plen[26:18]),
        .tm_gnt(m_gnt[2]), .tm_valid(m_valid[2]), .tm_ready(m_ready[2]),
        .tm_data(m_data[23:16]),
        .st_req(m_req[3]), .st_type(m_type[31:24]), .st_flags(m_flags[31:24]),
        .st_nch(m_nch[63:48]), .st_tcap(m_tcap[127:96]), .st_plen(m_plen[35:27]),
        .st_gnt(m_gnt[3]), .st_valid(m_valid[3]), .st_ready(m_ready[3]),
        .st_data(m_data[31:24]),
        .ack_off(ack_off), .bf_from(bf_from), .bf_to(bf_to), .bf_pending(), .q_pending(),
        .q_from(q_from), .q_to(q_to), .backfill_lost(backfill_lost), .n_ranges(n_ranges),
        .n_replaced(n_replaced), .n_clipped(n_clipped), .n_sess(n_sess),
        .n_sess_err(n_sess_err), .n_ignored(n_ignored), .state(sc_state));

    // ---------------- card ----------------
    // With the session lost (sd_drain) the writer takes nothing more; reader B's
    // bytes are thrown away so that it can finish its record and stop.
    assign rdb_ready = sd_d_ready || sd_drain;

    sd_spi_writer #(.CLK_HZ(SD_MS_HZ), .INIT_DIV(SD_INIT_DIV), .FAST_DIV(SD_FAST_DIV)) u_sd (
        .clk(clk), .rst_n(rst_n_sd), .sd_sclk(sd_sclk), .sd_mosi(sd_mosi), .sd_miso(sd_miso),
        .sd_cs_n(sd_cs_n), .sd_cd_n(sd_cd_n ^ sd_cd_inv), .enable(sd_enable),
        .init_go(sd_init_go), .sess_start(sess_start), .sess_stop(sess_stop),
        .sector_load(sd_sector_load), .sector_in(sd_sector_in),
        .sess_s0_off(sess_s0_off), .sess_unix_s(sess_unix_s), .tick(tick),
        .d_valid(rdb_valid && !sd_drain), .d_ready(sd_d_ready), .d_data(rdb_data),
        .card_present(sd_card_present), .init_ok(sd_init_ok), .is_sdhc(sd_is_sdhc),
        .busy(sd_busy), .sess_open(sd_sess_open), .err_code(sd_err_code),
        .next_sector(sd_next_sector), .sectors_written(sd_sectors_written),
        .max_busy_ticks(sd_max_busy_ticks));

    assign sd_oe = sd_enable;

    // ---------------- register block ----------------
    rev1_regs u_regs (
        .clk(clk), .rst_n(rst_n_regs),
        .ext_wr(ext_wr), .ext_rd(ext_rd), .ext_addr(ext_addr), .ext_wdata(ext_wdata),
        .ext_ack(ext_ack), .ext_rdata(ext_rdata),
        .stream_en(stream_en), .bc_en(bc_en), .port_ovr_en(port_ovr_en), .port_ovr(port_ovr),
        .clr_counters(clr_counters), .clr_emg(clr_emg), .codec_en(codec_en),
        .key_interval(key_interval), .active_port(active_port), .link_pin(link_pin),
        .link_busy(link_busy), .emg_overruns(emg_overruns), .emg_keyframes(emg_keyframes),
        .emg_raw_fallbacks(emg_raw_fallbacks), .emg_seq(emg_seq),
        .psram_fast(psram_fast), .psram_rd_phase(psram_rd_phase),
        .ring_ovr_en(ring_ovr_en), .ring_ovr(ring_ovr), .ring_ready(ring_ready),
        .ring_tested(ring_tested), .ring_half(ring_half), .psram_init_done(psram_init_done),
        .psram_chip_ok(psram_chip_ok), .ring_chips(ring_chips),
        .ring_test_fail(ring_test_fail), .ring_bytes_log2(ring_bytes_log2),
        .rda_busy(rda_busy), .rdb_busy(rdb_busy),
        .psram_id0(psram_id[23:0]), .psram_id1(psram_id[47:24]),
        .wr_done_off(wr_done_off), .oldest_off(oldest_off), .ring_drops(ring_drops),
        .rda_cur(rda_cur), .rda_lost(rda_lost), .rdb_cur(rdb_cur), .rdb_lost(rdb_lost),
        .xfer_recs(xfer_recs), .xfer_fixed(xfer_fixed), .qspi_div(qspi_div),
        .xfer_timeout(xfer_timeout), .xfers_sent(xfers_sent), .recs_live(recs_live),
        .recs_backfill(recs_backfill), .live_drops(live_drops), .bytes_sent(bytes_sent),
        .bc_msgs_good(bc_msgs_good), .bc_msgs_unknown(bc_msgs_unknown),
        .bc_err_crc(bc_err_crc[15:0]), .bc_err_frame(bc_err_frame[15:0]),
        .sd_enable(sd_enable), .sd_cd_inv(sd_cd_inv), .sd_init_go(sd_init_go),
        .sd_sector_load(sd_sector_load), .sd_sector_in(sd_sector_in),
        .sd_card_present(sd_card_present), .sd_init_ok(sd_init_ok), .sd_is_sdhc(sd_is_sdhc),
        .sd_busy(sd_busy), .sd_sess_open(sd_sess_open), .sd_err_code(sd_err_code),
        .sd_next_sector(sd_next_sector), .sd_sectors_written(sd_sectors_written),
        .sd_max_busy_ticks(sd_max_busy_ticks),
        .imu_en(imu_en), .mag_en(mag_en), .imu_clkin_en(imu_clkin_en),
        .sens_init_go(sens_init_go), .imu_period(imu_period), .mag_period(mag_period),
        .sens_wd_ticks(sens_wd_ticks), .pt_wdata(pt_wdata), .pt_reg(pt_reg),
        .pt_dev(pt_dev), .pt_read(pt_read), .pt_go(pt_go), .imu_id(imu_id),
        .mag_id(mag_id), .pt_rdata(pt_rdata), .imu_id_ok(imu_id_ok), .mag_id_ok(mag_id_ok),
        .sens_init_done(sens_init_done), .pt_busy(pt_busy), .imu_count(imu_count),
        .mag_count(mag_count), .sens_overruns(sens_overruns[15:0]),
        .sens_timeouts(sens_timeouts[15:0]),
        .link_src(link_src), .link_pin_inv(link_pin_inv), .sd_mode(sd_mode), .rng_go(rng_go),
        .spill_ticks(spill_ticks), .status_period(status_period), .rng_from(rng_from),
        .rng_to(rng_to), .sc_state(sc_state), .ack_off(ack_off), .bf_from(bf_from),
        .bf_to(bf_to), .q_from(q_from), .q_to(q_to), .backfill_lost(backfill_lost),
        .n_ranges(n_ranges[15:0]), .n_ignored(n_ignored[15:0]),
        .n_clipped(n_clipped[15:0]), .n_replaced(n_replaced[15:0]),
        .n_sess(n_sess[15:0]), .n_sess_err(n_sess_err[15:0]));

    // ---------------- sample timer and the version-2 counters ----------------
    // As in rx_top: both sources ignore `start` while busy, so a start due then
    // is not issued but counted.
    reg [31:0] tmr;

    always @(posedge clk) begin
        if (!rst_n_front) begin
            tmr      <= 32'd0;
            start    <= 1'b0;
            ov_reg   <= 32'd0;
            q_dgrams <= 32'd0;
            q_stalls <= 32'd0;
        end else begin
            start <= 1'b0;
            if (!run) begin
                tmr <= 32'd0;
            end else if ((tmr + 32'd1) >= sample_period) begin
                tmr <= 32'd0;
                if (!src_busy) start  <= 1'b1;
                else           ov_reg <= ov_reg + 32'd1;
            end else begin
                tmr <= tmr + 32'd1;
            end

            if (xfer_pulse) q_dgrams <= q_dgrams + 32'd1;
            if (link_en && link_busy && !esp_ready_s) q_stalls <= q_stalls + 32'd1;

            if (clear_stb) begin
                ov_reg   <= 32'd0;
                q_dgrams <= 32'd0;
                q_stalls <= 32'd0;
            end
        end
    end

    // ---------------- link check (CONTRACTS.md section 6) ----------------
    // spi_master holds sweep cycle 34's words in link_words when it strobes, so
    // the compare reads registers. Each lane's error count saturates rather
    // than wraps: a wrapped count would read as a healthy link.
    localparam logic [15:0] MARK_A = 16'h0035, MARK_B = 16'h003A;

    wire ok0a = (sm_link_words[15:0]  == MARK_A);
    wire ok0b = (sm_link_words[31:16] == MARK_B);
    wire ok1a = (sm_link_words[47:32] == MARK_A);
    wire ok1b = (sm_link_words[63:48] == MARK_B);
    reg  link_good_r;

    always @(posedge clk) begin
        if (!rst_n_front || clear_stb) begin
            spi_cycles  <= 32'd0;
            link_checks <= 32'd0;
            link_last0  <= 32'd0;
            link_last1  <= 32'd0;
            lerr0a      <= 16'd0;
            lerr0b      <= 16'd0;
            lerr1a      <= 16'd0;
            lerr1b      <= 16'd0;
            link_good_r <= 1'b0;
        end else begin
            if (sm_cycle) spi_cycles <= spi_cycles + 32'd1;
            if (sm_link_stb) begin
                link_checks <= link_checks + 32'd1;
                link_last0  <= sm_link_words[31:0];
                link_last1  <= sm_link_words[63:32];
                link_good_r <= ok0a && ok0b && ok1a && ok1b;
                if (!ok0a && lerr0a != 16'hFFFF) lerr0a <= lerr0a + 16'd1;
                if (!ok0b && lerr0b != 16'hFFFF) lerr0b <= lerr0b + 16'd1;
                if (!ok1a && lerr1a != 16'hFFFF) lerr1a <= lerr1a + 16'd1;
                if (!ok1b && lerr1b != 16'hFFFF) lerr1b <= lerr1b + 16'd1;
            end
        end
    end

    // ---------------- MISO monitor ----------------
    // The MISO pins are asynchronous to this clock, so they are synchronised
    // before anything counts them. CS is delayed by the same two clocks, so
    // "while CS was low" means the same stretch of the MISO waveform.
    (* ASYNC_REG = "TRUE" *) reg [1:0] m0_sync, m1_sync;
    reg [1:0] m_prev;
    reg [1:0] cs_dly;
    wire      cs_low = !cs_dly[1];

    assign miso_now = {m1_sync[1], m0_sync[1]};

    always @(posedge clk) begin
        m0_sync <= {m0_sync[0], miso0};
        m1_sync <= {m1_sync[0], miso1};
        m_prev  <= miso_now;
        cs_dly  <= rst_n_front ? {cs_dly[0], spi_cs_n} : 2'b11;
        if (!rst_n_front || clear_stb) begin
            miso_seen   <= 4'd0;
            miso_edges0 <= 32'd0;
            miso_edges1 <= 32'd0;
        end else if (cs_low) begin
            if (!miso_now[0]) miso_seen[0] <= 1'b1;
            if ( miso_now[0]) miso_seen[1] <= 1'b1;
            if (!miso_now[1]) miso_seen[2] <= 1'b1;
            if ( miso_now[1]) miso_seen[3] <= 1'b1;
            if (miso_now[0] != m_prev[0]) miso_edges0 <= miso_edges0 + 32'd1;
            if (miso_now[1] != m_prev[1]) miso_edges1 <= miso_edges1 + 32'd1;
        end
    end

    // no sweeps in pattern mode, so nothing to fail
    assign link_fail = !mode[2] && !link_good_r;

endmodule

`default_nettype wire
