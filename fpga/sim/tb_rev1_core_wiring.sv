// ============================================================================
// tb_rev1_core_wiring.sv -- every connection inside rev1_core, one by one.
// ----------------------------------------------------------------------------
// The core holds almost no logic; what can go wrong is wiring, and a swapped
// pair of 32-bit nets compiles without a word. Most status values are zero and
// most settings at reset in the end-to-end scenarios, so a wrong net passes
// there. Here each source (a module's output, a core register, a core input)
// is forced to two values in turn, and every destination must follow it:
//
//   swapped, tied or left open  the destination does not follow one of the two
//
// The forces are made and undone between two clock edges, so no flip-flop ever
// takes a forced value and one row cannot disturb the next. The few places
// where the core does combine or delay something are checked by value, after
// the table. No outside device is modelled and nothing is sent; the end-to-end
// bench (tb_rev1_core.sv) covers what the modules then do.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

// DST must follow SRC (`WIRE), or the given expression of it (`WIRE_AS)
`define WIRE_AS(DST, SRC, EXPR) \
    begin \
        @(negedge clk); \
        saved = SRC; \
        force SRC = PAT_A; #1; if (DST !== (EXPR)) miss(`"DST`"); \
        force SRC = PAT_B; #1; if (DST !== (EXPR)) miss(`"DST`"); \
        force SRC = saved; #1; release SRC; \
        rows = rows + 1; \
    end
`define WIRE(DST, SRC) `WIRE_AS(DST, SRC, SRC)

module tb_rev1_core_wiring;

    localparam int EXPECTED_CHECKS = 15;
    localparam int EXPECTED_ROWS   = 324;

    localparam [127:0] PAT_A = 128'hA5C3_1E87_5A3C_96E1_C3A5_871E_3C5A_E169;
    localparam [127:0] PAT_B = ~PAT_A;

    integer checks = 0, errors = 0, rows = 0, misses = 0;

    task chk(input cond, input [8*48-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s  at %0t", name, $time); end
        end
    endtask

    task miss(input [8*64-1:0] name);
        begin
            misses = misses + 1;
            $display("  not connected as meant: %0s", name);
        end
    endtask

    // one check per group of rows
    task group(input [8*48-1:0] name);
        begin
            chk(misses == 0, name);
            misses = 0;
        end
    endtask

    reg clk = 1'b0;
    always #5.21 clk = ~clk;

    // ---------------- the core, its inputs driven by hand ----------------
    reg         rst_n = 1'b0;
    reg         uart_rx_i = 1'b1;
    reg         miso0 = 1'b0, miso1 = 1'b0;
    reg  [1:0]  active_port = 2'd0;
    reg         esp_ready = 1'b0;
    reg  [3:1]  sdio_d = 3'b001;
    reg  [3:0]  buf_dq_in = 4'h0;
    reg         sd_miso = 1'b1, sd_cd_n = 1'b1;
    reg         imu_miso = 1'b0, mag_miso = 1'b0, imu_int1 = 1'b0, mag_int = 1'b0;

    wire        uart_tx_o, spi_cs_n, spi_sclk, spi_mosi, port_ovr_en;
    wire [1:0]  port_ovr, buf_cs_n;
    wire        qspi_sclk, qspi_cs_n, qspi_dq_oe, buf_sclk, buf_dq_oe;
    wire [3:0]  qspi_dq_out, buf_dq_out;
    wire        sd_sclk, sd_mosi, sd_cs_n, sd_oe;
    wire        sens_sclk, sens_mosi, imu_cs_n, mag_cs_n, imu_sync_o, imu_sync_oe;
    wire        run_o, link_fail, xfer_pulse;
    wire [31:0] mode_o;

    rev1_core #(.HAS_EMU(1'b1)) dut (
        .clk(clk), .rst_n(rst_n), .uart_rx_i(uart_rx_i), .uart_tx_o(uart_tx_o),
        .spi_cs_n(spi_cs_n), .spi_sclk(spi_sclk), .spi_mosi(spi_mosi),
        .miso0(miso0), .miso1(miso1),
        .port_ovr_en(port_ovr_en), .port_ovr(port_ovr), .active_port(active_port),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n), .qspi_dq_out(qspi_dq_out),
        .qspi_dq_oe(qspi_dq_oe), .esp_ready(esp_ready), .sdio_d(sdio_d),
        .buf_sclk(buf_sclk), .buf_cs_n(buf_cs_n), .buf_dq_out(buf_dq_out),
        .buf_dq_oe(buf_dq_oe), .buf_dq_in(buf_dq_in),
        .sd_sclk(sd_sclk), .sd_mosi(sd_mosi), .sd_cs_n(sd_cs_n), .sd_oe(sd_oe),
        .sd_miso(sd_miso), .sd_cd_n(sd_cd_n),
        .sens_sclk(sens_sclk), .sens_mosi(sens_mosi), .imu_cs_n(imu_cs_n),
        .mag_cs_n(mag_cs_n), .imu_miso(imu_miso), .mag_miso(mag_miso),
        .imu_int1(imu_int1), .mag_int(mag_int), .imu_sync_o(imu_sync_o),
        .imu_sync_oe(imu_sync_oe),
        .run_o(run_o), .link_fail(link_fail), .xfer_pulse(xfer_pulse), .mode_o(mode_o));

    reg [127:0] saved;

    // ---------------- the table ----------------
    // settings: from the register block to the module that acts on them
    task settings;
        begin
            `WIRE(dut.port_ovr_en,             dut.u_regs.port_ovr_en)
            `WIRE(dut.port_ovr,                dut.u_regs.port_ovr)
            `WIRE(dut.u_link.enable,           dut.u_regs.stream_en)
            `WIRE(dut.u_sc.enable,             dut.u_regs.stream_en)
            `WIRE(dut.u_bc.enable,             dut.u_regs.bc_en)
            `WIRE(dut.u_emg.codec_en,          dut.u_regs.codec_en)
            `WIRE(dut.u_emg.key_interval,      dut.u_regs.key_interval)
            `WIRE(dut.u_psram.fast,            dut.u_regs.psram_fast)
            `WIRE(dut.u_psram.rd_phase,        dut.u_regs.psram_rd_phase)
            `WIRE(dut.u_ring.chips_ovr_en,     dut.u_regs.ring_ovr_en)
            `WIRE(dut.u_ring.chips_ovr,        dut.u_regs.ring_ovr)
            `WIRE(dut.u_link.xfer_recs,        dut.u_regs.xfer_recs)
            `WIRE(dut.u_link.xfer_fixed,       dut.u_regs.xfer_fixed)
            `WIRE(dut.u_link.qspi_div,         dut.u_regs.qspi_div)
            `WIRE(dut.u_link.xfer_timeout,     dut.u_regs.xfer_timeout)
            `WIRE(dut.u_sd.enable,             dut.u_regs.sd_enable)
            `WIRE(dut.u_sc.sd_enable,          dut.u_regs.sd_enable)
            `WIRE(dut.sd_oe,                   dut.u_regs.sd_enable)
            `WIRE(dut.u_sd.init_go,            dut.u_regs.sd_init_go)
            `WIRE(dut.u_sd.sector_load,        dut.u_regs.sd_sector_load)
            `WIRE(dut.u_sd.sector_in,          dut.u_regs.sd_sector_in)
            `WIRE(dut.u_sens.imu_en,           dut.u_regs.imu_en)
            `WIRE(dut.u_sens.mag_en,           dut.u_regs.mag_en)
            `WIRE(dut.u_sens.imu_clkin_en,     dut.u_regs.imu_clkin_en)
            `WIRE(dut.u_sens.init_go,          dut.u_regs.sens_init_go)
            `WIRE(dut.u_sens.imu_period,       dut.u_regs.imu_period)
            `WIRE(dut.u_sens.mag_period,       dut.u_regs.mag_period)
            `WIRE(dut.u_sens.wd_ticks,         dut.u_regs.sens_wd_ticks)
            `WIRE(dut.u_sens.pt_go,            dut.u_regs.pt_go)
            `WIRE(dut.u_sens.pt_dev,           dut.u_regs.pt_dev)
            `WIRE(dut.u_sens.pt_read,          dut.u_regs.pt_read)
            `WIRE(dut.u_sens.pt_reg,           dut.u_regs.pt_reg)
            `WIRE(dut.u_sens.pt_wdata,         dut.u_regs.pt_wdata)
            `WIRE(dut.u_sc.link_src,           dut.u_regs.link_src)
            `WIRE(dut.u_sc.link_pin_inv,       dut.u_regs.link_pin_inv)
            `WIRE(dut.u_sc.sd_mode,            dut.u_regs.sd_mode)
            `WIRE(dut.u_sc.spill_ticks,        dut.u_regs.spill_ticks)
            `WIRE(dut.u_sc.status_period,      dut.u_regs.status_period)
            `WIRE(dut.u_sc.rng_go,             dut.u_regs.rng_go)
            `WIRE(dut.u_sc.rng_from,           dut.u_regs.rng_from)
            `WIRE(dut.u_sc.rng_to,             dut.u_regs.rng_to)
        end
    endtask

    // status: from the module that knows it to the register block
    task status;
        begin
            `WIRE(dut.u_regs.active_port,      active_port)
            `WIRE(dut.u_regs.link_busy,        dut.u_link.busy)
            `WIRE(dut.u_regs.emg_overruns,     dut.u_emg.emg_overruns)
            `WIRE(dut.u_regs.emg_keyframes,    dut.u_emg.emg_keyframes)
            `WIRE(dut.u_regs.emg_raw_fallbacks, dut.u_emg.emg_raw_fallbacks)
            `WIRE(dut.u_regs.emg_seq,          dut.u_mux.emg_seq)
            `WIRE(dut.u_regs.ring_ready,       dut.u_ring.ring_ready)
            `WIRE(dut.u_regs.ring_tested,      dut.u_ring.ring_tested)
            `WIRE(dut.u_regs.ring_half,        dut.u_ring.ring_half)
            `WIRE(dut.u_regs.ring_chips,       dut.u_ring.ring_chips)
            `WIRE(dut.u_regs.ring_test_fail,   dut.u_ring.ring_test_fail)
            `WIRE(dut.u_regs.ring_bytes_log2,  dut.u_ring.ring_bytes_log2)
            `WIRE(dut.u_regs.psram_init_done,  dut.u_psram.init_done)
            `WIRE(dut.u_regs.psram_chip_ok,    dut.u_psram.chip_ok)
            `WIRE_AS(dut.u_regs.psram_id0,     dut.u_psram.chip_id, dut.u_psram.chip_id[23:0])
            `WIRE_AS(dut.u_regs.psram_id1,     dut.u_psram.chip_id, dut.u_psram.chip_id[47:24])
            `WIRE(dut.u_regs.rda_busy,         dut.u_ring.rda_busy)
            `WIRE(dut.u_regs.rdb_busy,         dut.u_ring.rdb_busy)
            `WIRE(dut.u_regs.wr_done_off,      dut.u_ring.wr_done_off)
            `WIRE(dut.u_regs.oldest_off,       dut.u_ring.oldest_off)
            `WIRE(dut.u_regs.ring_drops,       dut.u_ring.ring_drops)
            `WIRE(dut.u_regs.rda_cur,          dut.u_ring.rda_cur)
            `WIRE(dut.u_regs.rda_lost,         dut.u_ring.rda_lost)
            `WIRE(dut.u_regs.rdb_cur,          dut.u_ring.rdb_cur)
            `WIRE(dut.u_regs.rdb_lost,         dut.u_ring.rdb_lost)
            `WIRE(dut.u_regs.xfers_sent,       dut.u_link.xfers_sent)
            `WIRE(dut.u_regs.recs_live,        dut.u_link.recs_live)
            `WIRE(dut.u_regs.recs_backfill,    dut.u_link.recs_backfill)
            `WIRE(dut.u_regs.live_drops,       dut.u_link.live_drops)
            `WIRE(dut.u_regs.bytes_sent,       dut.u_link.bytes_sent)
            `WIRE(dut.u_regs.bc_msgs_good,     dut.u_bc.msgs_good)
            `WIRE(dut.u_regs.bc_msgs_unknown,  dut.u_bc.msgs_unknown)
            `WIRE_AS(dut.u_regs.bc_err_crc,    dut.u_bc.err_crc, dut.u_bc.err_crc[15:0])
            `WIRE_AS(dut.u_regs.bc_err_frame,  dut.u_bc.err_frame, dut.u_bc.err_frame[15:0])
            `WIRE(dut.u_regs.sd_card_present,  dut.u_sd.card_present)
            `WIRE(dut.u_regs.sd_init_ok,       dut.u_sd.init_ok)
            `WIRE(dut.u_regs.sd_is_sdhc,       dut.u_sd.is_sdhc)
            `WIRE(dut.u_regs.sd_busy,          dut.u_sd.busy)
            `WIRE(dut.u_regs.sd_sess_open,     dut.u_sd.sess_open)
            `WIRE(dut.u_regs.sd_err_code,      dut.u_sd.err_code)
            `WIRE(dut.u_regs.sd_next_sector,   dut.u_sd.next_sector)
            `WIRE(dut.u_regs.sd_sectors_written, dut.u_sd.sectors_written)
            `WIRE(dut.u_regs.sd_max_busy_ticks, dut.u_sd.max_busy_ticks)
            `WIRE(dut.u_regs.imu_id,           dut.u_sens.imu_id)
            `WIRE(dut.u_regs.mag_id,           dut.u_sens.mag_id)
            `WIRE(dut.u_regs.pt_rdata,         dut.u_sens.pt_rdata)
            `WIRE(dut.u_regs.imu_id_ok,        dut.u_sens.imu_id_ok)
            `WIRE(dut.u_regs.mag_id_ok,        dut.u_sens.mag_id_ok)
            `WIRE(dut.u_regs.sens_init_done,   dut.u_sens.init_done)
            `WIRE(dut.u_regs.pt_busy,          dut.u_sens.pt_busy)
            `WIRE(dut.u_regs.imu_count,        dut.u_sens.imu_count)
            `WIRE(dut.u_regs.mag_count,        dut.u_sens.mag_count)
            `WIRE_AS(dut.u_regs.sens_overruns, dut.u_sens.overruns, dut.u_sens.overruns[15:0])
            `WIRE_AS(dut.u_regs.sens_timeouts, dut.u_sens.timeouts, dut.u_sens.timeouts[15:0])
            `WIRE(dut.u_regs.sc_state,         dut.u_sc.state)
            `WIRE(dut.u_regs.ack_off,          dut.u_sc.ack_off)
            `WIRE(dut.u_regs.bf_from,          dut.u_sc.bf_from)
            `WIRE(dut.u_regs.bf_to,            dut.u_sc.bf_to)
            `WIRE(dut.u_regs.q_from,           dut.u_sc.q_from)
            `WIRE(dut.u_regs.q_to,             dut.u_sc.q_to)
            `WIRE(dut.u_regs.backfill_lost,    dut.u_sc.backfill_lost)
            `WIRE_AS(dut.u_regs.n_ranges,      dut.u_sc.n_ranges, dut.u_sc.n_ranges[15:0])
            `WIRE_AS(dut.u_regs.n_ignored,     dut.u_sc.n_ignored, dut.u_sc.n_ignored[15:0])
            `WIRE_AS(dut.u_regs.n_clipped,     dut.u_sc.n_clipped, dut.u_sc.n_clipped[15:0])
            `WIRE_AS(dut.u_regs.n_replaced,    dut.u_sc.n_replaced, dut.u_sc.n_replaced[15:0])
            `WIRE_AS(dut.u_regs.n_sess,        dut.u_sc.n_sess, dut.u_sc.n_sess[15:0])
            `WIRE_AS(dut.u_regs.n_sess_err,    dut.u_sc.n_sess_err, dut.u_sc.n_sess_err[15:0])
        end
    endtask

    // policy: what stream_ctrl hears and whom it tells
    task policy;
        begin
            `WIRE(dut.u_sc.tick,               dut.tick)
            `WIRE(dut.u_sc.ack_stb,            dut.u_bc.ack_stb)
            `WIRE(dut.u_sc.ack_msg_off,        dut.u_bc.ack_off)
            `WIRE(dut.u_sc.range_stb,          dut.u_bc.range_stb)
            `WIRE(dut.u_sc.range_from,         dut.u_bc.range_from)
            `WIRE(dut.u_sc.range_to,           dut.u_bc.range_to)
            `WIRE(dut.u_sc.time_stb,           dut.u_bc.time_stb)
            `WIRE(dut.u_sc.time_unix_s,        dut.u_bc.time_unix_s)
            `WIRE(dut.u_sc.time_ms,            dut.u_bc.time_ms)
            `WIRE(dut.u_sc.time_tick,          dut.u_bc.time_tick)
            `WIRE(dut.u_sc.link_stb,           dut.u_bc.link_stb)
            `WIRE(dut.u_sc.link_state,         dut.u_bc.link_state)
            `WIRE(dut.u_link.link_en,          dut.u_sc.link_en)
            `WIRE(dut.u_sc.drop_off,           dut.u_link.drop_off)
            `WIRE(dut.u_sc.drop_len,           dut.u_link.drop_len)
            `WIRE(dut.u_sc.ring_tested,        dut.u_ring.ring_tested)
            `WIRE(dut.u_sc.ring_ready,         dut.u_ring.ring_ready)
            `WIRE(dut.u_sc.ring_chips,         dut.u_ring.ring_chips)
            `WIRE(dut.u_sc.ring_half,          dut.u_ring.ring_half)
            `WIRE(dut.u_sc.ring_test_fail,     dut.u_ring.ring_test_fail)
            `WIRE(dut.u_sc.wr_done_off,        dut.u_ring.wr_done_off)
            `WIRE(dut.u_sc.oldest_off,         dut.u_ring.oldest_off)
            `WIRE(dut.u_ring.rda_start,        dut.u_sc.rda_start)
            `WIRE(dut.u_ring.rda_from,         dut.u_sc.rda_from)
            `WIRE(dut.u_ring.rda_to,           dut.u_sc.rda_to)
            `WIRE(dut.u_ring.rda_stop,         dut.u_sc.rda_stop)
            `WIRE(dut.u_sc.rda_done,           dut.u_ring.rda_done)
            `WIRE(dut.u_sc.rda_cur,            dut.u_ring.rda_cur)
            `WIRE(dut.u_sc.rda_skip,           dut.u_ring.rda_skip)
            `WIRE(dut.u_sc.rda_skip_from,      dut.u_ring.rda_skip_from)
            `WIRE(dut.u_sc.rda_skip_to,        dut.u_ring.rda_skip_to)
            `WIRE(dut.u_ring.rdb_start,        dut.u_sc.rdb_start)
            `WIRE(dut.u_ring.rdb_from,         dut.u_sc.rdb_from)
            `WIRE(dut.u_ring.rdb_stop,         dut.u_sc.rdb_stop)
            `WIRE(dut.u_sc.rdb_busy,           dut.u_ring.rdb_busy)
            `WIRE(dut.u_sc.rdb_done,           dut.u_ring.rdb_done)
            `WIRE(dut.u_sc.rdb_cur,            dut.u_ring.rdb_cur)
            `WIRE(dut.u_sc.card_present,       dut.u_sd.card_present)
            `WIRE(dut.u_sc.sd_init_ok,         dut.u_sd.init_ok)
            `WIRE(dut.u_sc.sd_busy,            dut.u_sd.busy)
            `WIRE(dut.u_sc.sess_open,          dut.u_sd.sess_open)
            `WIRE(dut.u_sc.sd_err,             dut.u_sd.err_code)
            `WIRE(dut.u_sd.sess_start,         dut.u_sc.sess_start)
            `WIRE(dut.u_sd.sess_stop,          dut.u_sc.sess_stop)
            `WIRE(dut.u_sd.sess_s0_off,        dut.u_sc.sess_s0_off)
            `WIRE(dut.u_sd.sess_unix_s,        dut.u_sc.sess_unix_s)
            // the counters of other modules that STATUS reports
            `WIRE(dut.u_sc.live_drops,         dut.u_link.live_drops)
            `WIRE(dut.u_sc.ring_drops,         dut.u_ring.ring_drops)
            `WIRE(dut.u_sc.sd_sector,          dut.u_sd.next_sector)
            `WIRE(dut.u_sc.emg_overruns,       dut.u_emg.emg_overruns)
            `WIRE(dut.u_sc.emg_seq,            dut.u_mux.emg_seq)
        end
    endtask

    // the record path, the time stamps and the memory port
    task records;
        begin
            `WIRE(dut.u_emg.tick,              dut.tick)
            `WIRE(dut.u_sens.tick,             dut.tick)
            `WIRE(dut.u_link.tick,             dut.tick)
            `WIRE(dut.u_bc.tick,               dut.tick)
            `WIRE(dut.u_sd.tick,               dut.tick)
            `WIRE(dut.u_mux.seq_clr,           dut.u_emg.seq_clr)
            `WIRE(dut.u_mux.s_req[0],          dut.u_emg.s_req)
            `WIRE(dut.u_mux.s_req[1],          dut.u_sens.s_req)
            `WIRE(dut.u_mux.s_req[2],          dut.u_sc.tm_req)
            `WIRE(dut.u_mux.s_req[3],          dut.u_sc.st_req)
            `WIRE(dut.u_mux.s_type[7:0],       dut.u_emg.s_type)
            `WIRE(dut.u_mux.s_type[15:8],      dut.u_sens.s_type)
            `WIRE(dut.u_mux.s_type[23:16],     dut.u_sc.tm_type)
            `WIRE(dut.u_mux.s_type[31:24],     dut.u_sc.st_type)
            `WIRE(dut.u_mux.s_flags[7:0],      dut.u_emg.s_flags)
            `WIRE(dut.u_mux.s_flags[15:8],     dut.u_sens.s_flags)
            `WIRE(dut.u_mux.s_flags[23:16],    dut.u_sc.tm_flags)
            `WIRE(dut.u_mux.s_flags[31:24],    dut.u_sc.st_flags)
            `WIRE(dut.u_mux.s_nch[15:0],       dut.u_emg.s_nch)
            `WIRE(dut.u_mux.s_nch[31:16],      dut.u_sens.s_nch)
            `WIRE(dut.u_mux.s_nch[47:32],      dut.u_sc.tm_nch)
            `WIRE(dut.u_mux.s_nch[63:48],      dut.u_sc.st_nch)
            `WIRE(dut.u_mux.s_tcap[31:0],      dut.u_emg.s_tcap)
            `WIRE(dut.u_mux.s_tcap[63:32],     dut.u_sens.s_tcap)
            `WIRE(dut.u_mux.s_tcap[95:64],     dut.u_sc.tm_tcap)
            `WIRE(dut.u_mux.s_tcap[127:96],    dut.u_sc.st_tcap)
            `WIRE(dut.u_mux.s_plen[8:0],       dut.u_emg.s_plen)
            `WIRE(dut.u_mux.s_plen[17:9],      dut.u_sens.s_plen)
            `WIRE(dut.u_mux.s_plen[26:18],     dut.u_sc.tm_plen)
            `WIRE(dut.u_mux.s_plen[35:27],     dut.u_sc.st_plen)
            `WIRE(dut.u_mux.s_valid[0],        dut.u_emg.s_valid)
            `WIRE(dut.u_mux.s_valid[1],        dut.u_sens.s_valid)
            `WIRE(dut.u_mux.s_valid[2],        dut.u_sc.tm_valid)
            `WIRE(dut.u_mux.s_valid[3],        dut.u_sc.st_valid)
            `WIRE(dut.u_mux.s_data[7:0],       dut.u_emg.s_data)
            `WIRE(dut.u_mux.s_data[15:8],      dut.u_sens.s_data)
            `WIRE(dut.u_mux.s_data[23:16],     dut.u_sc.tm_data)
            `WIRE(dut.u_mux.s_data[31:24],     dut.u_sc.st_data)
            `WIRE_AS(dut.u_emg.s_gnt,          dut.u_mux.s_gnt, dut.u_mux.s_gnt[0])
            `WIRE_AS(dut.u_sens.s_gnt,         dut.u_mux.s_gnt, dut.u_mux.s_gnt[1])
            `WIRE_AS(dut.u_sc.tm_gnt,          dut.u_mux.s_gnt, dut.u_mux.s_gnt[2])
            `WIRE_AS(dut.u_sc.st_gnt,          dut.u_mux.s_gnt, dut.u_mux.s_gnt[3])
            `WIRE_AS(dut.u_emg.s_ready,        dut.u_mux.s_ready, dut.u_mux.s_ready[0])
            `WIRE_AS(dut.u_sens.s_ready,       dut.u_mux.s_ready, dut.u_mux.s_ready[1])
            `WIRE_AS(dut.u_sc.tm_ready,        dut.u_mux.s_ready, dut.u_mux.s_ready[2])
            `WIRE_AS(dut.u_sc.st_ready,        dut.u_mux.s_ready, dut.u_mux.s_ready[3])
            `WIRE(dut.u_ring.prs_valid,        dut.u_mux.prs_valid)
            `WIRE(dut.u_ring.prs_data,         dut.u_mux.prs_data)
            `WIRE(dut.u_ring.prs_sop,          dut.u_mux.prs_sop)
            `WIRE(dut.u_ring.prs_eop,          dut.u_mux.prs_eop)
            `WIRE(dut.u_ring.prs_len,          dut.u_mux.prs_len)
            `WIRE(dut.u_ring.prs_off,          dut.u_mux.prs_off)
            `WIRE(dut.u_link.prs_valid,        dut.u_mux.prs_valid)
            `WIRE(dut.u_link.prs_data,         dut.u_mux.prs_data)
            `WIRE(dut.u_link.prs_sop,          dut.u_mux.prs_sop)
            `WIRE(dut.u_link.prs_eop,          dut.u_mux.prs_eop)
            `WIRE(dut.u_link.prs_len,          dut.u_mux.prs_len)
            `WIRE(dut.u_link.prs_off,          dut.u_mux.prs_off)
            `WIRE(dut.u_link.bf_valid,         dut.u_ring.rda_valid)
            `WIRE(dut.u_link.bf_data,          dut.u_ring.rda_data)
            `WIRE(dut.u_link.bf_sop,           dut.u_ring.rda_sop)
            `WIRE(dut.u_link.bf_eop,           dut.u_ring.rda_eop)
            `WIRE(dut.u_link.bf_len,           dut.u_ring.rda_len)
            `WIRE(dut.u_ring.rda_ready,        dut.u_link.bf_ready)
            `WIRE(dut.u_sd.d_data,             dut.u_ring.rdb_data)
            `WIRE(dut.u_ring.init_done,        dut.u_psram.init_done)
            `WIRE(dut.u_ring.chip_ok,          dut.u_psram.chip_ok)
            `WIRE(dut.u_ring.chip_id,          dut.u_psram.chip_id)
            `WIRE(dut.u_psram.req,             dut.u_ring.b_req)
            `WIRE(dut.u_psram.we,              dut.u_ring.b_we)
            `WIRE(dut.u_psram.chip,            dut.u_ring.b_chip)
            `WIRE(dut.u_psram.addr,            dut.u_ring.b_addr)
            `WIRE(dut.u_psram.len,             dut.u_ring.b_len)
            `WIRE(dut.u_psram.wdata,           dut.u_ring.b_wdata)
            `WIRE(dut.u_ring.b_gnt,            dut.u_psram.gnt)
            `WIRE(dut.u_ring.b_wpop,           dut.u_psram.wpop)
            `WIRE(dut.u_ring.b_rdata,          dut.u_psram.rdata)
            `WIRE(dut.u_ring.b_rvalid,         dut.u_psram.rvalid)
            `WIRE(dut.u_ring.b_done,           dut.u_psram.done)
        end
    endtask

    // the control front: registers 00 to 2B, the sources, the diagnostics
    task front;
        begin
            `WIRE(dut.u_regs.ext_wr,           dut.u_ctrl.ext_wr)
            `WIRE(dut.u_regs.ext_rd,           dut.u_ctrl.ext_rd)
            `WIRE(dut.u_regs.ext_addr,         dut.u_ctrl.ext_addr)
            `WIRE(dut.u_regs.ext_wdata,        dut.u_ctrl.ext_wdata)
            `WIRE(dut.u_ctrl.ext_ack,          dut.u_regs.ext_ack)
            `WIRE(dut.u_ctrl.ext_rdata,        dut.u_regs.ext_rdata)
            `WIRE(dut.u_ctrl.rx_data,          dut.u_urx.data)
            `WIRE(dut.u_ctrl.rx_valid,         dut.u_urx.valid)
            `WIRE(dut.u_utx.data,              dut.u_ctrl.tx_data)
            `WIRE(dut.u_utx.send,              dut.u_ctrl.tx_send)
            `WIRE(dut.u_ctrl.tx_ready,         dut.u_utx.ready)
            `WIRE_AS(dut.u_spi.phase_select,   dut.u_ctrl.phase_select, dut.u_ctrl.phase_select[3:0])
            `WIRE_AS(dut.u_spi.spi_div,        dut.u_ctrl.spi_div, dut.u_ctrl.spi_div[3:0])
            `WIRE_AS(dut.u_emg.flag_realistic, dut.u_ctrl.mode, dut.u_ctrl.mode[0])
            `WIRE_AS(dut.u_pat.realistic,      dut.u_ctrl.mode, dut.u_ctrl.mode[0])
            `WIRE(dut.mode_o,                  dut.u_ctrl.mode)
            `WIRE_AS(dut.run_o,                dut.u_ctrl.ctrl, dut.u_ctrl.ctrl[0])
            `WIRE(dut.u_ctrl.frames,           dut.u_mux.emg_seq)
            `WIRE(dut.u_ctrl.dgrams,           dut.q_dgrams)
            `WIRE(dut.u_ctrl.stalls,           dut.q_stalls)
            `WIRE_AS(dut.u_ctrl.overruns,      dut.ov_reg, dut.ov_reg + dut.u_emg.emg_overruns)
            `WIRE_AS(dut.u_ctrl.overruns,      dut.u_emg.emg_overruns,
                     dut.ov_reg + dut.u_emg.emg_overruns)
            `WIRE_AS(dut.u_ctrl.caps,          dut.u_regs.qspi_div,
                     {8'd0, 8'd78, 7'd0, 1'b1, dut.u_regs.qspi_div})
            `WIRE(dut.u_ctrl.spi_cycles,       dut.spi_cycles)
            `WIRE(dut.u_ctrl.link_checks,      dut.link_checks)
            `WIRE(dut.u_ctrl.link_last0,       dut.link_last0)
            `WIRE(dut.u_ctrl.link_last1,       dut.link_last1)
            `WIRE_AS(dut.u_ctrl.link_err0[15:0],  dut.lerr0a, dut.lerr0a)
            `WIRE_AS(dut.u_ctrl.link_err0[31:16], dut.lerr0b, dut.lerr0b)
            `WIRE_AS(dut.u_ctrl.link_err1[15:0],  dut.lerr1a, dut.lerr1a)
            `WIRE_AS(dut.u_ctrl.link_err1[31:16], dut.lerr1b, dut.lerr1b)
            `WIRE(dut.u_ctrl.miso_edges0,      dut.miso_edges0)
            `WIRE(dut.u_ctrl.miso_edges1,      dut.miso_edges1)
            `WIRE_AS(dut.u_ctrl.miso_stat[3:0], dut.miso_seen, dut.miso_seen)
            `WIRE(dut.u_diag.ptr,              dut.u_ctrl.diag_ptr)
            `WIRE(dut.u_diag.cmd_we,           dut.u_ctrl.diag_cmd_we)
            `WIRE(dut.u_diag.cmd_wdata,        dut.u_ctrl.diag_cmd_wdata)
            `WIRE(dut.u_spi.diag_len,          dut.u_ctrl.diag_len)
            `WIRE(dut.u_ctrl.diag_cmd_rd,      dut.u_diag.cmd_rd)
            `WIRE_AS(dut.u_ctrl.diag_res0,     dut.u_diag.res_rd, dut.u_diag.res_rd[31:0])
            `WIRE_AS(dut.u_ctrl.diag_res1,     dut.u_diag.res_rd, dut.u_diag.res_rd[63:32])
            `WIRE(dut.u_ctrl.diag_raw0,        dut.u_diag.raw0_rd)
            `WIRE(dut.u_ctrl.diag_raw1,        dut.u_diag.raw1_rd)
            `WIRE_AS(dut.u_ctrl.diag_status[0], dut.u_spi.diag_busy, dut.u_spi.diag_busy)
            `WIRE_AS(dut.u_ctrl.diag_status[1], dut.diag_done_f, dut.diag_done_f)
            `WIRE_AS(dut.u_ctrl.diag_status[2], dut.diag_rejected, dut.diag_rejected)
            `WIRE(dut.u_diag.seq_addr,         dut.u_spi.diag_cmd_addr)
            `WIRE(dut.u_spi.diag_cmd,          dut.u_diag.seq_cmd)
            `WIRE(dut.u_diag.res_we,           dut.u_spi.diag_wr_en)
            `WIRE(dut.u_diag.res_waddr,        dut.u_spi.diag_wr_addr)
            `WIRE(dut.u_diag.res_wdata,        dut.u_spi.diag_wr_res)
            `WIRE(dut.u_diag.raw0_wdata,       dut.u_spi.diag_wr_raw0)
            `WIRE(dut.u_diag.raw1_wdata,       dut.u_spi.diag_wr_raw1)
        end
    endtask

    // the core's ports, to and from the module that owns the device
    task pins;
        begin
            `WIRE(dut.u_urx.rx,                uart_rx_i)
            `WIRE(dut.uart_tx_o,               dut.u_utx.tx)
            `WIRE(dut.spi_cs_n,                dut.u_spi.cs_n)
            `WIRE(dut.spi_sclk,                dut.u_spi.sclk)
            `WIRE(dut.spi_mosi,                dut.u_spi.mosi)
            `WIRE(dut.u_spi.miso0,             miso0)
            `WIRE(dut.u_spi.miso1,             miso1)
            `WIRE(dut.qspi_sclk,               dut.u_link.qspi_sclk)
            `WIRE(dut.qspi_cs_n,               dut.u_link.qspi_cs_n)
            `WIRE(dut.qspi_dq_out,             dut.u_link.qspi_dq_out)
            `WIRE(dut.qspi_dq_oe,              dut.u_link.qspi_dq_oe)
            `WIRE(dut.u_link.esp_ready,        esp_ready)
            `WIRE_AS(dut.u_bc.rx,              sdio_d, sdio_d[1])
            `WIRE(dut.xfer_pulse,              dut.u_link.xfer_pulse)
            `WIRE(dut.buf_sclk,                dut.u_psram.sclk)
            `WIRE(dut.buf_cs_n,                dut.u_psram.cs_n)
            `WIRE(dut.buf_dq_out,              dut.u_psram.dq_out)
            `WIRE(dut.buf_dq_oe,               dut.u_psram.dq_oe)
            `WIRE(dut.u_psram.dq_in,           buf_dq_in)
            `WIRE(dut.sd_sclk,                 dut.u_sd.sd_sclk)
            `WIRE(dut.sd_mosi,                 dut.u_sd.sd_mosi)
            `WIRE(dut.sd_cs_n,                 dut.u_sd.sd_cs_n)
            `WIRE(dut.u_sd.sd_miso,            sd_miso)
            `WIRE(dut.sens_sclk,               dut.u_sens.sens_sclk)
            `WIRE(dut.sens_mosi,               dut.u_sens.sens_mosi)
            `WIRE(dut.imu_cs_n,                dut.u_sens.imu_cs_n)
            `WIRE(dut.mag_cs_n,                dut.u_sens.mag_cs_n)
            `WIRE(dut.imu_sync_o,              dut.u_sens.imu_sync_o)
            `WIRE(dut.imu_sync_oe,             dut.u_sens.imu_sync_oe)
            `WIRE(dut.u_sens.imu_miso,         imu_miso)
            `WIRE(dut.u_sens.mag_miso,         mag_miso)
            `WIRE(dut.u_sens.imu_int1,         imu_int1)
            `WIRE(dut.u_sens.mag_int,          mag_int)
        end
    endtask

    // ---------------- what the core combines or delays ----------------
    integer v;
    reg     bad;
    reg     b0, b1, b2;               // the bits of v, as plain signals to force

    task combined;
        begin
            // the clear strobes: CTRL bit 1 does both, the register one each
            bad = 1'b0;
            for (v = 0; v < 8; v = v + 1) begin
                @(negedge clk);
                {b2, b1, b0} = v[2:0];
                force dut.u_ctrl.clear_counters_stb = b0;
                force dut.u_regs.clr_counters = b1;
                force dut.u_regs.clr_emg = b2;
                #1;
                if (dut.u_ring.clear !== (v[0] | v[1]) || dut.u_sc.clear !== (v[0] | v[1]) ||
                    dut.u_bc.clear !== (v[0] | v[1]) || dut.u_emg.clear !== (v[0] | v[2]))
                    bad = 1'b1;
                force dut.u_ctrl.clear_counters_stb = 1'b0;
                force dut.u_regs.clr_counters = 1'b0;
                force dut.u_regs.clr_emg = 1'b0;
                #1;
                release dut.u_ctrl.clear_counters_stb;
                release dut.u_regs.clr_counters;
                release dut.u_regs.clr_emg;
            end
            chk(!bad, "clear: ring, stream_ctrl, messages, EMG");

            // a lost card session drains reader B instead of the writer
            bad = 1'b0;
            for (v = 0; v < 8; v = v + 1) begin
                @(negedge clk);
                {b2, b1, b0} = v[2:0];
                force dut.u_sd.d_ready = b0;
                force dut.u_sc.sd_drain = b1;
                force dut.u_ring.rdb_valid = b2;
                #1;
                if (dut.u_ring.rdb_ready !== (v[0] | v[1]) ||
                    dut.u_sd.d_valid !== (v[2] & ~v[1])) bad = 1'b1;
                force dut.u_sd.d_ready = 1'b0;
                force dut.u_sc.sd_drain = 1'b0;
                force dut.u_ring.rdb_valid = 1'b0;
                #1;
                release dut.u_sd.d_ready;
                release dut.u_sc.sd_drain;
                release dut.u_ring.rdb_valid;
            end
            chk(!bad, "card: reader B's handshake and sd_drain");

            // drops count only while streaming; card-detect polarity
            bad = 1'b0;
            for (v = 0; v < 4; v = v + 1) begin
                @(negedge clk);
                {b2, b1, b0} = v[2:0];
                force dut.u_link.live_drop = b0;
                force dut.u_regs.stream_en = b1;
                force dut.u_regs.sd_cd_inv = b1;
                sd_cd_n = v[0];
                #1;
                if (dut.u_sc.live_drop !== (v[0] & v[1])) bad = 1'b1;
                if (dut.u_sd.sd_cd_n !== (v[0] ^ v[1])) bad = 1'b1;
                force dut.u_link.live_drop = 1'b0;
                force dut.u_regs.stream_en = 1'b0;
                force dut.u_regs.sd_cd_inv = 1'b0;
                #1;
                release dut.u_link.live_drop;
                release dut.u_regs.stream_en;
                release dut.u_regs.sd_cd_inv;
            end
            sd_cd_n = 1'b1;
            chk(!bad, "live_drop gated, card detect polarity");

            chk(dut.u_ring.rda_follow === 1'b0 && dut.u_ring.rdb_follow === 1'b1 &&
                dut.u_ring.rdb_to === 32'd0 && dut.u_emg.flag_codec === 1'b0,
                "tied inputs");

            // stopped: nothing may be producing records
            bad = 1'b0;
            for (v = 0; v < 6; v = v + 1) begin
                @(negedge clk);
                b0 = (v == 2);
                b1 = (v == 3);
                b2 = (v == 4);
                saved = (v == 1) ? 128'd1 : 128'd0;
                force dut.u_ctrl.ctrl = saved;
                force dut.u_regs.stream_en = b0;
                force dut.u_regs.imu_en = b1;
                force dut.u_regs.mag_en = b2;
                repeat (2) @(negedge clk);
                if (dut.u_ring.stopped !== (v == 0 || v == 5)) begin
                    bad = 1'b1;
                    $display("  stopped is %b in case %0d", dut.u_ring.stopped, v);
                end
            end
            release dut.u_ctrl.ctrl;
            release dut.u_regs.stream_en;
            release dut.u_regs.imu_en;
            release dut.u_regs.mag_en;
            chk(!bad, "stopped: run, stream_en, either sensor");

            // the two synchronisers of the core
            bad = 1'b0;
            for (v = 0; v < 4; v = v + 1) begin
                @(negedge clk);
                sdio_d[2] = v[0];
                esp_ready = v[1];
                repeat (3) @(negedge clk);
                if (dut.u_sc.link_pin !== v[0] || dut.u_regs.link_pin !== v[0]) bad = 1'b1;
                if (dut.u_sc.esp_ready !== v[1]) bad = 1'b1;
            end
            sdio_d[2] = 1'b0;
            esp_ready = 1'b0;
            chk(!bad, "link pin and ready line reach stream_ctrl");
        end
    endtask

    // every block's copy of the reset follows rst_n by one clock
    task resets(input level);
        begin
            @(negedge clk);
            rst_n = level;
            @(negedge clk);
            chk(dut.u_spi.rst_n === level && dut.u_pat.rst_n === level &&
                dut.u_emg.rst_n === level && dut.u_mux.rst_n === level &&
                dut.u_sens.rst_n === level && dut.u_ring.rst_n === level &&
                dut.u_psram.rst_n === level && dut.u_link.rst_n === level &&
                dut.u_bc.rst_n === level && dut.u_sc.rst_n === level &&
                dut.u_sd.rst_n === level && dut.u_regs.rst_n === level &&
                dut.u_ctrl.rst === !level && dut.u_urx.rst === !level &&
                dut.u_utx.rst === !level,
                level ? "reset: every block leaves it" : "reset: every block takes it");
        end
    endtask

    initial begin
        repeat (8) @(negedge clk);
        resets(1'b0);
        resets(1'b1);
        repeat (20) @(negedge clk);

        settings; group("settings reach their modules");
        status;   group("status reaches the register block");
        policy;   group("stream_ctrl, the messages and the readers");
        records;  group("record path, time base, memory port");
        front;    group("control front and diagnostics");
        pins;     group("core ports");
        combined;
        resets(1'b0);

        $display("    %0d connections", rows);
        if (rows != EXPECTED_ROWS) errors = errors + 1;
        $display("\n=== %0d error(s) over %0d checks ===", errors, checks);
        if (errors == 0 && checks == EXPECTED_CHECKS) begin
            $display("ALL CHECKS PASSED");
            $finish;
        end else begin
            $display("errors = %0d, checks = %0d of %0d, %0d of %0d connections",
                     errors, checks, EXPECTED_CHECKS, rows, EXPECTED_ROWS);
            $fatal(1, "checks failed");
        end
    end

    initial begin
        #1_000_000;
        $display("TIMEOUT");
        $fatal(1, "timeout");
    end

endmodule

`undef WIRE
`undef WIRE_AS
`default_nettype wire
