`default_nettype none
//
// Rev1 register block: registers 40..7F, on the extension bus of ctrl_regs
// (DESIGN.md section 7). Every setting of the Rev1 modules is a plain output
// port and every status is a plain input port, so no other module decodes an
// address. The map, the reset values and docs/rev1/REGISTERS.md all come from
// tools/rev1/gen_rev1_regs.py; the constants are in rev1_regs_map.svh, and the
// port list below is checked against that table by the script's --check.
//
// BUS TIMING. ctrl_regs raises ext_rd or ext_wr for one clock and samples the
// answer on the next, with no wait state. So ext_ack and ext_rdata are flip-
// flops loaded on the edge that ends the strobe clock, and the read path is
// address flip-flop, 64-to-1 multiplexer, ext_rdata flip-flop. Settings and
// strobes of one write reach their ports in the same clock: sens_reader and
// sd_spi_writer rely on that.
//
// Status is not registered on the way in: it comes from flip-flops of this clock
// domain, or from a few gates after them (ring_top.oldest_off, bits of
// stream_ctrl.state, sd_spi_writer.busy), and a read takes the value of the one
// clock of ext_rd. Every status input must be in the 96 MHz domain.
//
// WIRING (ports not listed connect to the port of the same name):
//   stream_en        stream_ctrl.enable, link_tx.enable
//   bc_*             backchan_rx enable, msgs_good, msgs_unknown,
//                    err_crc[15:0], err_frame[15:0]
//   port_ovr_en, port_ovr, active_port
//                    port_sel ovr_en, ovr_port, active_port (board top)
//   clr_counters     ORed with ctrl_regs.clear_counters_stb: ring_top.clear,
//                    stream_ctrl.clear, backchan_rx.clear
//   clr_emg          ORed with ctrl_regs.clear_counters_stb: emg_stage.clear.
//                    Never rec_mux.seq_clr, which emg_stage.seq_clr drives
//   codec_en, key_interval
//                    emg_stage; its flag_codec stays 0
//   link_pin         sdio_d[2] after a two-flop synchroniser; the same net as
//                    stream_ctrl.link_pin
//   psram_*          psram_qpi fast, rd_phase, init_done, chip_ok;
//                    psram_id0/1 = chip_id[23:0], chip_id[47:24]
//   ring_ovr_en, ring_ovr
//                    ring_top chips_ovr_en, chips_ovr
//   sd_enable        sd_spi_writer.enable and stream_ctrl.sd_enable
//   sd_cd_inv        sd_spi_writer.sd_cd_n = pad ^ sd_cd_inv
//   sd_*             sd_spi_writer, same name without sd_ (sd_init_ok and
//                    sd_busy are init_ok and busy)
//   sens_*           sens_reader init_go, wd_ticks, init_done,
//                    overruns[15:0], timeouts[15:0]
//   sc_state         stream_ctrl.state
//   n_*              stream_ctrl, bits [15:0]
//
module rev1_regs (
    input  wire        clk,                 // 96 MHz
    input  wire        rst_n,               // synchronous, active low

    // extension bus, from ctrl_regs
    input  wire        ext_wr,              // one clock: write ext_wdata to ext_addr
    input  wire        ext_rd,              // one clock: read ext_addr
    input  wire [7:0]  ext_addr,            // 40 to 7F
    input  wire [31:0] ext_wdata,
    output reg         ext_ack,             // the clock after the strobe: 1 = accepted
    output reg  [31:0] ext_rdata,           // valid with ext_ack after a read

    // ---- core and EMG ----
    output wire        stream_en,           // 40[0]
    output wire        bc_en,               // 40[1]
    output wire        port_ovr_en,         // 40[4]
    output wire [1:0]  port_ovr,            // 40[6:5]
    output reg         clr_counters,        // 40[8] strobe
    output reg         clr_emg,             // 40[9] strobe
    output wire        codec_en,            // 41[0]
    output wire [15:0] key_interval,        // 41[31:16] reset 256, samples per keyframe
    input  wire [1:0]  active_port,         // 42[1:0]
    input  wire        link_pin,            // 42[4]
    input  wire        link_busy,           // 42[5]
    input  wire [31:0] emg_overruns,        // 43
    input  wire [31:0] emg_keyframes,       // 44
    input  wire [31:0] emg_raw_fallbacks,   // 45
    input  wire [31:0] emg_seq,             // 46

    // ---- ring memory ----
    output wire        psram_fast,          // 48[0]
    output wire [3:0]  psram_rd_phase,      // 48[7:4] reset 3
    output wire        ring_ovr_en,         // 48[8]
    output wire [1:0]  ring_ovr,            // 48[13:12] reset 3
    input  wire        ring_ready,          // 49[0]
    input  wire        ring_tested,         // 49[1]
    input  wire        ring_half,           // 49[2]
    input  wire        psram_init_done,     // 49[3]
    input  wire [1:0]  psram_chip_ok,       // 49[5:4]
    input  wire [1:0]  ring_chips,          // 49[7:6]
    input  wire [1:0]  ring_test_fail,      // 49[9:8]
    input  wire [4:0]  ring_bytes_log2,     // 49[16:12]
    input  wire        rda_busy,            // 49[20]
    input  wire        rdb_busy,            // 49[21]
    input  wire [23:0] psram_id0,           // 4A[23:0]
    input  wire [23:0] psram_id1,           // 4B[23:0]
    input  wire [31:0] wr_done_off,         // 4C
    input  wire [31:0] oldest_off,          // 4D
    input  wire [31:0] ring_drops,          // 4E
    input  wire [31:0] rda_cur,             // 4F
    input  wire [31:0] rda_lost,            // 50
    input  wire [31:0] rdb_cur,             // 51
    input  wire [31:0] rdb_lost,            // 52

    // ---- ESP link ----
    output wire [3:0]  xfer_recs,           // 54[3:0] reset 5, at least 1
    output wire        xfer_fixed,          // 54[4]
    output wire [7:0]  qspi_div,            // 54[15:8] reset 6, at least 2
    output wire [31:0] xfer_timeout,        // 55 reset 480000 ticks
    input  wire [31:0] xfers_sent,          // 56
    input  wire [31:0] recs_live,           // 57
    input  wire [31:0] recs_backfill,       // 58
    input  wire [31:0] live_drops,          // 59
    input  wire [31:0] bytes_sent,          // 5A
    input  wire [31:0] bc_msgs_good,        // 5B
    input  wire [31:0] bc_msgs_unknown,     // 5C
    input  wire [15:0] bc_err_crc,          // 5D[15:0]
    input  wire [15:0] bc_err_frame,        // 5D[31:16]

    // ---- card ----
    output wire        sd_enable,           // 5F[0]
    output wire        sd_cd_inv,           // 5F[1]
    output reg         sd_init_go,          // 5F[8] strobe
    output reg         sd_sector_load,      // 5F[9] strobe
    output wire [31:0] sd_sector_in,        // 60 reset 2048
    input  wire        sd_card_present,     // 61[0]
    input  wire        sd_init_ok,          // 61[1]
    input  wire        sd_is_sdhc,          // 61[2]
    input  wire        sd_busy,             // 61[3]
    input  wire        sd_sess_open,        // 61[4]
    input  wire [7:0]  sd_err_code,         // 61[15:8]
    input  wire [31:0] sd_next_sector,      // 62
    input  wire [31:0] sd_sectors_written,  // 63
    input  wire [31:0] sd_max_busy_ticks,   // 64

    // ---- sensors ----
    output wire        imu_en,              // 66[0]
    output wire        mag_en,              // 66[1]
    output wire        imu_clkin_en,        // 66[2]
    output reg         sens_init_go,        // 66[8] strobe
    output wire [31:0] imu_period,          // 67
    output wire [31:0] mag_period,          // 68
    output wire [31:0] sens_wd_ticks,       // 69 reset 4800000 ticks
    output wire [7:0]  pt_wdata,            // 6A[7:0]
    output wire [7:0]  pt_reg,              // 6A[15:8]
    output wire        pt_dev,              // 6A[16]
    output wire        pt_read,             // 6A[17]
    output reg         pt_go,               // 6A[24] strobe
    input  wire [7:0]  imu_id,              // 6B[7:0]
    input  wire [7:0]  mag_id,              // 6B[15:8]
    input  wire [7:0]  pt_rdata,            // 6B[23:16]
    input  wire        imu_id_ok,           // 6B[24]
    input  wire        mag_id_ok,           // 6B[25]
    input  wire        sens_init_done,      // 6B[26]
    input  wire        pt_busy,             // 6B[27]
    input  wire [31:0] imu_count,           // 6C
    input  wire [31:0] mag_count,           // 6D
    input  wire [15:0] sens_overruns,       // 6E[15:0]
    input  wire [15:0] sens_timeouts,       // 6E[31:16]

    // ---- stream_ctrl ----
    output wire [1:0]  link_src,            // 70[1:0]
    output wire        link_pin_inv,        // 70[2]
    output wire [1:0]  sd_mode,             // 70[5:4]
    output reg         rng_go,              // 70[8] strobe
    output wire [31:0] spill_ticks,         // 71 reset 96000000 ticks
    output wire [31:0] status_period,       // 72
    output wire [31:0] rng_from,            // 73
    output wire [31:0] rng_to,              // 74
    input  wire [31:0] sc_state,            // 75
    input  wire [31:0] ack_off,             // 76
    input  wire [31:0] bf_from,             // 77
    input  wire [31:0] bf_to,               // 78
    input  wire [31:0] q_from,              // 79
    input  wire [31:0] q_to,                // 7A
    input  wire [31:0] backfill_lost,       // 7B
    input  wire [15:0] n_ranges,            // 7C[15:0]
    input  wire [15:0] n_ignored,           // 7C[31:16]
    input  wire [15:0] n_clipped,           // 7D[15:0]
    input  wire [15:0] n_replaced,          // 7D[31:16]
    input  wire [15:0] n_sess,              // 7E[15:0]
    input  wire [15:0] n_sess_err           // 7E[31:16]
);

    `include "rev1_regs_map.svh"

    // ------------------------------------------------------- the RW registers
    // Only setting bits are ever stored (WM_*), so the rest of each word is a
    // constant 0 and synthesis removes it.
    reg [31:0] r_core_ctrl, r_emg_ctrl, r_ring_ctrl, r_link_ctrl, r_xfer_timeout;
    reg [31:0] r_sd_ctrl, r_sd_sector_in;
    reg [31:0] r_sens_ctrl, r_imu_period, r_mag_period, r_sens_wd, r_sens_pt;
    reg [31:0] r_sc_ctrl, r_spill_ticks, r_status_period, r_rng_from, r_rng_to;

    assign stream_en      = r_core_ctrl[F_CORE_CTRL_STREAM_EN];
    assign bc_en          = r_core_ctrl[F_CORE_CTRL_BC_EN];
    assign port_ovr_en    = r_core_ctrl[F_CORE_CTRL_PORT_OVR_EN];
    assign port_ovr       = r_core_ctrl[F_CORE_CTRL_PORT_OVR +: 2];
    assign codec_en       = r_emg_ctrl[F_EMG_CTRL_CODEC_EN];
    assign key_interval   = r_emg_ctrl[F_EMG_CTRL_KEY_INTERVAL +: 16];

    assign psram_fast     = r_ring_ctrl[F_RING_CTRL_PSRAM_FAST];
    assign psram_rd_phase = r_ring_ctrl[F_RING_CTRL_PSRAM_RD_PHASE +: 4];
    assign ring_ovr_en    = r_ring_ctrl[F_RING_CTRL_RING_OVR_EN];
    assign ring_ovr       = r_ring_ctrl[F_RING_CTRL_RING_OVR +: 2];

    assign xfer_recs      = r_link_ctrl[F_LINK_CTRL_XFER_RECS +: 4];
    assign xfer_fixed     = r_link_ctrl[F_LINK_CTRL_XFER_FIXED];
    assign qspi_div       = r_link_ctrl[F_LINK_CTRL_QSPI_DIV +: 8];
    assign xfer_timeout   = r_xfer_timeout;

    assign sd_enable      = r_sd_ctrl[F_SD_CTRL_SD_ENABLE];
    assign sd_cd_inv      = r_sd_ctrl[F_SD_CTRL_SD_CD_INV];
    assign sd_sector_in   = r_sd_sector_in;

    assign imu_en         = r_sens_ctrl[F_SENS_CTRL_IMU_EN];
    assign mag_en         = r_sens_ctrl[F_SENS_CTRL_MAG_EN];
    assign imu_clkin_en   = r_sens_ctrl[F_SENS_CTRL_IMU_CLKIN_EN];
    assign imu_period     = r_imu_period;
    assign mag_period     = r_mag_period;
    assign sens_wd_ticks  = r_sens_wd;
    assign pt_wdata       = r_sens_pt[F_SENS_PT_PT_WDATA +: 8];
    assign pt_reg         = r_sens_pt[F_SENS_PT_PT_REG +: 8];
    assign pt_dev         = r_sens_pt[F_SENS_PT_PT_DEV];
    assign pt_read        = r_sens_pt[F_SENS_PT_PT_READ];

    assign link_src       = r_sc_ctrl[F_SC_CTRL_LINK_SRC +: 2];
    assign link_pin_inv   = r_sc_ctrl[F_SC_CTRL_LINK_PIN_INV];
    assign sd_mode        = r_sc_ctrl[F_SC_CTRL_SD_MODE +: 2];
    assign spill_ticks    = r_spill_ticks;
    assign status_period  = r_status_period;
    assign rng_from       = r_rng_from;
    assign rng_to         = r_rng_to;

    // ----------------------------------------------------------- the RO words
    wire [31:0] v_core_stat = (32'(active_port) << F_CORE_STAT_ACTIVE_PORT)
                            | (32'(link_pin)    << F_CORE_STAT_LINK_PIN)
                            | (32'(link_busy)   << F_CORE_STAT_LINK_BUSY);
    wire [31:0] v_ring_stat = (32'(ring_ready)      << F_RING_STAT_RING_READY)
                            | (32'(ring_tested)     << F_RING_STAT_RING_TESTED)
                            | (32'(ring_half)       << F_RING_STAT_RING_HALF)
                            | (32'(psram_init_done) << F_RING_STAT_PSRAM_INIT_DONE)
                            | (32'(psram_chip_ok)   << F_RING_STAT_PSRAM_CHIP_OK)
                            | (32'(ring_chips)      << F_RING_STAT_RING_CHIPS)
                            | (32'(ring_test_fail)  << F_RING_STAT_RING_TEST_FAIL)
                            | (32'(ring_bytes_log2) << F_RING_STAT_RING_BYTES_LOG2)
                            | (32'(rda_busy)        << F_RING_STAT_RDA_BUSY)
                            | (32'(rdb_busy)        << F_RING_STAT_RDB_BUSY);
    wire [31:0] v_psram_id0 = 32'(psram_id0) << F_PSRAM_ID0_PSRAM_ID0;
    wire [31:0] v_psram_id1 = 32'(psram_id1) << F_PSRAM_ID1_PSRAM_ID1;
    wire [31:0] v_bc_errs   = (32'(bc_err_crc)   << F_BC_ERRS_BC_ERR_CRC)
                            | (32'(bc_err_frame) << F_BC_ERRS_BC_ERR_FRAME);
    wire [31:0] v_sd_stat   = (32'(sd_card_present) << F_SD_STAT_SD_CARD_PRESENT)
                            | (32'(sd_init_ok)      << F_SD_STAT_SD_INIT_OK)
                            | (32'(sd_is_sdhc)      << F_SD_STAT_SD_IS_SDHC)
                            | (32'(sd_busy)         << F_SD_STAT_SD_BUSY)
                            | (32'(sd_sess_open)    << F_SD_STAT_SD_SESS_OPEN)
                            | (32'(sd_err_code)     << F_SD_STAT_SD_ERR_CODE);
    wire [31:0] v_sens_stat = (32'(imu_id)         << F_SENS_STAT_IMU_ID)
                            | (32'(mag_id)         << F_SENS_STAT_MAG_ID)
                            | (32'(pt_rdata)       << F_SENS_STAT_PT_RDATA)
                            | (32'(imu_id_ok)      << F_SENS_STAT_IMU_ID_OK)
                            | (32'(mag_id_ok)      << F_SENS_STAT_MAG_ID_OK)
                            | (32'(sens_init_done) << F_SENS_STAT_SENS_INIT_DONE)
                            | (32'(pt_busy)        << F_SENS_STAT_PT_BUSY);
    wire [31:0] v_sens_errs   = (32'(sens_overruns) << F_SENS_ERRS_SENS_OVERRUNS)
                              | (32'(sens_timeouts) << F_SENS_ERRS_SENS_TIMEOUTS);
    wire [31:0] v_sc_ranges   = (32'(n_ranges)  << F_SC_RANGES_N_RANGES)
                              | (32'(n_ignored) << F_SC_RANGES_N_IGNORED);
    wire [31:0] v_sc_cuts     = (32'(n_clipped)  << F_SC_CUTS_N_CLIPPED)
                              | (32'(n_replaced) << F_SC_CUTS_N_REPLACED);
    wire [31:0] v_sc_sessions = (32'(n_sess)     << F_SC_SESSIONS_N_SESS)
                              | (32'(n_sess_err) << F_SC_SESSIONS_N_SESS_ERR);

    // ------------------------------------------------------- read multiplexer
    reg [31:0] rdata;
    reg        hit;         // the address is in the map
    reg        whit;        // and is writable

    always_comb begin
        rdata = 32'd0;
        hit   = 1'b1;
        whit  = 1'b0;
        case (ext_addr)
            A_CORE_CTRL:     begin rdata = r_core_ctrl;     whit = 1'b1; end
            A_EMG_CTRL:      begin rdata = r_emg_ctrl;      whit = 1'b1; end
            A_CORE_STAT:     rdata = v_core_stat;
            A_EMG_OVERRUNS:  rdata = emg_overruns;
            A_EMG_KEYFRAMES: rdata = emg_keyframes;
            A_EMG_FALLBACKS: rdata = emg_raw_fallbacks;
            A_EMG_SEQ:       rdata = emg_seq;

            A_RING_CTRL:     begin rdata = r_ring_ctrl;     whit = 1'b1; end
            A_RING_STAT:     rdata = v_ring_stat;
            A_PSRAM_ID0:     rdata = v_psram_id0;
            A_PSRAM_ID1:     rdata = v_psram_id1;
            A_WR_DONE_OFF:   rdata = wr_done_off;
            A_OLDEST_OFF:    rdata = oldest_off;
            A_RING_DROPS:    rdata = ring_drops;
            A_RDA_CUR:       rdata = rda_cur;
            A_RDA_LOST:      rdata = rda_lost;
            A_RDB_CUR:       rdata = rdb_cur;
            A_RDB_LOST:      rdata = rdb_lost;

            A_LINK_CTRL:     begin rdata = r_link_ctrl;     whit = 1'b1; end
            A_XFER_TIMEOUT:  begin rdata = r_xfer_timeout;  whit = 1'b1; end
            A_XFERS_SENT:    rdata = xfers_sent;
            A_RECS_LIVE:     rdata = recs_live;
            A_RECS_BACKFILL: rdata = recs_backfill;
            A_LIVE_DROPS:    rdata = live_drops;
            A_BYTES_SENT:    rdata = bytes_sent;
            A_BC_GOOD:       rdata = bc_msgs_good;
            A_BC_UNKNOWN:    rdata = bc_msgs_unknown;
            A_BC_ERRS:       rdata = v_bc_errs;

            A_SD_CTRL:       begin rdata = r_sd_ctrl;       whit = 1'b1; end
            A_SD_SECTOR_IN:  begin rdata = r_sd_sector_in;  whit = 1'b1; end
            A_SD_STAT:       rdata = v_sd_stat;
            A_SD_NEXT_SECTOR: rdata = sd_next_sector;
            A_SD_WRITTEN:    rdata = sd_sectors_written;
            A_SD_MAX_BUSY:   rdata = sd_max_busy_ticks;

            A_SENS_CTRL:     begin rdata = r_sens_ctrl;     whit = 1'b1; end
            A_IMU_PERIOD:    begin rdata = r_imu_period;    whit = 1'b1; end
            A_MAG_PERIOD:    begin rdata = r_mag_period;    whit = 1'b1; end
            A_SENS_WD:       begin rdata = r_sens_wd;       whit = 1'b1; end
            A_SENS_PT:       begin rdata = r_sens_pt;       whit = 1'b1; end
            A_SENS_STAT:     rdata = v_sens_stat;
            A_IMU_COUNT:     rdata = imu_count;
            A_MAG_COUNT:     rdata = mag_count;
            A_SENS_ERRS:     rdata = v_sens_errs;

            A_SC_CTRL:       begin rdata = r_sc_ctrl;       whit = 1'b1; end
            A_SPILL_TICKS:   begin rdata = r_spill_ticks;   whit = 1'b1; end
            A_STATUS_PERIOD: begin rdata = r_status_period; whit = 1'b1; end
            A_RNG_FROM:      begin rdata = r_rng_from;      whit = 1'b1; end
            A_RNG_TO:        begin rdata = r_rng_to;        whit = 1'b1; end
            A_SC_STATE:      rdata = sc_state;
            A_ACK_OFF:       rdata = ack_off;
            A_BF_FROM:       rdata = bf_from;
            A_BF_TO:         rdata = bf_to;
            A_Q_FROM:        rdata = q_from;
            A_Q_TO:          rdata = q_to;
            A_BACKFILL_LOST: rdata = backfill_lost;
            A_SC_RANGES:     rdata = v_sc_ranges;
            A_SC_CUTS:       rdata = v_sc_cuts;
            A_SC_SESSIONS:   rdata = v_sc_sessions;

            default:         hit = 1'b0;
        endcase
    end

    // ------------------------------------------------------- answer and write
    always_ff @(posedge clk) begin
        ext_ack        <= 1'b0;
        ext_rdata      <= rdata;
        clr_counters   <= 1'b0;
        clr_emg        <= 1'b0;
        sd_init_go     <= 1'b0;
        sd_sector_load <= 1'b0;
        sens_init_go   <= 1'b0;
        pt_go          <= 1'b0;
        rng_go         <= 1'b0;

        if (!rst_n) begin
            ext_rdata       <= 32'd0;
            r_core_ctrl     <= RST_CORE_CTRL;
            r_emg_ctrl      <= RST_EMG_CTRL;
            r_ring_ctrl     <= RST_RING_CTRL;
            r_link_ctrl     <= RST_LINK_CTRL;
            r_xfer_timeout  <= RST_XFER_TIMEOUT;
            r_sd_ctrl       <= RST_SD_CTRL;
            r_sd_sector_in  <= RST_SD_SECTOR_IN;
            r_sens_ctrl     <= RST_SENS_CTRL;
            r_imu_period    <= RST_IMU_PERIOD;
            r_mag_period    <= RST_MAG_PERIOD;
            r_sens_wd       <= RST_SENS_WD;
            r_sens_pt       <= RST_SENS_PT;
            r_sc_ctrl       <= RST_SC_CTRL;
            r_spill_ticks   <= RST_SPILL_TICKS;
            r_status_period <= RST_STATUS_PERIOD;
            r_rng_from      <= RST_RNG_FROM;
            r_rng_to        <= RST_RNG_TO;
        end else begin
            ext_ack <= (ext_rd && hit) || (ext_wr && whit);
            if (ext_wr) begin
                case (ext_addr)
                    A_CORE_CTRL: begin
                        r_core_ctrl  <= ext_wdata & WM_CORE_CTRL;
                        clr_counters <= ext_wdata[F_CORE_CTRL_CLR_COUNTERS];
                        clr_emg      <= ext_wdata[F_CORE_CTRL_CLR_EMG];
                    end
                    A_EMG_CTRL:  r_emg_ctrl  <= ext_wdata & WM_EMG_CTRL;
                    A_RING_CTRL: r_ring_ctrl <= ext_wdata & WM_RING_CTRL;
                    A_LINK_CTRL: begin
                        r_link_ctrl <= ext_wdata & WM_LINK_CTRL;
                        if (ext_wdata[F_LINK_CTRL_XFER_RECS +: 4] < 4'(MIN_LINK_CTRL_XFER_RECS))
                            r_link_ctrl[F_LINK_CTRL_XFER_RECS +: 4] <= 4'(MIN_LINK_CTRL_XFER_RECS);
                        if (ext_wdata[F_LINK_CTRL_QSPI_DIV +: 8] < 8'(MIN_LINK_CTRL_QSPI_DIV))
                            r_link_ctrl[F_LINK_CTRL_QSPI_DIV +: 8] <= 8'(MIN_LINK_CTRL_QSPI_DIV);
                    end
                    A_XFER_TIMEOUT: r_xfer_timeout <= ext_wdata & WM_XFER_TIMEOUT;
                    A_SD_CTRL: begin
                        r_sd_ctrl      <= ext_wdata & WM_SD_CTRL;
                        sd_init_go     <= ext_wdata[F_SD_CTRL_SD_INIT_GO];
                        sd_sector_load <= ext_wdata[F_SD_CTRL_SD_SECTOR_LOAD];
                    end
                    A_SD_SECTOR_IN: r_sd_sector_in <= ext_wdata & WM_SD_SECTOR_IN;
                    A_SENS_CTRL: begin
                        r_sens_ctrl  <= ext_wdata & WM_SENS_CTRL;
                        sens_init_go <= ext_wdata[F_SENS_CTRL_SENS_INIT_GO];
                    end
                    A_IMU_PERIOD: r_imu_period <= ext_wdata & WM_IMU_PERIOD;
                    A_MAG_PERIOD: r_mag_period <= ext_wdata & WM_MAG_PERIOD;
                    A_SENS_WD:    r_sens_wd    <= ext_wdata & WM_SENS_WD;
                    A_SENS_PT: begin
                        r_sens_pt <= ext_wdata & WM_SENS_PT;
                        pt_go     <= ext_wdata[F_SENS_PT_PT_GO];
                    end
                    A_SC_CTRL: begin
                        r_sc_ctrl <= ext_wdata & WM_SC_CTRL;
                        rng_go    <= ext_wdata[F_SC_CTRL_RNG_GO];
                    end
                    A_SPILL_TICKS:   r_spill_ticks   <= ext_wdata & WM_SPILL_TICKS;
                    A_STATUS_PERIOD: r_status_period <= ext_wdata & WM_STATUS_PERIOD;
                    A_RNG_FROM:      r_rng_from      <= ext_wdata & WM_RNG_FROM;
                    A_RNG_TO:        r_rng_to        <= ext_wdata & WM_RNG_TO;
                    default: ;
                endcase
            end
        end
    end

endmodule
`default_nettype wire
