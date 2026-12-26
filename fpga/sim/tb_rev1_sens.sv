// ============================================================================
// tb_rev1_sens.sv -- sens_reader against the two chip models.
// ----------------------------------------------------------------------------
// What is checked, and why:
//
//   THE LISTS, transfer by transfer, with the time before each one. A wrong
//   value, order or wait on a real chip is silent: it just gives no data.
//
//   THE BUS RULES, clock by clock on the pads, independently of the models:
//   both chips share clock and data with their I2C pins, so MOSI may move only
//   a few clocks after a falling edge, and every half period, setup, hold and
//   chip-select gap has the length the design says.
//
//   EVERY RECORD: each payload byte against the sample number the chip model
//   says it returned, and t_cap against the clock in which the interrupt edge
//   reached the far side of the synchroniser, three clocks after the pin.
//
//   CONSERVATION: interrupt edges seen = records delivered + overruns.
//
// The board top puts one flip-flop on every pad; this bench does the same.
//
// WHAT IS SCALED, so the run is short: the script's waits (US_DIV = 4 instead
// of 96 clocks per microsecond, the models' demands scaled to match) and the
// sample periods (IMU 1 kHz / 4 = 250 us, magnetometer 100 Hz / 25 = 400 us,
// done inside the models). The bus dividers are the real ones.
// ============================================================================

`timescale 1ns/1ps
`default_nettype none

module tb_rev1_sens;

    localparam int  SCLK_DIV = 48;
    localparam int  MOSI_DLY = 4;
    localparam int  US_DIV   = 4;
    localparam real TSCALE   = 4.0 / 96.0;
    localparam real TCLK     = 10.418;
    localparam int  IMU_SPD  = 4;
    localparam int  MAG_SPD  = 25;
    localparam int  IMU_P    = 24000;      // clocks per IMU sample as scaled
    localparam int  MAG_P    = 38400;
    localparam int  EXPECT   = 83;
    integer         seed     = 20261225;

    integer errors = 0;
    integer checks = 0;

    task automatic chk(input cond, input [8*72-1:0] name);
        begin
            checks = checks + 1;
            if (cond === 1'b1) $display("  pass  %0s", name);
            else begin errors = errors + 1; $display("  FAIL  %0s  (@%0t)", name, $time); end
        end
    endtask

    reg clk = 1'b0;
    always #(TCLK/2.0) clk = ~clk;

    reg [31:0] tick = 32'h0001_0000;
    always @(posedge clk) tick <= tick + 32'd1;

    // ---- DUT ---------------------------------------------------------------
    reg         rst_n = 1'b0;
    reg         imu_en = 1'b0, mag_en = 1'b0, clkin = 1'b0, init_go = 1'b0;
    reg  [31:0] imu_period = 32'd0, mag_period = 32'd0, wd_ticks = 32'd0;
    reg         pt_go = 1'b0, pt_dev = 1'b0, pt_read = 1'b0;
    reg  [7:0]  pt_reg = 8'd0, pt_wdata = 8'd0;
    wire        pt_busy;
    wire [7:0]  pt_rdata;
    wire        s_req, s_valid;
    reg         s_gnt = 1'b0, s_ready = 1'b0;
    wire [7:0]  s_type, s_flags, s_data, imu_id, mag_id;
    wire [15:0] s_nch;
    wire [31:0] s_tcap, imu_count, mag_count, overruns, timeouts;
    wire [8:0]  s_plen;
    wire        imu_id_ok, mag_id_ok, init_done;

    wire d_sclk, d_mosi, d_imu_cs_n, d_mag_cs_n, d_sync_o, d_sync_oe;
    reg  p_sclk = 1'b1, p_mosi = 1'b0, p_imu_cs_n = 1'b1, p_mag_cs_n = 1'b1;
    reg  p_sync_o = 1'b0, p_sync_t = 1'b1;                  // pin 9: tri-state pad
    wire pin9 = p_sync_t ? 1'bz : p_sync_o;
    wire p_sync_oe = !p_sync_t;
    tri0 m_imu_miso, m_mag_miso, m_imu_int, m_mag_int;      // board pull-downs
    reg  p_imu_miso = 1'b0, p_mag_miso = 1'b0, p_imu_int = 1'b0, p_mag_int = 1'b0;

    always @(posedge clk) begin
        p_sclk     <= d_sclk;
        p_mosi     <= d_mosi;
        p_imu_cs_n <= d_imu_cs_n;
        p_mag_cs_n <= d_mag_cs_n;
        p_sync_o   <= d_sync_o;
        p_sync_t   <= ~d_sync_oe;
        p_imu_miso <= m_imu_miso;
        p_mag_miso <= m_mag_miso;
        p_imu_int  <= m_imu_int;
        p_mag_int  <= m_mag_int;
    end

    sens_reader #(.SCLK_DIV(SCLK_DIV), .US_DIV(US_DIV), .MOSI_DLY(MOSI_DLY)) dut (
        .clk(clk), .rst_n(rst_n),
        .sens_sclk(d_sclk), .sens_mosi(d_mosi), .imu_cs_n(d_imu_cs_n), .mag_cs_n(d_mag_cs_n),
        .imu_miso(p_imu_miso), .mag_miso(p_mag_miso),
        .imu_int1(p_imu_int), .mag_int(p_mag_int),
        .imu_sync_o(d_sync_o), .imu_sync_oe(d_sync_oe),
        .imu_en(imu_en), .mag_en(mag_en), .imu_clkin_en(clkin), .init_go(init_go),
        .imu_period(imu_period), .mag_period(mag_period), .wd_ticks(wd_ticks), .tick(tick),
        .pt_go(pt_go), .pt_dev(pt_dev), .pt_read(pt_read), .pt_reg(pt_reg), .pt_wdata(pt_wdata),
        .pt_busy(pt_busy), .pt_rdata(pt_rdata),
        .s_req(s_req), .s_type(s_type), .s_flags(s_flags), .s_nch(s_nch), .s_tcap(s_tcap),
        .s_plen(s_plen), .s_gnt(s_gnt), .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
        .imu_id(imu_id), .mag_id(mag_id), .imu_id_ok(imu_id_ok), .mag_id_ok(mag_id_ok),
        .init_done(init_done), .imu_count(imu_count), .mag_count(mag_count),
        .overruns(overruns), .timeouts(timeouts)
    );

    icm42688_model #(.TSCALE(TSCALE)) imu (
        .sclk(p_sclk), .mosi(p_mosi), .cs_n(p_imu_cs_n), .other_cs_n(p_mag_cs_n),
        .miso(m_imu_miso), .int1(m_imu_int), .sync_in(pin9));

    mmc5983_model #(.TSCALE(TSCALE)) mag (
        .sclk(p_sclk), .mosi(p_mosi), .cs_n(p_mag_cs_n), .other_cs_n(p_imu_cs_n),
        .miso(m_mag_miso), .int_o(m_mag_int));

    // ---- bus monitor on the pads ---------------------------------------------
    reg     mon_on = 1'b0;
    integer cyc = 0;
    integer both_low = 0, mosi_bad = 0, shape_bad = 0, sync_bad = 0, windows = 0;
    reg     q_sclk = 1'b1, q_mosi = 1'b0, q_sel = 1'b0, q_oe = 1'b0;
    integer oe_rises = 0, oe_falls = 0, oe_rise_nl = -1;   // log position when pin 9 was taken
    integer nl = 0;                                        // transfers logged
    integer c_sclk = 0, c_cs = 0, nfall = 0;

    task automatic shape(input ok, input [8*40-1:0] what);
        if (ok !== 1'b1) begin
            shape_bad = shape_bad + 1;
            if (shape_bad < 5) $display("  bus shape: %0s at cycle %0d", what, cyc);
        end
    endtask

    always @(posedge clk) begin : bus_mon
        reg sel;
        cyc = cyc + 1;
        sel = !p_imu_cs_n || !p_mag_cs_n;
        if (mon_on) begin
            if (!p_imu_cs_n && !p_mag_cs_n) both_low = both_low + 1;
            if (p_mosi !== q_mosi) begin
                if (p_sclk !== 1'b0 || q_sclk !== 1'b0) mosi_bad = mosi_bad + 1;
                else shape(cyc - c_sclk == MOSI_DLY, "MOSI delay after the falling edge");
            end
            if (sel && !q_sel) begin
                shape(p_sclk === 1'b1, "clock high at select");
                if (windows > 0) shape(cyc - c_cs >= 2 * SCLK_DIV, "select high time");
                c_cs = cyc; c_sclk = cyc; nfall = 0;
            end
            if (p_sclk !== q_sclk) begin
                shape(sel, "clock moved with no chip selected");
                shape(cyc - c_sclk == SCLK_DIV, "half period / setup");
                c_sclk = cyc;
                if (!p_sclk) nfall = nfall + 1;
            end
            if (!sel && q_sel) begin
                shape(cyc - c_sclk == SCLK_DIV, "hold after the last rising edge");
                shape(nfall > 0 && nfall % 8 == 0, "whole bytes");
                windows = windows + 1;
                c_cs = cyc;
            end
            if (!clkin && p_sync_o !== 1'b0) sync_bad = sync_bad + 1;
            if (p_sync_oe && !q_oe) begin oe_rises = oe_rises + 1; oe_rise_nl = nl; end
            if (!p_sync_oe && q_oe) oe_falls = oe_falls + 1;
        end
        q_sclk = p_sclk; q_mosi = p_mosi; q_sel = sel; q_oe = p_sync_oe;
    end

    // ---- interrupt edges, as the reader should see them ----------------------
    reg         t_meta_i = 0, t_sync_i = 0, t_prev_i = 0;
    reg         t_meta_m = 0, t_sync_m = 0, t_prev_m = 0;
    integer     ne_i = 0, ne_m = 0;                 // edges that count as triggers
    reg [31:0]  et_i [0:1023], et_m [0:1023];       // their expected t_cap
    integer     en_i [0:1023], en_m [0:1023];       // the sample that made them
    reg [31:0]  pin_t_i = 0, pin_t_m = 0;           // tick when the pin was first seen high
    integer     pin_n_i = 0, pin_n_m = 0;
    integer     lat_bad = 0;

    always @(posedge clk) begin
        if (m_imu_int === 1'b1 && p_imu_int === 1'b0) begin pin_t_i = tick; pin_n_i = imu.n; end
        if (m_mag_int === 1'b1 && p_mag_int === 1'b0) begin pin_t_m = tick; pin_n_m = mag.n; end
        if (t_sync_i && !t_prev_i && init_done === 1'b1 && imu_en && imu_period == 0) begin
            et_i[ne_i % 1024] = tick; en_i[ne_i % 1024] = pin_n_i; ne_i = ne_i + 1;
            if (tick - pin_t_i != 3) lat_bad = lat_bad + 1;
        end
        if (t_sync_m && !t_prev_m && init_done === 1'b1 && mag_en && mag_period == 0) begin
            et_m[ne_m % 1024] = tick; en_m[ne_m % 1024] = pin_n_m; ne_m = ne_m + 1;
            if (tick - pin_t_m != 3) lat_bad = lat_bad + 1;
        end
        t_meta_i <= p_imu_int; t_sync_i <= t_meta_i; t_prev_i <= t_sync_i;
        t_meta_m <= p_mag_int; t_sync_m <= t_meta_m; t_prev_m <= t_sync_m;
    end

    // ---- consumer: the far side of the record interface -----------------------
    reg     hold_gnt = 1'b0, hold_ready = 1'b0;
    integer gnt_max = 20, ready_pct = 100;
    integer gnt_wait = -1, nb = 0;
    reg     in_rec = 1'b0;
    reg [7:0]  pay [0:31];
    reg [31:0] h_tcap;
    reg [15:0] h_nch;
    reg [8:0]  h_plen;

    always @(negedge clk) begin
        s_gnt = 1'b0;
        if (!rst_n) begin
            gnt_wait = -1; s_ready = 1'b0;
        end else begin
            if (s_req === 1'b1 && !in_rec && !hold_gnt) begin
                if (gnt_wait < 0) gnt_wait = {$random(seed)} % (gnt_max + 1);
                if (gnt_wait == 0) s_gnt = 1'b1;
                gnt_wait = gnt_wait - 1;
            end
            s_ready = !hold_ready && ({$random(seed)} % 100 < ready_pct);
        end
    end

    // Records, and everything about them.
    integer    rec_i = 0, rec_m = 0;            // delivered
    integer    rec_bad = 0, hs_bad = 0;
    reg [31:0] last_tc_i = 0, last_tc_m = 0;
    reg [31:0] tc_i [0:1023], tc_m [0:1023];    // t_cap of every record
    reg        tc_is_edge_i [0:1023], tc_is_edge_m [0:1023];
    reg        q_req = 0, q_gnt = 0, q_valid = 0, q_ready = 0;
    reg [7:0]  q_data = 0;

    task automatic bad(input [8*40-1:0] what);
        begin
            rec_bad = rec_bad + 1;
            if (rec_bad < 8) $display("  record: %0s (nch %0d tcap %0d, @%0t)", what, h_nch, h_tcap, $time);
        end
    endtask

    task automatic check_record;
        integer k, n, j;
        reg [7:0] e;
        reg is_m, found;
        begin
            is_m = h_nch[0];
            if (h_nch > 16'd1) bad("device number");
            if (h_plen != (is_m ? 9'd7 : 9'd14)) bad("payload length");
            if (is_m) begin
                if (rec_m >= mag.rq_n) bad("record without a read");
                n = mag.rq[rec_m % 1024];
            end else begin
                if (rec_i >= imu.rq_n) bad("record without a read");
                n = imu.rq[rec_i % 1024];
            end
            for (k = 0; k < h_plen && k < 32; k = k + 1) begin
                if (is_m) begin
                    e = 8'(n * 11 + k * 37 + 'hC1);
                    if (k == 6) e = e & 8'hFC;
                    if (n == 0) e = 8'h00;
                end else begin
                    e = 8'(n * 13 + k * 19 + 'h40);
                    if (n == 0) e = (k % 2 == 0) ? 8'h80 : 8'h00;
                end
                if (pay[k] !== e) bad("payload byte");
            end
            // If t_cap is that of an edge, the data must be that edge's sample.
            found = 1'b0;
            if (is_m) begin
                for (j = 0; j < ne_m; j = j + 1)
                    if (et_m[j % 1024] == h_tcap) begin
                        found = 1'b1;
                        if (mag_period == 0 && en_m[j % 1024] != n) bad("not the sample of its edge");
                    end
                tc_m[rec_m % 1024] = h_tcap; tc_is_edge_m[rec_m % 1024] = found;
                rec_m = rec_m + 1; last_tc_m = h_tcap;
            end else begin
                for (j = 0; j < ne_i; j = j + 1)
                    if (et_i[j % 1024] == h_tcap) begin
                        found = 1'b1;
                        if (imu_period == 0 && en_i[j % 1024] != n) bad("not the sample of its edge");
                    end
                tc_i[rec_i % 1024] = h_tcap; tc_is_edge_i[rec_i % 1024] = found;
                rec_i = rec_i + 1; last_tc_i = h_tcap;
            end
        end
    endtask

    always @(posedge clk) begin
        if (rst_n) begin
            if (q_req && !q_gnt && s_req !== 1'b1) hs_bad = hs_bad + 1;          // req dropped
            if (q_valid && !q_ready && (s_valid !== 1'b1 || s_data !== q_data)) hs_bad = hs_bad + 1;
            if (s_valid === 1'b1 && !in_rec) hs_bad = hs_bad + 1;                // bytes with no grant
            if ((s_req === 1'b1 || in_rec) && q_req | q_valid | in_rec) begin
                if (q_req && (s_tcap !== h_tcap || s_nch !== h_nch || s_plen !== h_plen)) hs_bad = hs_bad + 1;
                if (in_rec && (s_tcap !== h_tcap || s_nch !== h_nch || s_plen !== h_plen)) hs_bad = hs_bad + 1;
            end
            if (s_req === 1'b1) begin
                h_tcap = s_tcap; h_nch = s_nch; h_plen = s_plen;
                if (s_type !== 8'd3 || s_flags !== 8'd0) hs_bad = hs_bad + 1;
            end
            if (s_gnt && s_req === 1'b1) begin in_rec = 1'b1; nb = 0; end
            if (s_valid === 1'b1 && s_ready && in_rec) begin
                pay[nb % 32] = s_data;
                nb = nb + 1;
                if (nb == h_plen) begin in_rec = 1'b0; gnt_wait = -1; check_record; end
            end
        end else in_rec = 1'b0;
        q_req <= rst_n && s_req; q_gnt <= s_gnt; q_valid <= rst_n && s_valid;
        q_ready <= s_ready; q_data <= s_data;
    end

    // ---- log of every transfer -------------------------------------------------
    reg      l_dev [0:4095], l_read [0:4095];
    reg [7:0] l_reg [0:4095], l_data [0:4095];
    integer  l_n [0:4095];
    realtime l_fall [0:4095], l_rise [0:4095];

    always @(imu.xfer_done) begin
        l_dev[nl % 4096] = 0; l_read[nl % 4096] = imu.x_read; l_reg[nl % 4096] = imu.x_reg;
        l_data[nl % 4096] = imu.x_data; l_n[nl % 4096] = imu.x_bytes;
        l_fall[nl % 4096] = imu.x_t_fall; l_rise[nl % 4096] = imu.x_t_rise; nl = nl + 1;
    end
    always @(mag.xfer_done) begin
        l_dev[nl % 4096] = 1; l_read[nl % 4096] = mag.x_read; l_reg[nl % 4096] = mag.x_reg;
        l_data[nl % 4096] = mag.x_data; l_n[nl % 4096] = mag.x_bytes;
        l_fall[nl % 4096] = mag.x_t_fall; l_rise[nl % 4096] = mag.x_t_rise; nl = nl + 1;
    end

    // ---- walking the log against the expected lists ----------------------------
    integer  li, list_bad;
    reg      first = 1'b1;
    realtime t_prev_end;

    // us: the script wait in front of this transfer. The time from the end of
    // the previous one is checked to the clock: the wait, the chip-select high
    // time, and two clocks for every table entry the reader passes on the way
    // (a wait, an END, or an entry skipped for imu_clkin_en).
    task automatic ex(input dev, input rd, input [7:0] ra, input [7:0] d, input integer us);
        real over, lo, hi;
        begin
            over = (l_fall[li] - t_prev_end) / TCLK - us * US_DIV;
            if (li >= nl || l_dev[li] !== dev || l_read[li] !== rd || l_reg[li] !== ra ||
                l_n[li] != 2 || (!rd && l_data[li] !== d)) begin
                list_bad = list_bad + 1;
                $display("  list entry %0d: got dev %0d rd %0d reg %02x data %02x, want %0d %0d %02x %02x",
                         li, l_dev[li], l_read[li], l_reg[li], l_data[li], dev, rd, ra, d);
            end
            if (first)        begin lo = 7.5;   hi = 9.5;   end      // from init_go
            else if (us == 0) begin lo = 99.5;  hi = 102.5; end
            else begin
                lo = 101.5;
                hi = (us == 71000) ? 108.5 : (us == 20000) ? 104.5 : 102.5;
            end
            first = 1'b0;
            if (over < lo || over > hi) begin
                list_bad = list_bad + 1;
                $display("  list entry %0d (reg %02x): %0.2f clocks beyond the wait of %0d us", li, ra, over, us);
            end
            t_prev_end = l_rise[li];
            li = li + 1;
        end
    endtask

    task automatic ex_prologue(input ext);
        begin
            first = 1'b1;
            ex(0, 0, 8'h76, 8'h00, 2000);
            ex(0, 0, 8'h11, 8'h01, 0);
            ex(0, 0, 8'h76, 8'h00, 2000);
            ex(0, 0, 8'h4C, 8'h33, 0);
            ex(0, 0, 8'h76, 8'h01, 0);
            ex(0, 0, 8'h7B, ext ? 8'h04 : 8'h02, 0);
            ex(0, 0, 8'h76, 8'h00, 0);
        end
    endtask

    task automatic ex_imu(input ext);
        begin
            ex(0, 1, 8'h75, 8'h00, 0);
            ex(0, 1, 8'h2D, 8'h00, 0);
            ex(0, 0, 8'h14, 8'h03, 0);
            ex(0, 0, 8'h64, 8'h00, 0);
            ex(0, 0, 8'h62, 8'h00, 0);
            ex(0, 0, 8'h4F, 8'h06, 0);
            ex(0, 0, 8'h50, 8'h06, 0);
            if (ext) ex(0, 0, 8'h4D, 8'h95, 0);
            ex(0, 0, 8'h65, 8'h08, 0);
            ex(0, 0, 8'h4E, 8'h0F, 0);
        end
    endtask

    task automatic ex_mag(input integer us_before);
        begin
            ex(1, 0, 8'h0A, 8'h80, us_before);
            ex(1, 1, 8'h2F, 8'h00, 15000);
            ex(1, 0, 8'h09, 8'h08, 0);
            ex(1, 0, 8'h0A, 8'h01, 1000);
            ex(1, 0, 8'h08, 8'h03, 0);
            ex(1, 0, 8'h09, 8'h24, 0);
            ex(1, 0, 8'h0B, 8'hBD, 0);
        end
    endtask

    // ---- helpers ------------------------------------------------------------
    task automatic clocks(input integer k);
        repeat (k) @(negedge clk);
    endtask

    task automatic fatal_timeout(input [8*40-1:0] what);
        begin
            $display("  FAIL  timed out waiting for %0s (@%0t, rec %0d %0d, checks %0d)",
                     what, $time, rec_i, rec_m, checks);
            $fatal(1, "timeout");
        end
    endtask

    task automatic wait_init;
        integer k;
        begin
            k = 0;
            while (init_done !== 1'b1) begin
                @(negedge clk); k = k + 1;
                if (k > 1_000_000) fatal_timeout("init_done");
            end
        end
    endtask

    task automatic wait_recs(input integer ni, input integer nm);
        integer k;
        begin
            k = 0;
            while (rec_i < ni || rec_m < nm) begin
                @(negedge clk); k = k + 1;
                if (k > 3_000_000) fatal_timeout("records");
            end
        end
    endtask

    task automatic strobe_init;
        begin
            @(negedge clk); init_go = 1'b1;
            @(negedge clk); init_go = 1'b0;
        end
    endtask

    // Reset the reader and give both chips power again.
    task automatic new_run;
        begin
            @(negedge clk);
            mon_on = 1'b0; imu.armed = 1'b0; mag.armed = 1'b0;
            rst_n = 1'b0; imu_en = 0; mag_en = 0; clkin = 0; imu_period = 0; mag_period = 0;
            wd_ticks = 0; hold_gnt = 0; hold_ready = 0; gnt_max = 20; ready_pct = 100;
            clocks(20);
            imu.power_on; mag.power_on;
            imu.speedup = IMU_SPD; mag.speedup = MAG_SPD;
            rec_i = 0; rec_m = 0; ne_i = 0; ne_m = 0; nl = 0; windows = 0;
            oe_rises = 0; oe_falls = 0; oe_rise_nl = -1;
            imu.armed = 1'b1; mag.armed = 1'b1;
            clocks(2);
            rst_n = 1'b1;
            clocks(5);
            mon_on = 1'b1;
        end
    endtask

    task automatic pt(input dev, input rd, input [7:0] ra, input [7:0] d);
        integer k;
        begin
            @(negedge clk);
            pt_dev = dev; pt_read = rd; pt_reg = ra; pt_wdata = d; pt_go = 1'b1;
            @(negedge clk);
            pt_go = 1'b0; pt_dev = 1'bx; pt_read = 1'bx; pt_reg = 8'hxx; pt_wdata = 8'hxx;
            k = 0;
            while (pt_busy !== 1'b0) begin
                @(negedge clk); k = k + 1;
                if (k > 1_000_000) fatal_timeout("pass-through");
            end
        end
    endtask

    // Count the transfers with the given reg/dev from log position `from`.
    function automatic integer count_log(input integer from, input dev, input rd, input [7:0] ra);
        integer j;
        begin
            count_log = 0;
            for (j = from; j < nl; j = j + 1)
                if (l_dev[j] === dev && l_read[j] === rd && l_reg[j] === ra) count_log = count_log + 1;
        end
    endfunction

    // Spacing of the t_cap of records a .. b-1 of one device.
    function automatic integer spacing_bad(input dev, input integer a, input integer b, input integer want);
        integer j;
        begin
            spacing_bad = 0;
            for (j = a + 1; j < b; j = j + 1)
                if ((dev ? tc_m[j] - tc_m[j-1] : tc_i[j] - tc_i[j-1]) != want) spacing_bad = spacing_bad + 1;
        end
    endfunction

    integer base_bad, base_hs, base_rec, base_ov;
    integer errs_reported = 0;

    task automatic chk_run(input [8*40-1:0] tag);
        begin
            chk(imu.errors == 0 && mag.errors == 0, {tag, ": no model errors"});
            chk(rec_bad == base_bad && hs_bad == base_hs, {tag, ": every record and handshake good"});
            base_bad = rec_bad; base_hs = hs_bad;
            imu.errors = 0; mag.errors = 0;
        end
    endtask

    // ---- the tests -------------------------------------------------------------
    integer k, k0, a, b, e0, r0i, r0m, o0, j, ai, am, to0, n_hi, n_lo, run_i, run_m, sync_edges, sync_wrong;
    reg [31:0] tc0, tc1;
    realtime t_go;

    initial begin
        $display("tb_rev1_sens: seed %0d, US_DIV %0d, IMU period /%0d, magnetometer /%0d",
                 seed, US_DIV, IMU_SPD, MAG_SPD);
        base_bad = 0; base_hs = 0;

        // ---- 1: both devices, the lists --------------------------------------
        $display("test 1: set-up lists with both devices");
        new_run;
        imu_en = 1; mag_en = 1;
        clocks(3000);
        chk(nl == 0 && !init_done && !s_req, "nothing happens before init_go");
        chk(!p_sync_oe && oe_rises == 0, "pin 9 released after reset");
        t_go = $realtime;
        strobe_init;
        wait_init;
        li = 0; list_bad = 0; t_prev_end = t_go;
        ex_prologue(1'b0);
        ex_imu(1'b0);
        ex_mag(1000 + 50000 + 20000);
        chk(list_bad == 0 && li == 23, "23 set-up transfers in order with their waits");
        chk(oe_rises == 1 && oe_falls == 0 && oe_rise_nl == 7, "pin 9 driven only after 7B and back to bank 0");
        chk(imu_id == 8'h47 && mag_id == 8'h30, "identity bytes 47 and 30");
        chk(imu_id_ok === 1'b1 && mag_id_ok === 1'b1, "both id_ok set");
        chk(rec_i == 0 && rec_m == 0 && overruns == 0, "no record from junk interrupts during set-up");

        // ---- 3: many samples from both ----------------------------------------
        $display("test 3: many samples, random grant delay and ready gaps");
        gnt_max = 1500; ready_pct = 40;
        wait_recs(30, 20);
        clocks(4000);
        chk(rec_i >= 30 && rec_m >= 20, "30 IMU and 20 magnetometer records");
        chk(imu_count == rec_i && mag_count == rec_m, "imu_count and mag_count match");
        chk(overruns == 0 && timeouts == 0, "no overruns, no timeouts");
        chk(lat_bad == 0, "t_cap taken three clocks after the pin");
        a = 0;
        for (j = 0; j < rec_i; j = j + 1) a = a + !tc_is_edge_i[j];
        for (j = 0; j < rec_m; j = j + 1) a = a + !tc_is_edge_m[j];
        chk(a == 0, "every t_cap is that of an interrupt edge");
        chk(count_log(23, 1, 0, 8'h08) >= rec_m, "a clear follows every magnetometer read");
        chk_run("samples");

        // ---- 5: watchdog ---------------------------------------------------------
        $display("test 5: lost interrupts and a lost clear, watchdog 42000 clocks");
        gnt_max = 20; ready_pct = 100;
        wd_ticks = 42000;
        r0i = rec_i; r0m = rec_m;
        wait_recs(r0i + 4, r0m + 4);
        chk(timeouts == 0, "watchdog quiet while the interrupts come");
        a = rec_m; mag.suppress = 1;
        wait_recs(rec_i, a + 5);
        chk(timeouts == 1, "lost magnetometer edge: one timeout");
        b = 0; tc0 = 0;
        for (j = a; j < rec_m; j = j + 1)
            if (!tc_is_edge_m[j]) begin b = b + 1; tc0 = tc_m[j] - tc_m[j-1]; end
        chk(b == 1 && tc0 == 42000, "watchdog t_cap is wd_ticks after the last trigger");
        a = rec_m; mag.ignore_clear = 1;
        wait_recs(rec_i, a + 6);
        chk(mag.ignore_clear == 0 && timeouts == 2, "lost clear: INT stuck, one more timeout");
        // A shorter watchdog for the IMU, so that the read it starts is over
        // before the next edge (a burst is half a scaled IMU period).
        @(negedge clk); mag_en = 0;
        clocks(20000);
        wd_ticks = 30000;
        wait_recs(rec_i + 3, rec_m);
        a = rec_i; imu.suppress = 1;
        wait_recs(a + 6, rec_m);
        chk(timeouts == 3, "lost IMU edge: one more timeout");
        wd_ticks = 42000;
        @(negedge clk); mag_en = 1;
        a = rec_i; b = rec_m;
        wait_recs(a + 4, b + 3);
        chk(timeouts == 3 && overruns == 0, "sampling carries on");
        chk_run("watchdog");

        // ---- 6: overruns ----------------------------------------------------------
        $display("test 6: consumer stalled for several sample periods");
        wd_ticks = 0;
        @(negedge clk); imu_en = 0; mag_en = 0;
        clocks(60000);
        r0i = rec_i; r0m = rec_m; o0 = overruns; ai = ne_i; am = ne_m;
        base_rec = rec_i + rec_m; base_ov = overruns;
        chk(!s_req && !s_valid, "disabled: drained");
        clocks(60000);
        chk(rec_i == r0i && rec_m == r0m && overruns == o0, "disabled: no new triggers");
        imu_en = 1; mag_en = 1;
        wait_recs(r0i + 3, r0m + 3);
        hold_gnt = 1;
        k = 0;
        while (!s_req) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("s_req"); end
        a = ne_i; b = ne_m; k0 = nl; tc0 = s_tcap; o0 = overruns;
        clocks(5 * MAG_P);
        chk(overruns - o0 >= 9, "edges during the stall are overruns");
        chk(s_req === 1'b1 && s_tcap == tc0 && s_nch <= 1, "the waiting record is held");
        chk(count_log(k0, 0, 1, 8'h1D) + count_log(k0, 1, 1, 8'h00) == 1,
            "the other device is read while one record waits");
        chk(ne_m - b >= 3, "magnetometer edges keep coming while it is stalled");
        hold_gnt = 0;
        r0i = rec_i; r0m = rec_m;
        wait_recs(r0i + 1, r0m + 1);
        // and a stall in the middle of a payload
        k = 0;
        while (!(s_valid && nb == 3)) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("byte 3"); end
        hold_ready = 1;
        clocks(3 * MAG_P);
        hold_ready = 0;
        wait_recs(rec_i + 3, rec_m + 3);
        // stop just after an edge, so none is on its way through the synchroniser
        a = ne_i; while (ne_i == a) @(negedge clk);
        imu_en = 0;
        a = ne_m; while (ne_m == a) @(negedge clk);
        mag_en = 0;
        clocks(80000);
        chk((ne_i - ai) + (ne_m - am) == (rec_i + rec_m - base_rec) + (overruns - base_ov),
            "overruns counts exactly the dropped triggers");
        chk_run("overrun");

        // ---- 7: period mode -----------------------------------------------------
        $display("test 7: period mode");
        imu_period = 30000; mag_period = 50000; wd_ticks = 10000;
        o0 = overruns; to0 = timeouts;
        r0i = rec_i; r0m = rec_m;
        clocks(5);
        imu_en = 1; mag_en = 1;
        k0 = cyc;
        wait_recs(r0i + 10, r0m + 6);
        chk(cyc - k0 >= 300000 && cyc - k0 < 320000, "reads paced by the timers, not the interrupts");
        chk(spacing_bad(0, r0i, rec_i, 30000) == 0, "IMU t_cap spaced exactly imu_period");
        chk(spacing_bad(1, r0m, rec_m, 50000) == 0, "magnetometer t_cap spaced exactly mag_period");
        chk(overruns == o0 && timeouts == to0, "no overrun, watchdog off in period mode");
        chk_run("period");

        // ---- 8: pass-through under load -------------------------------------------
        $display("test 8: pass-through while the bus is kept busy");
        wd_ticks = 0;
        imu_period = 1; mag_period = 1;
        clocks(50000);
        k0 = nl;
        @(negedge clk); t_go = $realtime;
        pt(1'b0, 1'b0, 8'hD2, 8'h44);              // bit 7 set on purpose: register 52
        chk(count_log(k0, 0, 0, 8'h52) == 1 && imu.r0[8'h52] == 8'h44, "write reached IMU register 52");
        a = 0; b = -1;
        for (j = k0; j < nl; j = j + 1)
            if (b < 0) begin
                if (l_dev[j] == 0 && !l_read[j] && l_reg[j] == 8'h52) b = j;
                else if (l_n[j] > 2 && l_fall[j] > t_go) a = a + 1;
            end
        chk(b >= 0 && a == 2, "pass-through goes after at most two sample reads");
        pt(1'b0, 1'b1, 8'h52, 8'h00);
        chk(pt_rdata == 8'h44, "IMU register read back");
        pt(1'b1, 1'b1, 8'h2F, 8'h00);
        chk(pt_rdata == 8'h30, "magnetometer identity read through pass-through");
        clocks(30000);
        chk(pt_rdata == 8'h30 && !pt_busy, "pt_rdata held");
        a = rec_i; b = rec_m;
        wait_recs(a + 3, b + 3);
        chk(rec_i >= a + 3 && rec_m >= b + 3, "sampling goes on around it");
        chk_run("pass-through");

        // ---- 10: init_go in the middle of sampling ----------------------------------
        $display("test 10: init_go while sampling, with a record waiting");
        imu_period = 0; mag_period = 0;
        wait_recs(rec_i + 3, rec_m + 3);
        hold_gnt = 1;
        k = 0;
        while (!s_req) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("s_req"); end
        a = rec_i + rec_m; tc0 = s_tcap;
        k = 0;
        while (p_imu_cs_n && p_mag_cs_n) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("a read"); end
        clocks(1000);
        chk(p_sync_oe, "pin 9 driven while sampling");
        imu.float_ok = 1'b1;
        strobe_init;
        chk(!init_done && !imu_id_ok && !mag_id_ok, "init_done and id_ok drop at once");
        clocks(3);
        chk(!p_sync_oe && oe_falls == 1, "init_go releases pin 9 at once");
        clocks(20000);
        chk(s_req === 1'b1 && s_tcap == tc0, "the offered record is not withdrawn");
        hold_gnt = 0;
        @(negedge clk);
        pt_dev = 1; pt_read = 1; pt_reg = 8'h2F; pt_wdata = 0; pt_go = 1;
        @(negedge clk); pt_go = 0;
        clocks(100000);
        chk(pt_busy === 1'b1 && rec_i + rec_m > a, "pass-through held during set-up; records delivered");
        // find the start of the second run of the lists
        li = -1;
        for (j = 20; j < nl; j = j + 1)
            if (li < 0 && l_dev[j] == 0 && !l_read[j] && l_reg[j] == 8'h11) li = j - 1;
        wait_init;
        k0 = li;
        list_bad = 0; t_prev_end = l_fall[li] - (2000 * US_DIV + 8.5) * TCLK;   // start not timed here
        ex_prologue(1'b0);
        ex_imu(1'b0);
        ex_mag(1000 + 50000 + 20000);
        chk(list_bad == 0, "the lists run again, in order");
        chk(oe_rises == 2 && oe_falls == 1 && oe_rise_nl == k0 + 7 && p_sync_oe, "pin 9 taken again after the second 7B");
        clocks(5);
        k = 0;
        while (pt_busy !== 1'b0) begin @(negedge clk); k = k + 1; if (k > 100000) fatal_timeout("pt"); end
        chk(pt_rdata == 8'h30 && imu_id_ok && mag_id_ok, "held pass-through done; ids good again");
        a = rec_i; b = rec_m;
        wait_recs(a + 4, b + 3);
        chk(rec_i >= a + 4 && rec_m >= b + 3, "sampling resumes");
        chk_run("restart");

        // ---- 2: magnetometer only -----------------------------------------------------
        $display("test 2: only the magnetometer enabled, IMU left in bank 1");
        new_run;
        mag_en = 1;
        imu.bank = 3'd1;
        t_go = $realtime;
        strobe_init;
        wait_init;
        li = 0; list_bad = 0; t_prev_end = t_go;
        ex_prologue(1'b0);
        ex_mag(20000);
        chk(list_bad == 0 && li == 14, "IMU prologue, then the magnetometer list");
        chk(oe_rises == 1 && oe_rise_nl == 7 && p_sync_oe && p_sync_o == 0, "magnetometer only: pin 9 an input, driven low");
        wait_recs(0, 4);
        a = 0;
        for (j = 0; j < nl; j = j + 1) a = a + (l_dev[j] == 0);
        chk(a == 7 && rec_i == 0 && imu_count == 0, "IMU: seven prologue writes, then silence, no samples");
        chk(imu.r0[8'h4C] == 8'h33 && imu.bank == 0, "IMU I2C is off");
        chk_run("mag only");

        // ---- 9: wrong identity ------------------------------------------------------------
        $display("test 9: both chips answer with the wrong identity");
        new_run;
        imu_en = 1; mag_en = 1;
        imu.bad_id = 1; mag.bad_id = 1;
        strobe_init;
        wait_init;
        chk(!imu_id_ok && !mag_id_ok, "id_ok low");
        chk(imu_id == 8'h12 && mag_id == 8'h99, "the bytes read are reported");
        wait_recs(3, 2);
        chk(rec_i >= 3 && rec_m >= 2, "sampling goes on");
        chk_run("wrong id");

        // ---- 11: external clock on pin 9 ----------------------------------------------------
        $display("test 11: imu_clkin_en");
        new_run;
        imu_en = 1; clkin = 1;
        t_go = $realtime;
        strobe_init;
        @(posedge p_sync_o);
        @(negedge clk);
        sync_wrong = 0; sync_edges = 0;
        for (j = 0; j < 40; j = j + 1) begin
            n_hi = 0; n_lo = 0;
            while (p_sync_o === 1'b1) begin @(negedge clk); n_hi = n_hi + 1; if (n_hi > 4000) fatal_timeout("sync low"); end
            while (p_sync_o === 1'b0) begin @(negedge clk); n_lo = n_lo + 1; if (n_lo > 4000) fatal_timeout("sync high"); end
            if (n_hi != 1500 || n_lo != 1500) sync_wrong = sync_wrong + 1;
        end
        chk(sync_wrong == 0, "32 kHz: 1500 clocks high, 1500 low");
        chk(oe_rises == 1 && oe_rise_nl == 7, "clock reaches pin 9 only once it is an input");
        wait_init;
        li = 0; list_bad = 0; t_prev_end = t_go;
        ex_prologue(1'b1);
        ex_imu(1'b1);
        chk(list_bad == 0 && li == 17, "external clock entries in their place");
        wait_recs(8, 0);
        chk(spacing_bad(0, 0, rec_i, IMU_P) == 0, "samples locked: exactly 8 clock periods apart");
        chk_run("clkin");

        // ---- 12: init_go during the write that gives pin 9 to the FPGA ------------------------
        $display("test 12: init_go during the last prologue write");
        new_run;
        imu_en = 1;
        strobe_init;
        k = 0;
        while (!(nl == 6 && !p_imu_cs_n)) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("7th write"); end
        clocks(200);
        chk(nl == 6 && !p_imu_cs_n && !p_sync_oe, "init_go lands inside the write of 76 = 00");
        imu.float_ok = 1'b1;                        // released until the soft reset
        strobe_init;
        k = 0;
        while (nl < 16) begin @(negedge clk); k = k + 1; if (k > 500000) fatal_timeout("second prologue"); end
        chk(oe_rises == 1 && oe_falls == 0 && oe_rise_nl == 14 && p_sync_oe,
            "pin 9 not taken until the second prologue has set it again");
        chk_run("late init_go");

        // ---- 4: the whole run ------------------------------------------------------------------
        $display("test 4: bus rules over the whole run");
        chk(both_low == 0, "never both chip selects low");
        chk(mosi_bad == 0, "MOSI never moved while the clock was high");
        chk(shape_bad == 0, "every bus edge at its place");
        chk(sync_bad == 0, "pin 9 output low while the external clock is off");
        chk(lat_bad == 0, "interrupt latency the same throughout");

        $display("checks %0d, errors %0d", checks, errors);
        if (errors == 0 && checks == EXPECT) $display("ALL CHECKS PASSED");
        else $fatal(1, "FAILED: %0d errors, %0d of %0d checks", errors, checks, EXPECT);
        $finish;
    end

    initial begin
        #400_000_000;
        fatal_timeout("the end (global limit)");
    end

endmodule

`default_nettype wire
