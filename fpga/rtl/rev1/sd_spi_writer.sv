// ============================================================================
// sd_spi_writer.sv -- start a microSD card and stream sectors onto it, SPI mode.
// ----------------------------------------------------------------------------
// The card holds no file system. A session is one header sector followed by the
// raw record stream packed densely: byte p of a session's data is stream
// offset sess_s0_off + p. Sectors are written with the multi-sector command
// CMD25, because single-sector writes are too slow on many cards for the
// 568 kB/s the recorder produces.
//
// NO DATA FIFO
//   The FPGA drives the card's clock, so the bus may stop between any two bits
//   for as long as it likes. When a data byte is needed and d_valid is low the
//   clock simply stops (low, chip select still low). The ring buffer upstream is
//   the FIFO. A consequence: idleness in the middle of a sector never closes the
//   write, since that would need padding and would break the dense packing.
//
// THE FIRST BYTE IS TAKEN BEFORE THE SECTOR IS OPENED
//   A CMD25 and a sector's start token are sent only once the first byte of
//   that sector is in `hold`. So a sess_stop can never leave a multi-sector
//   write with no sector in it, or append a sector of nothing but padding.
//
// BUS TIMING
//   SPI mode 0: clock idles low, MOSI changes when the clock falls, the card
//   samples on the rising edge, MSB first, MOSI idles high. sd_miso is captured
//   on the LAST clk of the high phase (the clk in which sd_sclk is about to be
//   driven low), not at the rising edge. The board top has a flip-flop on the
//   clock pad and another on the data pad, which costs two clocks, and the card
//   may take 14 ns after the falling edge to drive its data. At 12 MHz a
//   sample at the rising edge would leave almost no margin; at the end of the
//   high phase it has half a bus period to spare. sd_miso is therefore not
//   synchronised here: it is timed from our own clock.
//
// d_ready AND STOPPING
//   d_ready comes from a flip-flop (gated only by the registered card_present),
//   so no input reaches an output through logic. It is high while a byte is
//   awaited, whether or not d_valid is, and drops after each byte taken.
//   So it cannot react to a stop in the same clock: if d_ready and d_valid are
//   high in the clock of the sess_stop strobe (or in which enable is first
//   low), that byte IS taken and is the last one. From the next clock on
//   nothing is taken.
//
// A REJECTED BLOCK
//   After a data response other than "accepted" the card is still inside the
//   multi-sector write, waiting for a token, and could swallow a later CMD0 as
//   data. So before giving up: CMD12 with chip select still low, one stuff
//   byte, R1 (not judged), poll busy, chip select high. The error reported is
//   the rejection, even if the busy after CMD12 runs out. A stuck busy (error
//   11) gets no CMD12, since nothing can be sent.
//
// CHECKSUMS
//   CRC7 (commands) and CRC16 (data) are MSB first, so they follow the bits as
//   they go out on the wire. The header's CRC-32 is the reflected zlib one, LSB
//   first, so it is fed separately, one bit per clk, while the byte shifts out.
//
// ERROR CODES (err_code, sticky until init_go; the first one wins)
//    0  none
//    1  no card at start-up
//    2  CMD0: the card never answered "idle"
//    3  CMD8: no answer or a wrong echo
//    4  CMD8 illegal: an old (version 1) card
//    5  CMD55/ACMD41: error bits, or not ready within INIT_TIMEOUT_MS
//    6  CMD58: the OCR could not be read
//    7  the card is not block addressed (standard capacity)
//    8  CMD25 refused
//    9  a data block was rejected for its CRC
//   10  write error, or CMD13 status not zero after a multi-sector write
//   11  busy for longer than BUSY_MS
//   12  card removed
//   13  unintelligible data response
// ============================================================================

`default_nettype none

module sd_spi_writer #(
    parameter int CLK_HZ           = 96_000_000,
    parameter int INIT_DIV         = 120,      // bus clock = clk / (2*DIV): 400 kHz during start-up
    parameter int FAST_DIV         = 4,        // 12 MHz afterwards
    parameter int SD_BURST_SECTORS = 1024,     // sectors in one CMD25 before it is closed
    parameter int BUSY_MS          = 500,      // longest busy tolerated
    parameter int IDLE_CLOSE_MS    = 50,       // no byte at a sector boundary for this long: close
    parameter int CARD_DEBOUNCE_MS = 1,
    parameter int PWRUP_MS         = 1,        // wait before the first clocks
    parameter int INIT_TIMEOUT_MS  = 1000      // ACMD41 patience
) (
    input  wire        clk,
    input  wire        rst_n,
    output reg         sd_sclk,
    output reg         sd_mosi,
    input  wire        sd_miso,
    output reg         sd_cs_n,
    input  wire        sd_cd_n,            // asynchronous, low = card present
    input  wire        enable,             // low: card idle, chip select high, clock stopped
    input  wire        init_go,            // strobe: run card start-up (again)
    input  wire        sess_start,         // strobe: write the session header sector, then take data
    input  wire        sess_stop,          // strobe: zero-fill the open sector, end the multi-sector write
    input  wire        sector_load,        // strobe, only when no session is open: next_sector <= sector_in
    input  wire [31:0] sector_in,
    input  wire [31:0] sess_s0_off,        // header fields, sampled at sess_start
    input  wire [31:0] sess_unix_s,
    input  wire [31:0] tick,
    input  wire        d_valid,            // raw stream bytes
    output wire        d_ready,            // registered: see d_ready AND STOPPING
    input  wire [7:0]  d_data,
    output reg         card_present,
    output reg         init_ok,
    output reg         is_sdhc,
    output wire        busy,
    output reg         sess_open,
    output reg  [7:0]  err_code,           // 0 = none; sticky until init_go
    output reg  [31:0] next_sector,
    output reg  [31:0] sectors_written,
    output reg  [31:0] max_busy_ticks      // longest wait for the card, for sizing the ring
);

    localparam int MS_TICKS = CLK_HZ / 1000;
    localparam [31:0] T_PWRUP    = PWRUP_MS        * MS_TICKS;
    localparam [31:0] T_INIT     = INIT_TIMEOUT_MS * MS_TICKS;
    localparam [31:0] T_IDLE     = IDLE_CLOSE_MS   * MS_TICKS;
    localparam [31:0] T_BUSY     = BUSY_MS         * MS_TICKS;
    localparam [31:0] T_DEBOUNCE = CARD_DEBOUNCE_MS * MS_TICKS;
    localparam [15:0] INIT_M1    = INIT_DIV - 1;
    localparam [15:0] FAST_M1    = FAST_DIV - 1;
    localparam [31:0] BURST_M1   = SD_BURST_SECTORS - 1;

    localparam [31:0] SECTOR_RESET = 32'd2048;

    // ---- error codes ----
    localparam [7:0] E_NOCARD = 8'd1,  E_CMD0  = 8'd2,  E_CMD8   = 8'd3,
                     E_OLD    = 8'd4,  E_ACMD  = 8'd5,  E_OCR    = 8'd6,
                     E_SC     = 8'd7,  E_CMD25 = 8'd8,  E_DCRC   = 8'd9,
                     E_WRITE  = 8'd10, E_BUSY  = 8'd11, E_PULLED = 8'd12,
                     E_RESP   = 8'd13;

    // ---- sequencer states ----
    localparam [4:0]
        S_IDLE      = 5'd0,
        S_PWRUP     = 5'd1,     // the 1 ms wait
        S_PRECLK    = 5'd2,     // 80 clocks, chip select high
        S_CMD_PRE   = 5'd3,     // chip select low, one 0xFF
        S_CMD_SEND  = 5'd4,     // six command bytes
        S_CMD_R1    = 5'd5,     // poll for the response
        S_CMD_EXTRA = 5'd6,     // the rest of R7 / R3 / R2
        S_CMD_EVAL  = 5'd7,
        S_TAIL      = 5'd8,     // chip select high, one 0xFF, then `ret`
        S_INIT_DONE = 5'd9,
        S_SES_WAIT  = 5'd10,    // session open, no CMD25 running
        S_GAP25     = 5'd11,    // one 0xFF between CMD25 and the first token
        S_BOUND     = 5'd12,    // inside CMD25, between sectors
        S_TOKEN     = 5'd13,
        S_DATA      = 5'd14,
        S_CRC_HI    = 5'd15,
        S_CRC_LO    = 5'd16,
        S_RESP      = 5'd17,
        S_BUSY      = 5'd18,
        S_STOPTOK   = 5'd19,
        S_STOPGAP   = 5'd20,
        S_FAIL      = 5'd21,
        S_STUFF     = 5'd22;    // the byte after CMD12, which means nothing

    // ---- commands ----
    localparam [2:0] C_CMD0 = 3'd0, C_CMD8 = 3'd1, C_CMD55 = 3'd2, C_ACMD41 = 3'd3,
                     C_CMD58 = 3'd4, C_CMD25 = 3'd5, C_CMD13 = 3'd6, C_CMD12 = 3'd7;

    reg [4:0]  state, ret;
    reg [2:0]  cid;

    // ---- card detect ------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg cd_n_meta;
    (* ASYNC_REG = "TRUE" *) reg cd_n_sync;
    reg [31:0] deb_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            cd_n_meta    <= 1'b1;
            cd_n_sync    <= 1'b1;
            card_present <= 1'b0;
            deb_cnt      <= T_DEBOUNCE;
        end else begin
            cd_n_meta <= sd_cd_n;
            cd_n_sync <= cd_n_meta;
            if (card_present == !cd_n_sync) begin
                deb_cnt <= T_DEBOUNCE;
            end else if (deb_cnt <= 32'd1) begin
                card_present <= !cd_n_sync;
                deb_cnt      <= T_DEBOUNCE;
            end else begin
                deb_cnt <= deb_cnt - 32'd1;
            end
        end
    end

    // A card pulled out under us. The engine is stopped at once, mid byte if
    // need be: there is nobody left to mind.
    wire pulled = !card_present && (init_ok || state != S_IDLE)
                  && state != S_PWRUP && state != S_FAIL;

    // ---- byte engine ------------------------------------------------------
    reg        fast;
    reg        tx_go;
    reg [7:0]  tx_byte;
    reg        run, done, bit_stb;
    reg [7:0]  sh, rx;
    reg [2:0]  bitn;
    reg [15:0] dcnt;

    wire [15:0] div_m1 = fast ? FAST_M1 : INIT_M1;

    always @(posedge clk) begin
        done    <= 1'b0;
        bit_stb <= 1'b0;
        if (!rst_n || pulled) begin
            run     <= 1'b0;
            sd_sclk <= 1'b0;
            sd_mosi <= 1'b1;
            sh      <= 8'hFF;
            rx      <= 8'hFF;
            bitn    <= 3'd0;
            dcnt    <= 16'd0;
        end else if (tx_go) begin
            run     <= 1'b1;
            sh      <= tx_byte;
            sd_mosi <= tx_byte[7];
            dcnt    <= div_m1;
            bitn    <= 3'd0;
        end else if (run) begin
            if (dcnt != 16'd0) begin
                dcnt <= dcnt - 16'd1;
            end else begin
                dcnt <= div_m1;
                if (!sd_sclk) begin
                    sd_sclk <= 1'b1;
                    bit_stb <= 1'b1;
                end else begin
                    sd_sclk <= 1'b0;
                    rx      <= {rx[6:0], sd_miso};      // end of the high phase
                    if (bitn == 3'd7) begin
                        run     <= 1'b0;
                        done    <= 1'b1;
                        sd_mosi <= 1'b1;
                    end else begin
                        sd_mosi <= sh[6];
                        sh      <= {sh[6:0], 1'b1};
                        bitn    <= bitn + 3'd1;
                    end
                end
            end
        end
    end

    // ---- timers -----------------------------------------------------------
    reg        tmr_load;
    reg [31:0] tmr_val, tmr;
    reg        tmr_done;

    always @(posedge clk) begin
        if (!rst_n) begin
            tmr      <= 32'd0;
            tmr_done <= 1'b0;
        end else if (tmr_load) begin
            tmr      <= tmr_val;
            tmr_done <= 1'b0;
        end else if (!tmr_done) begin
            tmr <= tmr - 32'd1;
            if (tmr <= 32'd1) tmr_done <= 1'b1;
        end
    end

    // How long the card has been busy. Runs only while it is being polled.
    reg [31:0] bcnt;
    reg        busy_over, max_upd;

    always @(posedge clk) begin
        if (!rst_n) begin
            bcnt           <= 32'd0;
            busy_over      <= 1'b0;
            max_busy_ticks <= 32'd0;
        end else begin
            if (state == S_BUSY) begin
                bcnt      <= bcnt + 32'd1;
                busy_over <= (bcnt >= T_BUSY);
            end else if (!max_upd) begin
                bcnt      <= 32'd0;
                busy_over <= 1'b0;
            end
            if (max_upd && bcnt > max_busy_ticks) max_busy_ticks <= bcnt;
        end
    end

    // ---- command table ----------------------------------------------------
    reg [5:0]  c_index;
    reg [31:0] c_arg;

    always @* begin
        case (cid)
            C_CMD0:   begin c_index = 6'd0;  c_arg = 32'h0000_0000; end
            C_CMD8:   begin c_index = 6'd8;  c_arg = 32'h0000_01AA; end
            C_CMD55:  begin c_index = 6'd55; c_arg = 32'h0000_0000; end
            C_ACMD41: begin c_index = 6'd41; c_arg = 32'h4000_0000; end
            C_CMD58:  begin c_index = 6'd58; c_arg = 32'h0000_0000; end
            C_CMD25:  begin c_index = 6'd25; c_arg = next_sector;   end
            C_CMD12:  begin c_index = 6'd12; c_arg = 32'h0000_0000; end
            default:  begin c_index = 6'd13; c_arg = 32'h0000_0000; end
        endcase
    end

    reg [6:0] crc7;
    reg [2:0] cbyte;             // which command byte

    reg [7:0] cmd_byte;
    always @* begin
        case (cbyte)
            3'd0:    cmd_byte = {2'b01, c_index};
            3'd1:    cmd_byte = c_arg[31:24];
            3'd2:    cmd_byte = c_arg[23:16];
            3'd3:    cmd_byte = c_arg[15:8];
            3'd4:    cmd_byte = c_arg[7:0];
            default: cmd_byte = {crc7, 1'b1};
        endcase
    end

    // ---- session header ---------------------------------------------------
    reg [31:0] h_count, h_s0, h_tick, h_unix;
    reg [9:0]  idx;              // byte within the sector, 0..511
    reg [31:0] crc32;

    reg [31:0] h_word;
    always @* begin
        case (idx[4:2])
            3'd0:    h_word = 32'h4D45_4448;          // "HDEM", first byte lowest
            3'd1:    h_word = 32'h3144_5347;          // "GSD1"
            3'd2:    h_word = 32'd1;                  // version
            3'd3:    h_word = h_count;
            3'd4:    h_word = h_s0;
            3'd5:    h_word = h_tick;
            3'd6:    h_word = h_unix;
            default: h_word = next_sector;
        endcase
    end

    wire        in_fields = (idx[9:5] == 5'd0);       // bytes 0..31
    wire        in_crc    = (idx[8:2] == 7'h7F);      // bytes 508..511
    wire [31:0] h_sel     = in_crc ? ~crc32 : (in_fields ? h_word : 32'd0);
    wire [7:0]  h_byte    = h_sel[{idx[1:0], 3'b000} +: 8];

    // ---- data source handshake --------------------------------------------
    reg        pend;             // a byte has been given to the engine
    reg        stop_pending;
    reg        hdr_pending;      // the header sector is still owed
    reg        hdr_sector;       // the sector now open is the header
    reg        hold_full;
    reg [7:0]  hold;
    reg        run_full;

    wire stopping = stop_pending || sess_stop || !enable;

    // d_rdy is set only by a state that will store the byte in the very next
    // clock, so whenever `take` is true the sequencer must use d_data -- ahead
    // of any stop that arrived in that clock.
    reg  d_rdy;
    wire take = d_valid && d_ready;

    assign d_ready = d_rdy && card_present;
    assign busy    = (state != S_IDLE);

    // ---- checksums --------------------------------------------------------
    reg        crc7_clr, crc7_en;
    reg        crc16_clr, crc16_en;
    reg        crc32_clr, c32_load;
    reg [15:0] crc16;
    reg [7:0]  c32_sh;
    reg [3:0]  c32_n;

    always @(posedge clk) begin
        if (!rst_n || crc7_clr) begin
            crc7 <= 7'd0;
        end else if (bit_stb && crc7_en) begin
            crc7 <= {crc7[5:0], 1'b0} ^ ((crc7[6] ^ sd_mosi) ? 7'h09 : 7'h00);
        end

        if (!rst_n || crc16_clr) begin
            crc16 <= 16'h0000;
        end else if (bit_stb && crc16_en) begin
            crc16 <= {crc16[14:0], 1'b0} ^ ((crc16[15] ^ sd_mosi) ? 16'h1021 : 16'h0000);
        end

        if (!rst_n || crc32_clr) begin
            crc32 <= 32'hFFFF_FFFF;
            c32_n <= 4'd0;
            c32_sh <= 8'h00;
        end else if (c32_load) begin
            c32_sh <= tx_byte;
            c32_n  <= 4'd8;
        end else if (c32_n != 4'd0) begin
            crc32  <= (crc32 >> 1) ^ ((crc32[0] ^ c32_sh[0]) ? 32'hEDB8_8320 : 32'h0);
            c32_sh <= {1'b0, c32_sh[7:1]};
            c32_n  <= c32_n - 4'd1;
        end
    end

    // ---- sequencer --------------------------------------------------------
    reg [7:0]  r1;
    reg        answered;
    reg [31:0] resp;             // extra response bytes, last one lowest
    reg [3:0]  cnt;              // bytes, polls
    reg [3:0]  tries;            // CMD0 attempts
    reg        closing;          // the busy being polled follows the stop token
    reg        aborting;         // a block was rejected; fcode already holds why
    reg [31:0] run_n;            // sectors in this CMD25
    reg [7:0]  fcode;
    reg [31:0] sess_count;

    always @(posedge clk) begin
        tx_go     <= 1'b0;
        tmr_load  <= 1'b0;
        crc7_clr  <= 1'b0;
        crc16_clr <= 1'b0;
        crc32_clr <= 1'b0;
        c32_load  <= 1'b0;
        max_upd   <= 1'b0;
        d_rdy     <= 1'b0;

        if (!rst_n) begin
            state <= S_IDLE; ret <= S_IDLE; cid <= C_CMD0;
            sd_cs_n <= 1'b1; fast <= 1'b0; pend <= 1'b0;
            tx_byte <= 8'hFF; tmr_val <= 32'd0;
            init_ok <= 1'b0; is_sdhc <= 1'b0; sess_open <= 1'b0;
            err_code <= 8'd0; fcode <= 8'd0;
            next_sector <= SECTOR_RESET; sectors_written <= 32'd0;
            sess_count <= 32'd0;
            h_count <= 32'd0; h_s0 <= 32'd0; h_tick <= 32'd0; h_unix <= 32'd0;
            idx <= 10'd0; cbyte <= 3'd0; cnt <= 4'd0; tries <= 4'd0;
            r1 <= 8'hFF; answered <= 1'b0; resp <= 32'd0;
            stop_pending <= 1'b0; hdr_pending <= 1'b0; hdr_sector <= 1'b0;
            hold_full <= 1'b0; hold <= 8'd0;
            run_full <= 1'b0; run_n <= 32'd0; closing <= 1'b0; aborting <= 1'b0;
            crc7_en <= 1'b0; crc16_en <= 1'b0;
        end else begin
            if (sector_load && !sess_open) next_sector <= sector_in;
            if (sess_open && (sess_stop || !enable)) stop_pending <= 1'b1;

            if (pulled) begin
                if (!aborting) fcode <= E_PULLED;    // the first error wins
                state <= S_FAIL;
                pend  <= 1'b0;
                tx_go <= 1'b0;
                sd_cs_n <= 1'b1;
                init_ok <= 1'b0;
            end else if (!enable && !sess_open && !pend
                         && state != S_IDLE && state != S_FAIL) begin
                state   <= S_IDLE;          // start-up abandoned between bytes
                sd_cs_n <= 1'b1;
            end else begin
                case (state)

                S_IDLE: begin
                    sd_cs_n <= 1'b1;
                    if (init_go && enable && !sess_open) begin
                        err_code <= 8'd0;
                        init_ok  <= 1'b0;
                        is_sdhc  <= 1'b0;
                        fast     <= 1'b0;
                        tmr_val  <= T_PWRUP;
                        tmr_load <= 1'b1;
                        state    <= S_PWRUP;
                    end else if (sess_start && enable && init_ok
                                 && err_code == 8'd0 && !sess_open) begin
                        h_count      <= sess_count + 32'd1;
                        sess_count   <= sess_count + 32'd1;
                        h_s0         <= sess_s0_off;
                        h_unix       <= sess_unix_s;
                        h_tick       <= tick;
                        sess_open    <= 1'b1;
                        stop_pending <= 1'b0;
                        hdr_pending  <= 1'b1;
                        hdr_sector   <= 1'b0;
                        hold_full    <= 1'b0;
                        state        <= S_SES_WAIT;
                    end
                end

                S_PWRUP: begin
                    if (!card_present) begin
                        fcode <= E_NOCARD;
                        state <= S_FAIL;
                    end else if (tmr_done && !tmr_load) begin
                        cnt   <= 4'd0;
                        state <= S_PRECLK;
                    end
                end

                S_PRECLK: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend <= 1'b0;
                        cnt  <= cnt + 4'd1;
                        if (cnt == 4'd9) begin
                            cid   <= C_CMD0;
                            tries <= 4'd0;
                            state <= S_CMD_PRE;
                        end
                    end
                end

                S_CMD_PRE: begin
                    if (!pend) begin
                        sd_cs_n <= 1'b0;
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                        crc7_clr <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        cbyte <= 3'd0;
                        state <= S_CMD_SEND;
                    end
                end

                S_CMD_SEND: begin
                    if (!pend) begin
                        tx_byte <= cmd_byte; tx_go <= 1'b1; pend <= 1'b1;
                        crc7_en <= (cbyte != 3'd5);
                    end else if (done) begin
                        pend  <= 1'b0;
                        cbyte <= cbyte + 3'd1;
                        if (cbyte == 3'd5) begin
                            cnt   <= 4'd0;
                            state <= (cid == C_CMD12) ? S_STUFF : S_CMD_R1;
                        end
                    end
                end

                S_STUFF: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_CMD_R1;
                    end
                end

                S_CMD_R1: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend <= 1'b0;
                        cnt  <= cnt + 4'd1;
                        if (cid == C_CMD12) begin
                            if (!rx[7] || cnt == 4'd7) state <= S_BUSY;
                        end else if (!rx[7]) begin
                            r1       <= rx;
                            answered <= 1'b1;
                            cnt      <= 4'd0;
                            if ((cid == C_CMD8  && !rx[2]) ||
                                (cid == C_CMD58 && rx == 8'h00) ||
                                 cid == C_CMD13)
                                state <= S_CMD_EXTRA;
                            else
                                state <= S_CMD_EVAL;
                        end else if (cnt == 4'd7) begin
                            r1       <= 8'hFF;
                            answered <= 1'b0;
                            state    <= S_CMD_EVAL;
                        end
                    end
                end

                S_CMD_EXTRA: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend <= 1'b0;
                        resp <= {resp[23:0], rx};
                        cnt  <= cnt + 4'd1;
                        if (cnt == ((cid == C_CMD13) ? 4'd0 : 4'd3)) state <= S_CMD_EVAL;
                    end
                end

                S_CMD_EVAL: begin
                    state <= S_TAIL;
                    ret   <= S_CMD_PRE;
                    case (cid)
                        C_CMD0: begin
                            if (answered && r1 == 8'h01) begin
                                cid <= C_CMD8;
                            end else if (tries == 4'd9) begin
                                fcode <= E_CMD0; state <= S_FAIL;
                            end else begin
                                tries <= tries + 4'd1;
                            end
                        end
                        C_CMD8: begin
                            if (answered && r1[2]) begin
                                fcode <= E_OLD; state <= S_FAIL;
                            end else if (!answered || r1[7:1] != 7'd0 || resp[11:0] != 12'h1AA) begin
                                fcode <= E_CMD8; state <= S_FAIL;
                            end else begin
                                cid      <= C_CMD55;
                                tmr_val  <= T_INIT;
                                tmr_load <= 1'b1;
                            end
                        end
                        C_CMD55: begin
                            if (!answered || r1[7:1] != 7'd0) begin
                                fcode <= E_ACMD; state <= S_FAIL;
                            end else begin
                                cid <= C_ACMD41;
                            end
                        end
                        C_ACMD41: begin
                            if (answered && r1 == 8'h00) begin
                                cid <= C_CMD58;
                            end else if (!answered || r1 != 8'h01 || tmr_done) begin
                                fcode <= E_ACMD; state <= S_FAIL;
                            end else begin
                                cid <= C_CMD55;
                            end
                        end
                        C_CMD58: begin
                            if (!answered || r1 != 8'h00) begin
                                fcode <= E_OCR; state <= S_FAIL;
                            end else if (!resp[30]) begin
                                fcode <= E_SC; state <= S_FAIL;
                            end else begin
                                is_sdhc <= 1'b1;
                                ret     <= S_INIT_DONE;
                            end
                        end
                        C_CMD25: begin
                            if (!answered || r1 != 8'h00) begin
                                fcode <= E_CMD25; state <= S_FAIL;
                            end else begin
                                run_n    <= 32'd0;
                                run_full <= 1'b0;
                                state    <= S_GAP25;    // chip select stays low
                            end
                        end
                        default: begin                  // CMD13
                            if (!answered || r1 != 8'h00 || resp[7:0] != 8'h00) begin
                                fcode <= E_WRITE; state <= S_FAIL;
                            end else begin
                                ret <= S_SES_WAIT;
                            end
                        end
                    endcase
                end

                S_TAIL: begin
                    if (!pend) begin
                        sd_cs_n <= 1'b1;
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= ret;
                    end
                end

                S_INIT_DONE: begin
                    fast    <= 1'b1;
                    init_ok <= 1'b1;
                    state   <= S_IDLE;
                end

                S_SES_WAIT: begin
                    if (hdr_pending || hold_full) begin
                        cid   <= C_CMD25;
                        state <= S_CMD_PRE;
                    end else if (take) begin
                        hold      <= d_data;
                        hold_full <= 1'b1;
                    end else if (stopping) begin
                        sess_open <= 1'b0;
                        state     <= S_IDLE;
                    end else begin
                        d_rdy <= 1'b1;
                    end
                end

                S_GAP25: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_BOUND;
                    end
                end

                S_BOUND: begin
                    if (hdr_pending || hold_full) begin
                        state <= S_TOKEN;
                    end else if (take) begin
                        hold      <= d_data;
                        hold_full <= 1'b1;
                        state     <= S_TOKEN;
                    end else if (run_full || stopping || (tmr_done && !tmr_load)) begin
                        state <= S_STOPTOK;
                    end else begin
                        d_rdy <= 1'b1;
                    end
                end

                S_TOKEN: begin
                    if (!pend) begin
                        tx_byte <= 8'hFC; tx_go <= 1'b1; pend <= 1'b1;
                        crc16_clr <= 1'b1;
                        crc32_clr <= 1'b1;
                        hdr_sector  <= hdr_pending;
                        hdr_pending <= 1'b0;
                        idx <= 10'd0;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_DATA;
                    end
                end

                S_DATA: begin
                    if (!pend) begin
                        // With no byte to hand and no stop, nothing is given to
                        // the engine and the card's clock stands still.
                        if (hdr_sector) begin
                            tx_byte  <= h_byte; tx_go <= 1'b1; pend <= 1'b1;
                            c32_load <= !in_crc;
                            crc16_en <= 1'b1;
                        end else if (hold_full) begin
                            tx_byte   <= hold; tx_go <= 1'b1; pend <= 1'b1;
                            hold_full <= 1'b0;
                            crc16_en  <= 1'b1;
                        end else if (take) begin
                            tx_byte  <= d_data; tx_go <= 1'b1; pend <= 1'b1;
                            crc16_en <= 1'b1;
                        end else if (stopping) begin
                            tx_byte  <= 8'h00; tx_go <= 1'b1; pend <= 1'b1;
                            crc16_en <= 1'b1;
                        end else begin
                            d_rdy <= 1'b1;
                        end
                    end else if (done) begin
                        pend <= 1'b0;
                        idx  <= idx + 10'd1;
                        if (idx == 10'd511) begin
                            crc16_en <= 1'b0;
                            state    <= S_CRC_HI;
                        end
                    end
                end

                S_CRC_HI: begin
                    if (!pend) begin
                        tx_byte <= crc16[15:8]; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_CRC_LO;
                    end
                end

                S_CRC_LO: begin
                    if (!pend) begin
                        tx_byte <= crc16[7:0]; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_RESP;
                    end
                end

                S_RESP: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend <= 1'b0;
                        if (rx[4:0] == 5'b00101) begin
                            closing <= 1'b0;
                            state   <= S_BUSY;
                        end else begin
                            // Chip select stays low: the write is still open.
                            // An empty socket reads 0xFF here too, hence the
                            // look at the raw switch.
                            fcode    <= cd_n_sync            ? E_PULLED :
                                        (rx[4:0] == 5'b01011) ? E_DCRC   :
                                        (rx[4:0] == 5'b01101) ? E_WRITE  : E_RESP;
                            aborting <= 1'b1;
                            cid      <= C_CMD12;
                            cbyte    <= 3'd0;
                            crc7_clr <= 1'b1;
                            state    <= S_CMD_SEND;
                        end
                    end
                end

                S_BUSY: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend <= 1'b0;
                        if (rx == 8'hFF) begin
                            max_upd <= 1'b1;
                            if (aborting) begin
                                ret   <= S_FAIL;
                                state <= S_TAIL;
                            end else if (closing) begin
                                cid   <= C_CMD13;
                                ret   <= S_CMD_PRE;
                                state <= S_TAIL;
                            end else begin
                                // A card pulled just now also reads 0xFF:
                                // do not count a sector on its say-so.
                                if (!cd_n_sync) begin
                                    next_sector     <= next_sector + 32'd1;
                                    sectors_written <= sectors_written + 32'd1;
                                end
                                run_n    <= run_n + 32'd1;
                                run_full <= (run_n == BURST_M1);
                                tmr_val  <= T_IDLE;
                                tmr_load <= 1'b1;
                                state    <= S_BOUND;
                            end
                        end else if (busy_over) begin
                            max_upd <= 1'b1;
                            if (aborting) begin
                                ret   <= S_FAIL;      // the rejection stands
                                state <= S_TAIL;
                            end else begin
                                fcode <= E_BUSY;
                                state <= S_FAIL;
                            end
                        end
                    end
                end

                S_STOPTOK: begin
                    if (!pend) begin
                        tx_byte <= 8'hFD; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend  <= 1'b0;
                        state <= S_STOPGAP;
                    end
                end

                S_STOPGAP: begin
                    if (!pend) begin
                        tx_byte <= 8'hFF; tx_go <= 1'b1; pend <= 1'b1;
                    end else if (done) begin
                        pend    <= 1'b0;
                        closing <= 1'b1;
                        state   <= S_BUSY;
                    end
                end

                default: begin                          // S_FAIL
                    sd_cs_n   <= 1'b1;
                    init_ok   <= 1'b0;
                    sess_open <= 1'b0;
                    hold_full <= 1'b0;
                    crc7_en   <= 1'b0;
                    crc16_en  <= 1'b0;
                    // Whatever else went wrong, a card that is no longer there
                    // explains it.
                    if (err_code == 8'd0)
                        err_code <= (cd_n_sync && fcode != E_NOCARD && !aborting)
                                    ? E_PULLED : fcode;
                    aborting <= 1'b0;
                    state <= S_IDLE;
                end

                endcase
            end
        end
    end

endmodule

`default_nettype wire
