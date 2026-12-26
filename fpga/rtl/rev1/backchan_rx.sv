// ============================================================================
// backchan_rx.sv -- messages from the ESP: UART receiver and frame parser.
// ----------------------------------------------------------------------------
// One UART line (8N1, idle high) brings frames of
//
//     C3  type  length  payload (0..16, little-endian)  CRC low  CRC high
//
// with CRC-16/CCITT-FALSE (polynomial 1021, start FFFF, no reflection, no
// final XOR) over type, length and payload. Known types are 01 ACK, 02 RANGE,
// 03 TIME and 04 LINK; each gives a one-clock strobe with its fields. Nothing
// leaves the module before the CRC has been checked. (DESIGN.md section 8.)
//
// Why there is a buffer. A damaged or truncated frame can claim bytes of the
// good frame behind it. So no byte is thrown away until it is known not to
// start a good frame: when a try fails, the parser goes back to the byte after
// that try's C3 and reads again. Each buffer entry also holds the tick at which
// the byte arrived, so a frame parsed late still carries the right time.
//
// The receiver is its own, not uart_rx: that one drops a byte with a bad stop
// bit without saying so, and the frame would silently be one byte short.
// ============================================================================

`default_nettype none

module backchan_rx #(
    parameter int CLK_HZ   = 96_000_000,
    parameter int BAUD     = 115_200,
    parameter int GAP_CLKS = CLK_HZ / 50     // 20 ms: longest idle time inside a frame
) (
    input  wire        clk,            // 96 MHz
    input  wire        rst_n,          // synchronous, active low
    input  wire        enable,         // level: 0 = ignore the line, forget any part frame
    input  wire        clear,          // strobe: zero the four counters
    input  wire        rx,             // asynchronous, idle high (sdio_d[1], after its pad flop)
    input  wire [31:0] tick,           // free-running 96 MHz time base

    output reg         ack_stb,        // one clock: ACK received
    output reg  [31:0] ack_off,        // everything below this offset has reached the PC
    output reg         range_stb,      // one clock: RANGE received
    output reg  [31:0] range_from,     // first offset to send again
    output reg  [31:0] range_to,       // end of the range (not included)
    output reg         time_stb,       // one clock: TIME received
    output reg  [31:0] time_unix_s,    // seconds
    output reg  [15:0] time_ms,        // milliseconds, as sent, not range-checked
    output reg  [31:0] time_tick,      // tick at which the frame's first byte arrived
    output reg         link_stb,       // one clock: LINK received
    output reg  [7:0]  link_state,     // 0 = down, 1 = up, as sent, not range-checked

    output reg  [31:0] msgs_good,      // accepted frames of types 01 to 04
    output reg  [31:0] msgs_unknown,   // frames of another type with a good CRC
    output reg  [31:0] err_crc,        // whole frame, wrong CRC
    output reg  [31:0] err_frame       // bad stop bit, stray byte, wrong length, gap
);

    localparam int DIV   = CLK_HZ / BAUD;
    localparam int GAP_W = $clog2(GAP_CLKS + 1);

    localparam logic [7:0] SYNC = 8'hC3;
    localparam logic [7:0] T_ACK = 8'h01, T_RANGE = 8'h02, T_TIME = 8'h03, T_LINK = 8'h04;
    localparam logic [1:0] K_BYTE = 2'd0, K_BAD = 2'd1, K_GAP = 2'd2;

    // synthesis translate_off
    initial begin
        if (DIV < 32)      $fatal(1, "backchan_rx: CLK_HZ / BAUD must be at least 32");
        if (GAP_CLKS < 10 * DIV)
            $fatal(1, "backchan_rx: GAP_CLKS must be at least one character");
    end
    // synthesis translate_on

    // ---------------- receiver ----------------
    wire [7:0] u_data;
    wire       u_valid, u_bad, u_idle;

    backchan_uart #(.DIV(DIV)) u_uart (
        .clk(clk), .rst_n(rst_n), .enable(enable), .rx(rx),
        .data(u_data), .valid(u_valid), .bad(u_bad), .idle(u_idle));

    // ---------------- gap counter ----------------
    // Exactly one GAP entry per idle period of GAP_CLKS.
    reg [GAP_W-1:0] gap_cnt;
    reg             gap_sent;

    wire gap_hit = !u_valid && !u_bad && !gap_sent && (gap_cnt == GAP_W'(GAP_CLKS));

    always @(posedge clk) begin
        if (!rst_n || !enable || u_valid || u_bad) begin
            gap_cnt  <= '0;
            gap_sent <= 1'b0;
        end else if (gap_hit) begin
            gap_sent <= 1'b1;
        end else if (u_idle && !gap_sent) begin
            gap_cnt <= gap_cnt + 1'b1;
        end
    end

    // ---------------- buffer ----------------
    // 32 entries of {kind, tick, byte}. A try is at most 21 entries and a
    // rescan is much shorter than one character, so it cannot fill.
    reg [41:0] mem [0:31];
    reg [41:0] q;
    reg [4:0]  wp;          // write
    reg [4:0]  sp;          // start of the current try
    reg [4:0]  rp;          // next entry to read

    wire       we   = u_valid || u_bad || gap_hit;
    wire [1:0] kind = u_valid ? K_BYTE : u_bad ? K_BAD : K_GAP;

    always @(posedge clk) begin
        if (we) mem[wp] <= {kind, tick, u_data};
        q <= mem[rp];
    end

    always @(posedge clk) begin
        if (!rst_n || !enable) wp <= 5'd0;
        else if (we)           wp <= wp + 5'd1;
    end

    // synthesis translate_off
    always @(posedge clk)
        if (rst_n && enable && we && (5'(wp + 5'd1) == sp))
            $fatal(1, "backchan_rx: buffer overflow");
    // synthesis translate_on

    // ---------------- parser ----------------
    function automatic [15:0] crc16_step(input [15:0] state, input [7:0] d);
        reg [15:0] c;
        integer    i;
        begin
            c = state ^ {d, 8'd0};
            for (i = 0; i < 8; i = i + 1)
                c = (c << 1) ^ (c[15] ? 16'h1021 : 16'd0);
            crc16_step = c;
        end
    endfunction

    wire [1:0]  q_kind = q[41:40];
    wire [31:0] q_tick = q[39:8];
    wire [7:0]  q_data = q[7:0];

    reg        p_use;       // 0: P_WAIT (address on the memory), 1: P_USE (q holds it)
    reg [4:0]  idx;         // entries taken in this try
    reg [4:0]  quiet;       // further start positions whose failure is not counted
    reg [31:0] first_tick;
    reg [7:0]  ftype;
    reg [4:0]  flen;
    reg [15:0] crc;
    reg [7:0]  crc_lo;
    reg [63:0] pl;          // payload, shifted in from the top

    wire known = (ftype == T_ACK) || (ftype == T_RANGE) ||
                 (ftype == T_TIME) || (ftype == T_LINK);

    // The length byte on q, judged against the type already stored.
    wire len_ok = (q_data <= 8'd16) &&
                  (ftype == T_ACK   ? q_data == 8'd4 :
                   ftype == T_RANGE ? q_data == 8'd8 :
                   ftype == T_TIME  ? q_data == 8'd6 :
                   ftype == T_LINK  ? q_data == 8'd1 : 1'b1);

    wire at_crc_lo = (idx == 5'd3 + flen);
    wire at_crc_hi = (idx == 5'd4 + flen);

    // What the entry on q does to this try.
    reg fail_frame, fail_crc, accept;

    always @* begin
        fail_frame = 1'b0;
        fail_crc   = 1'b0;
        accept     = 1'b0;
        if (p_use) begin
            if (idx == 5'd0) begin
                fail_frame = (q_kind != K_GAP) && !(q_kind == K_BYTE && q_data == SYNC);
            end else if (q_kind != K_BYTE) begin
                fail_frame = 1'b1;
            end else if (idx == 5'd2) begin
                fail_frame = !len_ok;
            end else if (idx > 5'd2 && at_crc_hi) begin
                if ({q_data, crc_lo} == crc) accept   = 1'b1;
                else                         fail_crc = 1'b1;
            end
        end
    end

    wire fail  = fail_frame || fail_crc;
    wire count = fail && (quiet == 5'd0);

    always @(posedge clk) begin
        if (!rst_n || !enable) begin
            p_use <= 1'b0;
            sp    <= 5'd0;
            rp    <= 5'd0;
            idx   <= 5'd0;
            quiet <= 5'd0;
        end else if (!p_use) begin
            if (rp != wp) p_use <= 1'b1;
        end else begin
            p_use <= 1'b0;
            if (fail) begin
                // Back to the byte after the one this try started at.
                sp  <= sp + 5'd1;
                rp  <= sp + 5'd1;
                idx <= 5'd0;
                if (!count)                  quiet <= quiet - 5'd1;
                else if (fail_crc && known)  quiet <= 5'd4 + flen;   // rest of this frame
                else                         quiet <= 5'd20;         // rest of the longest
            end else if (accept) begin
                sp    <= rp + 5'd1;
                rp    <= rp + 5'd1;
                idx   <= 5'd0;
                quiet <= 5'd0;
            end else begin
                rp <= rp + 5'd1;
                if (idx == 5'd0 && q_kind == K_GAP) begin
                    sp    <= rp + 5'd1;
                    quiet <= 5'd0;
                end else begin
                    idx <= idx + 5'd1;
                end
            end
        end
    end

    // Frame contents. No reset: every register is written before it is used.
    always @(posedge clk) begin
        if (p_use) begin
            if (idx == 5'd0) begin
                first_tick <= q_tick;
                crc        <= 16'hFFFF;
            end else if (idx == 5'd1) begin
                ftype <= q_data;
                crc   <= crc16_step(crc, q_data);
            end else if (idx == 5'd2) begin
                flen <= q_data[4:0];
                crc  <= crc16_step(crc, q_data);
            end else if (at_crc_lo) begin
                crc_lo <= q_data;
            end else if (!at_crc_hi) begin
                pl  <= {q_data, pl[63:8]};
                crc <= crc16_step(crc, q_data);
            end
        end
    end

    // ---------------- outputs ----------------
    wire take = accept && enable;

    always @(posedge clk) begin
        ack_stb   <= 1'b0;
        range_stb <= 1'b0;
        time_stb  <= 1'b0;
        link_stb  <= 1'b0;
        if (!rst_n) begin
            ack_off     <= 32'd0;
            range_from  <= 32'd0;
            range_to    <= 32'd0;
            time_unix_s <= 32'd0;
            time_ms     <= 16'd0;
            time_tick   <= 32'd0;
            link_state  <= 8'd0;
        end else if (take) begin
            case (ftype)
                T_ACK: begin
                    ack_stb <= 1'b1;
                    ack_off <= pl[63:32];
                end
                T_RANGE: begin
                    range_stb  <= 1'b1;
                    range_from <= pl[31:0];
                    range_to   <= pl[63:32];
                end
                T_TIME: begin
                    time_stb    <= 1'b1;
                    time_unix_s <= pl[47:16];
                    time_ms     <= pl[63:48];
                    time_tick   <= first_tick;
                end
                T_LINK: begin
                    link_stb   <= 1'b1;
                    link_state <= pl[63:56];
                end
                default: ;
            endcase
        end
    end

    // Counters wrap. clear wins over an increment and works while disabled.
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            msgs_good    <= 32'd0;
            msgs_unknown <= 32'd0;
            err_crc      <= 32'd0;
            err_frame    <= 32'd0;
        end else if (enable) begin
            if (accept && known)     msgs_good    <= msgs_good + 32'd1;
            if (accept && !known)    msgs_unknown <= msgs_unknown + 32'd1;
            if (count && fail_crc)   err_crc      <= err_crc + 32'd1;
            if (count && fail_frame) err_frame    <= err_frame + 32'd1;
        end
    end

endmodule

// ============================================================================
// backchan_uart -- 8N1 receiver that reports a bad stop bit.
// ----------------------------------------------------------------------------
// As in uart_rx the bit timer restarts at every start bit. After a bad stop
// bit it waits for the line to be high again, so a line stuck low counts once
// and not once per character.
// ============================================================================
module backchan_uart #(
    parameter int DIV = 833            // clocks per bit, CLK_HZ / BAUD
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       enable,          // 0: hold in reset (not the synchroniser)
    input  wire       rx,              // asynchronous
    output reg  [7:0] data,            // the byte, with valid
    output reg        valid,           // one clock: a byte with a good stop bit
    output reg        bad,             // one clock: a byte whose stop bit was low
    output wire       idle             // 1 in R_HIGH and R_IDLE
);

    localparam int HALF  = DIV / 2;
    localparam int CNT_W = $clog2(DIV);

    localparam logic [2:0] R_HIGH = 3'd0, R_IDLE = 3'd1, R_START = 3'd2,
                           R_DATA = 3'd3, R_STOP = 3'd4;

    (* ASYNC_REG = "TRUE" *) reg [1:0] sync;

    always @(posedge clk) begin
        if (!rst_n) sync <= 2'b11;
        else        sync <= {sync[0], rx};
    end

    wire rx_s = sync[1];

    reg [2:0]       state;
    reg [CNT_W-1:0] cnt;
    reg [2:0]       bit_idx;

    wire full_bit = (cnt == CNT_W'(DIV - 1));
    wire half_bit = (cnt == CNT_W'(HALF - 1));

    assign idle = (state == R_HIGH) || (state == R_IDLE);

    always @(posedge clk) begin
        valid <= 1'b0;
        bad   <= 1'b0;
        cnt   <= cnt + 1'b1;
        if (!rst_n || !enable) begin
            state   <= R_HIGH;
            cnt     <= '0;
            bit_idx <= 3'd0;
            if (!rst_n) data <= 8'd0;
        end else begin
            case (state)
                R_HIGH: begin
                    cnt <= '0;
                    if (rx_s) state <= R_IDLE;
                end
                R_IDLE: begin
                    cnt <= '0;
                    if (!rx_s) state <= R_START;
                end
                R_START: if (half_bit) begin
                    cnt     <= '0;
                    bit_idx <= 3'd0;
                    // High again at the centre: a glitch, not a start bit.
                    state   <= rx_s ? R_IDLE : R_DATA;
                end
                R_DATA: if (full_bit) begin
                    cnt     <= '0;
                    data    <= {rx_s, data[7:1]};       // low bit first
                    bit_idx <= bit_idx + 3'd1;
                    if (bit_idx == 3'd7) state <= R_STOP;
                end
                R_STOP: if (full_bit) begin
                    cnt <= '0;
                    if (rx_s) begin
                        valid <= 1'b1;
                        state <= R_IDLE;
                    end else begin
                        bad   <= 1'b1;
                        state <= R_HIGH;
                    end
                end
                default: state <= R_HIGH;
            endcase
        end
    end

endmodule

`default_nettype wire
