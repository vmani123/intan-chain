// ============================================================================
// rec_mux.sv -- payloads from several sources in, one stream of records out.
// ----------------------------------------------------------------------------
// Wraps each payload into the record of docs/rev1/DESIGN.md section 3:
//
//   24 header bytes | payload | zeros to a multiple of 4 | CRC-32
//
// and pushes it, one byte per clock at most, on the stream of section 4.1.
// Sources hand payloads over as in section 4.2: fixed priority, lowest index
// first, one record at a time and never interleaved.
//
// WHY THE HEADER FIELDS ARE COPIED WHEN THE SOURCE IS CHOSEN
//   A source with an empty payload has no "last byte" to hold its fields up to,
//   so the header is built from copies taken in the clock of the choice. The
//   length tests use the same copies.
//
// WHY THERE IS NO READY ON THE OUTPUT
//   Neither consumer may stall the producer. Each sees prs_len at sop and takes
//   or drops the whole record.
//
// SEQUENCE AND OFFSET
//   The sequence counters belong to the record type, not the source: RAW16 and
//   COMPRESSED share one, each sensor device has its own (the device is n_ch),
//   TIME and STATUS have one each. seq_clr zeroes them. The stream offset counts
//   every byte emitted and only rst_n clears it, because a record's address in
//   the ring is derived from it.
//
// t_tx is emitted as zero and the CRC covers it as zero, so the link can patch
// it later without recomputing anything.
//
// There is no memory here: a payload byte goes straight from the source to the
// output register.
// ============================================================================

`default_nettype none

module rec_mux #(
    parameter int NSRC = 4                  // sources; index 0 has the highest priority. 2 or more
) (
    input  wire                 clk,        // 96 MHz
    input  wire                 rst_n,      // synchronous, active low; the only thing that zeroes the offset
    input  wire                 seq_clr,    // strobe: zero the five sequence counters, not the offset

    // record sources, DESIGN 4.2. Source i uses bits [i*W +: W] of each vector
    input  wire [NSRC-1:0]      s_req,      // a record is ready; held until s_gnt
    input  wire [NSRC*8-1:0]    s_type,     // 0, 2, 3, 4 or 5
    input  wire [NSRC*8-1:0]    s_flags,    // copied to the header
    input  wire [NSRC*16-1:0]   s_nch,      // copied to the header; for type 3, the device (0 or 1)
    input  wire [NSRC*32-1:0]   s_tcap,     // copied to the header
    input  wire [NSRC*9-1:0]    s_plen,     // payload bytes, 0 to 256
    output reg  [NSRC-1:0]      s_gnt,      // one clock: this source's record is starting
    input  wire [NSRC-1:0]      s_valid,    // payload byte present
    output wire [NSRC-1:0]      s_ready,    // byte taken this clock when s_valid is also high
    input  wire [NSRC*8-1:0]    s_data,     // payload byte

    // push record stream, DESIGN 4.1. There is no ready
    output reg                  prs_valid,  // a byte is present this clock
    output reg  [7:0]           prs_data,   // the byte
    output reg                  prs_sop,    // with prs_valid: byte 0
    output reg                  prs_eop,    // with prs_valid: last CRC byte
    output reg  [10:0]          prs_len,    // total length L, stable from sop to eop
    output reg  [31:0]          prs_off,    // offset of byte 0, stable from sop to eop

    output wire [31:0]          emg_seq     // seq the next EMG record will get (for the TIME payload)
);

    localparam int SW = $clog2(NSRC);

    localparam [2:0] IDLE = 3'd0,
                     HDR  = 3'd1,
                     PAY  = 3'd2,
                     PAD  = 3'd3,
                     CRC  = 3'd4;

    localparam [7:0] T_RAW16 = 8'd0, T_COMP = 8'd2, T_SENSOR = 8'd3,
                     T_TIME  = 8'd4;

    reg [2:0]      state;
    reg [8:0]      cnt;            // byte number inside the current state

    // copies taken when the source is chosen
    reg [SW-1:0]   cur;
    reg [7:0]      r_type;
    reg [7:0]      r_flags;
    reg [15:0]     r_nch;
    reg [31:0]     r_tcap;
    reg [8:0]      r_plen;
    reg [31:0]     r_seq;

    reg [31:0]     off_cnt;        // stream offset of the next byte
    reg [31:0]     crc;

    reg [31:0]     seq_emg, seq_sens0, seq_sens1, seq_time, seq_stat;

    assign emg_seq = seq_emg;

    // ---- choice: the lowest requesting index ----
    reg [SW-1:0] pick;
    integer      i;
    always @* begin
        pick = '0;
        for (i = NSRC - 1; i >= 0; i = i - 1)
            if (s_req[i]) pick = i[SW-1:0];
    end

    wire [7:0]  pick_type  = s_type [pick*8  +: 8];
    wire [7:0]  pick_flags = s_flags[pick*8  +: 8];
    wire [15:0] pick_nch   = s_nch  [pick*16 +: 16];
    wire [31:0] pick_tcap  = s_tcap [pick*32 +: 32];
    wire [8:0]  pick_plen  = s_plen [pick*9  +: 9];

    // 259 is the largest value of plen + 3, so nine bits hold it.
    wire [8:0]  pick_plen3 = pick_plen + 9'd3;
    wire [10:0] pick_len   = 11'd28 + {2'b00, pick_plen3[8:2], 2'b00};

    // ---- which counter the chosen record uses ----
    wire cls_emg   = (pick_type == T_RAW16) || (pick_type == T_COMP);
    wire cls_sens0 = (pick_type == T_SENSOR) && !pick_nch[0];
    wire cls_sens1 = (pick_type == T_SENSOR) &&  pick_nch[0];
    wire cls_time  = (pick_type == T_TIME);
    wire cls_stat  = !(cls_emg || cls_sens0 || cls_sens1 || cls_time);

    wire [31:0] pick_seq = cls_emg   ? seq_emg
                         : cls_sens0 ? seq_sens0
                         : cls_sens1 ? seq_sens1
                         : cls_time  ? seq_time
                         :             seq_stat;

    assign s_ready = (state == PAY) ? ({{(NSRC-1){1'b0}}, 1'b1} << cur)
                                    : {NSRC{1'b0}};

    // ---- the byte of this clock ----
    reg [7:0] hdr_byte;
    always @* begin
        case (cnt[4:0])
            5'd0:    hdr_byte = 8'h5A;
            5'd1:    hdr_byte = 8'hA5;
            5'd2:    hdr_byte = r_type;
            5'd3:    hdr_byte = r_flags;
            5'd4:    hdr_byte = r_seq[7:0];
            5'd5:    hdr_byte = r_seq[15:8];
            5'd6:    hdr_byte = r_seq[23:16];
            5'd7:    hdr_byte = r_seq[31:24];
            5'd8:    hdr_byte = r_tcap[7:0];
            5'd9:    hdr_byte = r_tcap[15:8];
            5'd10:   hdr_byte = r_tcap[23:16];
            5'd11:   hdr_byte = r_tcap[31:24];
            5'd16:   hdr_byte = r_nch[7:0];
            5'd17:   hdr_byte = r_nch[15:8];
            5'd18:   hdr_byte = r_plen[7:0];
            5'd19:   hdr_byte = {7'd0, r_plen[8]};
            5'd20:   hdr_byte = prs_off[7:0];
            5'd21:   hdr_byte = prs_off[15:8];
            5'd22:   hdr_byte = prs_off[23:16];
            5'd23:   hdr_byte = prs_off[31:24];
            default: hdr_byte = 8'h00;              // 12..15: t_tx
        endcase
    end

    reg       emit;
    reg [7:0] byte_now;
    always @* begin
        emit     = 1'b0;
        byte_now = 8'h00;
        case (state)
            HDR:     begin emit = 1'b1;         byte_now = hdr_byte;          end
            PAY:     begin emit = s_valid[cur]; byte_now = s_data[cur*8 +: 8]; end
            PAD:     begin emit = 1'b1;         byte_now = 8'h00;             end
            CRC:     begin emit = 1'b1;         byte_now = ~crc[7:0];         end
            default: begin emit = 1'b0;         byte_now = 8'h00;             end
        endcase
    end

    wire [31:0] crc_next;
    crc32_byte u_crc (.crc_in(crc), .data(byte_now), .crc_out(crc_next));

    wire       hdr_last = (cnt == 9'd23);
    wire       pay_last = (cnt == r_plen - 9'd1);
    wire       pad_last = (cnt[1:0] == 2'd3 - r_plen[1:0]);   // 4 - plen[1:0] pad bytes
    wire       crc_last = (cnt[1:0] == 2'd3);

    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= IDLE;
            cnt       <= '0;
            cur       <= '0;
            r_type    <= '0;
            r_flags   <= '0;
            r_nch     <= '0;
            r_tcap    <= '0;
            r_plen    <= '0;
            r_seq     <= '0;
            off_cnt   <= '0;
            crc       <= 32'hFFFF_FFFF;
            seq_emg   <= '0;
            seq_sens0 <= '0;
            seq_sens1 <= '0;
            seq_time  <= '0;
            seq_stat  <= '0;
            s_gnt     <= '0;
            prs_valid <= 1'b0;
            prs_data  <= '0;
            prs_sop   <= 1'b0;
            prs_eop   <= 1'b0;
            prs_len   <= '0;
            prs_off   <= '0;
        end else begin
            s_gnt     <= '0;
            prs_valid <= emit;
            prs_sop   <= (state == HDR) && (cnt == 9'd0);
            prs_eop   <= (state == CRC) && crc_last;
            if (emit) begin
                prs_data <= byte_now;
                off_cnt  <= off_cnt + 32'd1;
                // In CRC the state is shifted out, low byte first.
                crc      <= (state == CRC) ? {8'd0, crc[31:8]} : crc_next;
            end

            case (state)
                IDLE: begin
                    if (|s_req) begin
                        state       <= HDR;
                        cnt         <= '0;
                        cur         <= pick;
                        r_type      <= pick_type;
                        r_flags     <= pick_flags;
                        r_nch       <= pick_nch;
                        r_tcap      <= pick_tcap;
                        r_plen      <= pick_plen;
                        r_seq       <= pick_seq;
                        prs_off     <= off_cnt;
                        prs_len     <= pick_len;
                        crc         <= 32'hFFFF_FFFF;
                        s_gnt[pick] <= 1'b1;
                        if (cls_emg)   seq_emg   <= seq_emg   + 32'd1;
                        if (cls_sens0) seq_sens0 <= seq_sens0 + 32'd1;
                        if (cls_sens1) seq_sens1 <= seq_sens1 + 32'd1;
                        if (cls_time)  seq_time  <= seq_time  + 32'd1;
                        if (cls_stat)  seq_stat  <= seq_stat  + 32'd1;
                    end
                end

                HDR: begin
                    if (hdr_last) begin
                        state <= (r_plen == 9'd0) ? CRC : PAY;
                        cnt   <= '0;
                    end else begin
                        cnt <= cnt + 9'd1;
                    end
                end

                PAY: begin
                    if (s_valid[cur]) begin
                        if (pay_last) begin
                            state <= (r_plen[1:0] == 2'd0) ? CRC : PAD;
                            cnt   <= '0;
                        end else begin
                            cnt <= cnt + 9'd1;
                        end
                    end
                end

                PAD: begin
                    if (pad_last) begin
                        state <= CRC;
                        cnt   <= '0;
                    end else begin
                        cnt <= cnt + 9'd1;
                    end
                end

                CRC: begin
                    if (crc_last) begin
                        state <= IDLE;
                        cnt   <= '0;
                    end else begin
                        cnt <= cnt + 9'd1;
                    end
                end

                default: state <= IDLE;
            endcase

            // Written last, so it wins over the increment above. The record
            // being chosen on this clock has already read the old number.
            if (seq_clr) begin
                seq_emg   <= '0;
                seq_sens0 <= '0;
                seq_sens1 <= '0;
                seq_time  <= '0;
                seq_stat  <= '0;
            end
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && state == IDLE && |s_req) begin
            if (pick_plen > 9'd256)
                $fatal(1, "rec_mux: source %0d payload of %0d bytes", pick, pick_plen);
            if (!(cls_emg || cls_sens0 || cls_sens1 || cls_time || pick_type == 8'd5))
                $fatal(1, "rec_mux: source %0d illegal type %0d", pick, pick_type);
            if (pick_type == T_SENSOR && pick_nch > 16'd1)
                $fatal(1, "rec_mux: source %0d sensor device %0d", pick, pick_nch);
        end
    end
    // synthesis translate_on

endmodule

`default_nettype wire
