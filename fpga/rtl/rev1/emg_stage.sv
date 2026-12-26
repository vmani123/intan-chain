// ============================================================================
// emg_stage.sv -- channel stream in, one RAW16 or COMPRESSED payload per sample.
// ----------------------------------------------------------------------------
// Takes the stream of spi_master or pattern_gen (docs/rev1/DESIGN.md section
// 5.1), stores one sample, and offers it to rec_mux as record source 0. Raw is
// every channel in ascending order, each int16 low byte first. With codec_en
// high the sample first goes through fast_codec (docs/rev1/CODEC.md) and is sent
// coded if that is at most 252 bytes; keyframes and longer ones are sent raw.
//
// WHY THE STORE IS INDEXED BY `ch` AND NOT BY AN ARRIVAL COUNTER
//   spi_master emits 0, 32, 64, 96, 1, 33, ... so an arrival counter would give
//   a permuted payload with a correct header and length.
//
// WHY TWO BANKS
//   Neither producer can be stalled, so the next sample is written while this
//   one is still being sent. The write bank and the read bank always differ.
//
// WHY A LATE SAMPLE IS DROPPED WHOLE
//   If a sample completes while the last one has not fully left, it is counted
//   in emg_overruns and nothing else changes. The waiting sample keeps its data,
//   t_cap and flags; the next sample overwrites the dropped one. A sample that
//   completes on the very clock the last byte leaves is accepted.
//
// The store is read one word ahead: the next word is fetched on the clock that
// takes the high byte, so the source never pauses once rec_mux is ready. The
// coded payload is read the same way, one byte ahead.
//
// WHY ONE PAYLOAD BUFFER IS ENOUGH
//   The codec writes it only between a sample's acceptance and its offer. A new
//   sample is accepted only when the last byte of the one before is taken, so
//   the buffer is never read and written for two samples at once.
//
// WHY THE CLEAR WAITS, AND seq_clr LEAVES THIS MODULE
//   The counters go to zero at once. The restart of seq and of the codec waits
//   until no sample is held: a clear that reached rec_mux during a pass would
//   give the coded sample seq 0, and the decoder would take it for a loss.
//   seq_clr is combinational, so that a sample accepted on this clock already
//   gets the new number.
//
// WHY EVERYTHING IS LATCHED AT `commit`
//   codec_en, key_interval and the keyframe decision are read once, when the
//   sample is accepted, so the flags of a record always match its form. A
//   dropped sample never gets there, so it moves neither the codec state nor
//   the keyframe count.
// ============================================================================

`default_nettype none

module emg_stage #(
    parameter int N_CH = 128                    // channels per sample: a power of two, 2 to 128. The codec needs 128
) (
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     clear,          // strobe: zero the three counters now; restart seq and the codec between samples

    // channel stream from spi_master or pattern_gen, in any channel order
    input  wire                     valid,          // ch and value are live
    input  wire [$clog2(N_CH)-1:0]  ch,
    input  wire signed [15:0]       value,
    input  wire                     sample_done,    // on the same clock as the last valid
    input  wire [31:0]              tick,           // free-running 96 MHz time base

    input  wire                     flag_realistic, // header flags bit 0
    input  wire                     flag_codec,     // header flags bit 1 is this OR codec_en. rev1_core ties it to 0

    input  wire                     codec_en,       // level: 1 = codec on. Used when a sample is accepted
    input  wire [15:0]              key_interval,   // level: samples per keyframe, 0 and 1 = every sample. Used when a sample is accepted
    output wire                     seq_clr,        // strobe, combinational: the clear takes effect now. Drives rec_mux.seq_clr

    // record source 0, DESIGN 4.2
    output reg                      s_req,
    output wire [7:0]               s_type,         // 0 RAW16 or 2 COMPRESSED
    output reg  [7:0]               s_flags,        // {5'd0, keyframe, codec, realistic}, latched
    output wire [15:0]              s_nch,          // N_CH
    output reg  [31:0]              s_tcap,         // tick at sample_done
    output wire [8:0]               s_plen,         // 2 * N_CH, or the coded length
    input  wire                     s_gnt,
    output reg                      s_valid,
    input  wire                     s_ready,
    output wire [7:0]               s_data,

    output reg  [31:0]              emg_overruns,       // samples dropped; wraps
    output reg  [31:0]              emg_keyframes,      // keyframes offered; wraps
    output reg  [31:0]              emg_raw_fallbacks   // samples offered raw because the coded form was over 252 bytes; wraps
);

    localparam int CHW = $clog2(N_CH);

    reg            wr_bank;
    reg            full;        // the read bank holds a sample not yet fully sent
    reg            fetch;       // one clock: read word 0 of a new sample
    reg [CHW:0]    byte_idx;    // byte of the payload now on s_data
    reg [CHW:0]    last_idx;    // number of the last byte of the payload
    reg            coded;       // the payload on offer is the codec's
    reg [8:0]      plen_r;

    reg            restart;     // the next coded sample must be a keyframe
    reg            clr_pend;    // a clear waits for the slot
    reg            cstart;      // one clock after a commit with the codec on
    reg            key_l;       // the sample in the codec is a keyframe
    reg [15:0]     ki_l;        // its key_interval
    reg [15:0]     count;       // coded samples since the last keyframe

    wire take      = s_valid && s_ready;
    wire last_take = take && (byte_idx == last_idx);
    wire slot_free = !full || last_take;
    wire commit    = sample_done && slot_free;
    wire drop      = sample_done && !commit;

    wire clr_go    = (clear || clr_pend) && slot_free;
    assign seq_clr = clr_go;

    // clr_go: a clear on the very clock of sample_done makes that sample the first
    wire key_now   = codec_en && (restart || clr_go || count == 16'd0);

    // codec
    wire                 smp_en, codec_done, codec_fits;
    wire [CHW-1:0]       smp_ch;
    wire [8:0]           codec_len;
    wire [7:0]           pay_data;

    // ---- the store --------------------------------------------------------
    // Two banks of N_CH words, small enough that Vivado would pick LUT RAM
    // without the attribute. No reset: this is the block RAM coding style.
    (* ram_style = "block" *) reg [15:0] mem [0:2*N_CH-1];
    reg [15:0] rd_data;

    wire            rd_en = fetch || (take && byte_idx[0] && !last_take);
    wire [CHW-1:0]  rd_ch = fetch ? {CHW{1'b0}} : byte_idx[CHW:1] + 1'b1;

    // The codec reads it before the sample is offered, so the two readers never
    // want the port together.
    always @(posedge clk) begin
        if (valid)           mem[{wr_bank, ch}] <= value;
        if (rd_en || smp_en) rd_data            <= mem[{~wr_bank, smp_en ? smp_ch : rd_ch}];
    end

    // ---- store side -------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            wr_bank      <= 1'b0;
            full         <= 1'b0;
            s_tcap       <= '0;
            s_flags      <= '0;
            emg_overruns <= '0;
        end else begin
            if (commit) begin
                full    <= 1'b1;
                wr_bank <= ~wr_bank;
                s_tcap  <= tick;
                s_flags <= {5'd0, key_now, codec_en | flag_codec, flag_realistic};
            end else if (last_take) begin
                full <= 1'b0;
            end

            if (clear)     emg_overruns <= '0;
            else if (drop) emg_overruns <= emg_overruns + 32'd1;
        end
    end

    // ---- the decision per sample ------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            restart  <= 1'b1;
            clr_pend <= 1'b0;
            cstart   <= 1'b0;
            key_l    <= 1'b0;
            ki_l     <= '0;
            count    <= '0;
        end else begin
            clr_pend <= (clear || clr_pend) && !slot_free;

            // switching off, also for a moment, and a clear both ask for a keyframe
            if (commit && codec_en)      restart <= 1'b0;
            else if (!codec_en || clr_go) restart <= 1'b1;

            cstart <= commit && codec_en;
            if (commit) begin
                key_l <= key_now;
                ki_l  <= key_interval;
                if (key_now) count <= '0;
            end
            // a clock later, so that this is not behind the decision above
            if (cstart)
                count <= ({1'b0, count} + 17'd1 >= {1'b0, ki_l}) ? 16'd0 : count + 16'd1;
        end
    end

    // ---- the codec --------------------------------------------------------
    // Between "a sample is complete in the store" and "a record is offered".
    fast_codec #(.N_CH(N_CH), .MAX_BYTES(252)) u_codec (
        .clk(clk), .rst_n(rst_n),
        .start(cstart), .key(key_l), .busy(),
        .smp_en(smp_en), .smp_ch(smp_ch), .smp_data(rd_data),
        .done(codec_done), .fits(codec_fits), .len(codec_len),
        .rd_en(coded && (fetch || (take && !last_take))),
        .rd_addr(fetch ? 8'd0 : 8'(byte_idx) + 8'd1),
        .rd_data(pay_data));

    wire offer_go = (commit && !codec_en) || codec_done;
    // after a keyframe pass the bit total is 0, so `fits` alone would say yes
    wire go_coded = codec_done && !key_l && codec_fits;

    always @(posedge clk) begin
        if (!rst_n) begin
            coded    <= 1'b0;
            plen_r   <= 9'(2 * N_CH);
            last_idx <= {(CHW+1){1'b1}};            // 2*N_CH - 1
        end else if (offer_go) begin
            coded    <= go_coded;
            plen_r   <= go_coded ? codec_len : 9'(2 * N_CH);
            last_idx <= go_coded ? (CHW+1)'(codec_len - 9'd1) : {(CHW+1){1'b1}};
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            emg_keyframes     <= '0;
            emg_raw_fallbacks <= '0;
        end else if (clear) begin
            emg_keyframes     <= '0;
            emg_raw_fallbacks <= '0;
        end else if (codec_done) begin
            if (key_l)            emg_keyframes     <= emg_keyframes + 32'd1;
            else if (!codec_fits) emg_raw_fallbacks <= emg_raw_fallbacks + 32'd1;
        end
    end

    // ---- offer side -------------------------------------------------------
    assign s_type = coded ? 8'd2 : 8'd0;        // COMPRESSED or RAW16
    assign s_nch  = 16'(N_CH);
    assign s_plen = plen_r;
    assign s_data = coded       ? pay_data
                  : byte_idx[0] ? rd_data[15:8] : rd_data[7:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            s_req    <= 1'b0;
            s_valid  <= 1'b0;
            fetch    <= 1'b0;
            byte_idx <= '0;
        end else begin
            if (s_gnt) s_req <= 1'b0;
            if (offer_go) s_req <= 1'b1;
            fetch <= offer_go;

            if (take)      byte_idx <= byte_idx + 1'b1;
            if (last_take) s_valid  <= 1'b0;
            if (fetch) begin
                s_valid  <= 1'b1;
                byte_idx <= '0;
            end
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && commit && codec_en && N_CH != 128)
            $fatal(1, "emg_stage: the codec needs N_CH = 128, not %0d", N_CH);
    end
    // synthesis translate_on

endmodule

`default_nettype wire
