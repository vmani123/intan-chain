// ============================================================================
// emg_stage.sv -- channel stream in, one RAW16 payload per sample out.
// ----------------------------------------------------------------------------
// Takes the stream of spi_master or pattern_gen (docs/rev1/DESIGN.md section
// 5.1), stores one sample, and offers it to rec_mux as record source 0: every
// channel in ascending order, each int16 low byte first.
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
// takes the high byte, so the source never pauses once rec_mux is ready.
// ============================================================================

`default_nettype none

module emg_stage #(
    parameter int N_CH = 128                    // channels per sample: a power of two, 2 to 128
) (
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     clear,          // strobe: zero emg_overruns

    // channel stream from spi_master or pattern_gen, in any channel order
    input  wire                     valid,          // ch and value are live
    input  wire [$clog2(N_CH)-1:0]  ch,
    input  wire signed [15:0]       value,
    input  wire                     sample_done,    // on the same clock as the last valid
    input  wire [31:0]              tick,           // free-running 96 MHz time base

    input  wire                     flag_realistic, // header flags bit 0
    input  wire                     flag_codec,     // header flags bit 1

    // record source 0, DESIGN 4.2
    output reg                      s_req,
    output wire [7:0]               s_type,         // 0 (RAW16) in this package
    output reg  [7:0]               s_flags,        // {6'd0, flag_codec, flag_realistic}, latched
    output wire [15:0]              s_nch,          // N_CH
    output reg  [31:0]              s_tcap,         // tick at sample_done
    output wire [8:0]               s_plen,         // 2 * N_CH
    input  wire                     s_gnt,
    output reg                      s_valid,
    input  wire                     s_ready,
    output wire [7:0]               s_data,

    output reg  [31:0]              emg_overruns    // samples dropped; wraps
);

    localparam int CHW = $clog2(N_CH);

    reg            wr_bank;
    reg            full;        // the read bank holds a sample not yet fully sent
    reg            fetch;       // one clock: read word 0 of a new sample
    reg [CHW:0]    byte_idx;    // byte of the payload now on s_data

    wire take      = s_valid && s_ready;
    wire last_take = take && (byte_idx == {(CHW+1){1'b1}});     // 2*N_CH - 1
    wire commit    = sample_done && (!full || last_take);
    wire drop      = sample_done && !commit;

    // ---- the store --------------------------------------------------------
    // Two banks of N_CH words, small enough that Vivado would pick LUT RAM
    // without the attribute. No reset: this is the block RAM coding style.
    (* ram_style = "block" *) reg [15:0] mem [0:2*N_CH-1];
    reg [15:0] rd_data;

    wire            rd_en = fetch || (take && byte_idx[0] && !last_take);
    wire [CHW-1:0]  rd_ch = fetch ? {CHW{1'b0}} : byte_idx[CHW:1] + 1'b1;

    always @(posedge clk) begin
        if (valid) mem[{wr_bank, ch}] <= value;
        if (rd_en) rd_data            <= mem[{~wr_bank, rd_ch}];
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
                s_flags <= {6'd0, flag_codec, flag_realistic};
            end else if (last_take) begin
                full <= 1'b0;
            end

            if (clear)     emg_overruns <= '0;
            else if (drop) emg_overruns <= emg_overruns + 32'd1;
        end
    end

    // ************************************************************************
    // * C2 INSERTION POINT                                                   *
    // * The codec goes here, between "a sample is complete in the store" and *
    // * "a record is offered". It will delay offer_go, may read the store,   *
    // * and will choose the type, length, keyframe flag and payload bytes.   *
    // ************************************************************************
    wire offer_go = commit;

    // ---- offer side -------------------------------------------------------
    assign s_type = 8'd0;                       // RAW16
    assign s_nch  = 16'(N_CH);
    assign s_plen = 9'(2 * N_CH);
    assign s_data = byte_idx[0] ? rd_data[15:8] : rd_data[7:0];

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

endmodule

`default_nettype wire
