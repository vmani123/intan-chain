// ============================================================================
// link_fifo.sv -- the live side of link_tx: whole-record admission into a
// byte FIFO.
// ----------------------------------------------------------------------------
// The push stream (DESIGN.md 4.1) has no ready, so the only honest choice is
// made at the first byte: either the whole record fits, in which case its room
// is reserved there and then from prs_len, or the record is ignored to its end
// and reported once. Half a record can therefore never reach the ESP.
//
// The memory is 9 bits wide: the byte and a mark on the first byte of each
// record. The mark travels with the data into the transfer slots, and it is
// how the shifter finds bytes 12-15 of every record without any table.
//
// A record is offered to the assembler only once its last byte is stored.
// Lengths wait in a small queue of their own so the assembler can ask "does the
// next one fit?" before it reads a byte. No record is shorter than 28 bytes,
// so 2,048 bytes hold at most 73 records and a 128-entry queue cannot fill.
//
// The stream is registered once on the way in; prs_valid may have gaps and the
// next prs_sop may follow prs_eop with none.
// ============================================================================

`default_nettype none

module link_fifo #(
    parameter int LIVE_BYTES = 2048,        // a power of two
    parameter int AW         = $clog2(LIVE_BYTES)
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire            enable,          // low: nothing is admitted

    input  wire            prs_valid,
    input  wire [7:0]      prs_data,
    input  wire            prs_sop,
    input  wire            prs_eop,
    input  wire [10:0]     prs_len,
    input  wire [31:0]     prs_off,

    // to the assembler
    output reg             have_rec,        // a complete record is waiting
    output reg  [10:0]     head_len,        // and this is its length
    input  wire            pop,             // one clock: the assembler takes it
    input  wire            rd_en,           // read the next byte
    output reg  [8:0]      rd_q,            // {first-byte mark, byte}, next clock

    output wire            refuse,          // this clock's record is being refused
    output reg             live_drop,       // the report, one clock later
    output reg  [31:0]     drop_off,
    output reg  [10:0]     drop_len,

    output reg             holding          // anything stored or arriving
);

    localparam [AW:0] CAP = (AW+1)'(LIVE_BYTES);

    reg [8:0]    mem [0:LIVE_BYTES-1];
    reg [10:0]   lenq [0:127];

    reg          p_valid, p_sop, p_eop;
    reg [7:0]    p_data;
    reg [10:0]   p_len;
    reg [31:0]   p_off;

    reg [AW-1:0] wptr, rptr;
    reg [AW:0]   free;                      // bytes not yet reserved
    reg          in_rec;                    // an admitted record is arriving
    reg [6:0]    lq_wr, lq_rd;
    reg [7:0]    nrec;                      // complete records stored

    wire start = p_valid && p_sop;
    wire admit = start && enable && ((AW+1)'(p_len) <= free);
    wire wr    = p_valid && (p_sop ? admit : in_rec);
    wire done  = wr && p_eop;
    assign refuse = start && !admit;

    // block RAM: one write port, one registered read port
    always @(posedge clk) begin
        if (wr) mem[wptr] <= {p_sop, p_data};
    end
    always @(posedge clk) begin
        if (rd_en) rd_q <= mem[rptr];
    end

    always @(posedge clk) begin
        if (admit) lenq[lq_wr] <= p_len;
        head_len <= lenq[lq_rd];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            p_valid   <= 1'b0;
            p_sop     <= 1'b0;
            p_eop     <= 1'b0;
            p_data    <= 8'h00;
            p_len     <= 11'd0;
            p_off     <= 32'd0;
            wptr      <= '0;
            rptr      <= '0;
            free      <= CAP;
            in_rec    <= 1'b0;
            lq_wr     <= 7'd0;
            lq_rd     <= 7'd0;
            nrec      <= 8'd0;
            have_rec  <= 1'b0;
            live_drop <= 1'b0;
            drop_off  <= 32'd0;
            drop_len  <= 11'd0;
            holding   <= 1'b0;
        end else begin
            p_valid <= prs_valid;
            p_sop   <= prs_sop;
            p_eop   <= prs_eop;
            p_data  <= prs_data;
            p_len   <= prs_len;
            p_off   <= prs_off;

            live_drop <= refuse;
            if (refuse) begin
                drop_off <= p_off;
                drop_len <= p_len;
            end

            if (wr) wptr <= wptr + 1'b1;
            if (rd_en) rptr <= rptr + 1'b1;
            free <= free - (admit ? (AW+1)'(p_len) : (AW+1)'(0)) + (AW+1)'(rd_en);

            if (admit)               in_rec <= !p_eop;
            else if (p_valid && p_eop) in_rec <= 1'b0;

            if (admit) lq_wr <= lq_wr + 1'b1;
            if (pop)   lq_rd <= lq_rd + 1'b1;
            nrec     <= nrec + 8'(done) - 8'(pop);
            have_rec <= (nrec != 8'd0) && !pop;

            holding <= p_valid || in_rec || (free != CAP);
        end
    end

endmodule

`default_nettype wire
