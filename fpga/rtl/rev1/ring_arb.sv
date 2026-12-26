// ============================================================================
// ring_arb.sv -- shares the PSRAM bus port between the writer and two readers.
// ----------------------------------------------------------------------------
// Fixed priority: writer, reader A, reader B. One burst at a time, so a
// reader that has finished a read knows that every byte of it was on the bus
// before anything the writer was granted afterwards.
//
// The next burst is chosen in the clock of b_done, so a writer whose request
// is already waiting loses only two ticks between bursts.
//
// This is the only place that turns a stream offset into a chip and an address
// in it. With two chips one offset bit picks the chip; a half-size part uses
// one address bit less.
// ============================================================================

`default_nettype none

module ring_arb #(
    parameter int CHIP_AW = 24
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         ring_chips,
    input  wire               ring_half,

    // client 0 writer, 1 reader A, 2 reader B; client i at [i*W +: W]
    input  wire [2:0]         c_req,      // held, with c_off and c_len, until c_gnt
    input  wire [3*32-1:0]    c_off,      // stream offset
    input  wire [3*7-1:0]     c_len,
    output wire [2:0]         c_gnt,      // one clock
    output wire [2:0]         c_done,     // one clock
    output wire [2:0]         c_rvalid,   // c_rdata is this client's
    output wire [7:0]         c_rdata,
    output wire               c_wpop,     // client 0 only
    input  wire [7:0]         c_wdata,    // client 0 only
    output wire               idle,       // no burst open and none asked for

    output reg                b_req,      // bus port, DESIGN 4.4
    output reg                b_we,
    output reg                b_chip,
    output reg  [CHIP_AW-1:0] b_addr,
    output reg  [6:0]         b_len,
    input  wire               b_gnt,
    output wire [7:0]         b_wdata,
    input  wire               b_wpop,
    input  wire [7:0]         b_rdata,
    input  wire               b_rvalid,
    input  wire               b_done
);

    localparam [1:0] A_IDLE = 2'd0, A_REQ = 2'd1, A_BUSY = 2'd2;

    reg [1:0] state;
    reg [1:0] own;

    wire [1:0]  pick = c_req[0] ? 2'd0 : c_req[1] ? 2'd1 : 2'd2;
    wire [31:0] off  = c_off[pick*32 +: 32];
    wire [6:0]  len  = c_len[pick*7 +: 7];

    wire two  = (ring_chips == 2'b11);
    wire chip = two ? (ring_half ? off[CHIP_AW-1] : off[CHIP_AW]) : ring_chips[1];
    wire [CHIP_AW-1:0] addr = ring_half ? {1'b0, off[CHIP_AW-2:0]} : off[CHIP_AW-1:0];

    wire choose = (c_req != 3'b000) && (state == A_IDLE || (state == A_BUSY && b_done));

    assign c_gnt    = {2'b00, b_gnt}    << own;
    assign c_done   = {2'b00, b_done}   << own;
    assign c_rvalid = {2'b00, b_rvalid} << own;
    assign c_rdata  = b_rdata;
    assign c_wpop   = b_wpop;
    assign b_wdata  = c_wdata;
    assign idle     = (state == A_IDLE) && (c_req == 3'b000);

    always @(posedge clk) begin
        if (!rst_n) begin
            state  <= A_IDLE;
            own    <= 2'd0;
            b_req  <= 1'b0;
            b_we   <= 1'b0;
            b_chip <= 1'b0;
            b_addr <= '0;
            b_len  <= 7'd0;
        end else begin
            if (state == A_REQ && b_gnt) begin
                b_req <= 1'b0;
                state <= A_BUSY;
            end
            if (state == A_BUSY && b_done) state <= A_IDLE;
            if (choose) begin
                own    <= pick;
                b_we   <= (pick == 2'd0);
                b_chip <= chip;
                b_addr <= addr;
                b_len  <= len;
                b_req  <= 1'b1;
                state  <= A_REQ;
            end
        end
    end

endmodule

`default_nettype wire
