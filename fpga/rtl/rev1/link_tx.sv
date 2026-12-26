// ============================================================================
// link_tx.sv -- records out to the ESP (DESIGN.md 5.4).
// ----------------------------------------------------------------------------
// Three pieces in a row, each with a memory between it and the next so that
// none of them ever has to hurry:
//
//   link_fifo   takes the live push stream, admitting whole records or none
//   link_asm    packs whole records, live first and backfill behind, into
//               transfer slots of at most MAX_XFER bytes
//   link_shift  sends a finished slot over QSPI, patching t_tx into each record
//
// The split is what keeps the live path short: a record is never held back by
// the bus, only by the transfer it is waiting to fill (xfer_recs, or
// xfer_timeout), and at most two transfers holding backfill can be ahead of it.
//
// Nothing is lost silently. A live record that cannot be taken is reported with
// its stream offset and length (live_drop); everything taken stays until it has
// been sent, whatever link_en, enable and esp_ready do. Only reset discards.
//
// The counters move when a transfer's WR_DONE pulse ends, with xfer_pulse.
// bytes_sent counts record bytes, not xfer_fixed padding.
//
// The board top puts one flip-flop on each pad; nothing here does.
// ============================================================================

`default_nettype none

module link_tx #(
    parameter int MAX_XFER   = 1420,
    parameter int NSLOT      = 4,
    parameter int LIVE_BYTES = 2048,
    parameter int CS_GAP     = 8,           // clocks of cs_n high between WRDMA and WR_DONE
    parameter int SEG_GAP    = 960,         // clocks of cs_n high after WR_DONE (10 us)
    parameter int DUMMY_CYC  = 8,
    parameter int DIV_MIN    = 2,           // the ESP32-C5 slave is specified to 40 MHz
    parameter logic [7:0] CMD_BYTE  = 8'h23,
    parameter logic [7:0] DONE_BYTE = 8'h27,
    parameter logic [7:0] ADDR_BYTE = 8'h00
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [31:0]  tick,

    input  wire         prs_valid,
    input  wire [7:0]   prs_data,
    input  wire         prs_sop,
    input  wire         prs_eop,
    input  wire [10:0]  prs_len,
    input  wire [31:0]  prs_off,

    input  wire         bf_valid,
    output wire         bf_ready,
    input  wire [7:0]   bf_data,
    input  wire         bf_sop,
    input  wire         bf_eop,
    input  wire [10:0]  bf_len,

    input  wire         esp_ready,
    input  wire         link_en,
    input  wire         enable,

    input  wire [3:0]   xfer_recs,
    input  wire [31:0]  xfer_timeout,
    input  wire [7:0]   qspi_div,
    input  wire         xfer_fixed,

    output wire         qspi_sclk,
    output wire         qspi_cs_n,
    output wire [3:0]   qspi_dq_out,
    output wire         qspi_dq_oe,

    output wire         live_drop,
    output wire [31:0]  drop_off,
    output wire [10:0]  drop_len,

    output reg  [31:0]  xfers_sent,
    output reg  [31:0]  recs_live,
    output reg  [31:0]  recs_backfill,
    output reg  [31:0]  live_drops,
    output reg  [31:0]  bytes_sent,
    output reg          xfer_pulse,
    output reg          busy
);

    localparam int SW = $clog2(NSLOT);
    localparam int XW = $clog2(MAX_XFER);

    wire             have_rec, pop, fifo_rd, fifo_holding, refuse;
    wire [10:0]      head_len;
    wire [8:0]       fifo_q;

    wire             sh_avail, sh_release, asm_holding, active;
    wire [SW-1:0]    sh_slot;
    wire [10:0]      sh_len;
    wire [5:0]       sh_nlive, sh_nbf;
    wire [SW+XW-1:0] sh_addr;
    wire [8:0]       sh_q;

    link_fifo #(.LIVE_BYTES(LIVE_BYTES)) u_fifo (
        .clk(clk), .rst_n(rst_n), .enable(enable),
        .prs_valid(prs_valid), .prs_data(prs_data), .prs_sop(prs_sop),
        .prs_eop(prs_eop), .prs_len(prs_len), .prs_off(prs_off),
        .have_rec(have_rec), .head_len(head_len), .pop(pop),
        .rd_en(fifo_rd), .rd_q(fifo_q),
        .refuse(refuse), .live_drop(live_drop), .drop_off(drop_off), .drop_len(drop_len),
        .holding(fifo_holding)
    );

    link_asm #(.MAX_XFER(MAX_XFER), .NSLOT(NSLOT)) u_asm (
        .clk(clk), .rst_n(rst_n), .tick(tick), .link_en(link_en), .enable(enable),
        .xfer_recs(xfer_recs), .xfer_timeout(xfer_timeout),
        .have_rec(have_rec), .head_len(head_len), .pop(pop),
        .fifo_rd(fifo_rd), .fifo_q(fifo_q),
        .bf_valid(bf_valid), .bf_ready(bf_ready), .bf_data(bf_data),
        .bf_sop(bf_sop), .bf_eop(bf_eop), .bf_len(bf_len),
        .sh_avail(sh_avail), .sh_slot(sh_slot), .sh_len(sh_len),
        .sh_nlive(sh_nlive), .sh_nbf(sh_nbf), .sh_release(sh_release),
        .sh_addr(sh_addr), .sh_q(sh_q),
        .holding(asm_holding)
    );

    link_shift #(
        .MAX_XFER(MAX_XFER), .SW(SW), .CS_GAP(CS_GAP), .SEG_GAP(SEG_GAP),
        .DUMMY_CYC(DUMMY_CYC), .DIV_MIN(DIV_MIN), .CMD_BYTE(CMD_BYTE),
        .DONE_BYTE(DONE_BYTE), .ADDR_BYTE(ADDR_BYTE)
    ) u_shift (
        .clk(clk), .rst_n(rst_n), .tick(tick),
        .esp_ready(esp_ready), .link_en(link_en), .enable(enable),
        .qspi_div(qspi_div), .xfer_fixed(xfer_fixed),
        .sh_avail(sh_avail), .sh_slot(sh_slot), .sh_len(sh_len),
        .sh_release(sh_release), .sh_addr(sh_addr), .sh_q(sh_q),
        .qspi_sclk(qspi_sclk), .qspi_cs_n(qspi_cs_n),
        .qspi_dq_out(qspi_dq_out), .qspi_dq_oe(qspi_dq_oe),
        .active(active)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            xfers_sent    <= 32'd0;
            recs_live     <= 32'd0;
            recs_backfill <= 32'd0;
            live_drops    <= 32'd0;
            bytes_sent    <= 32'd0;
            xfer_pulse    <= 1'b0;
            busy          <= 1'b0;
        end else begin
            xfer_pulse <= sh_release;
            if (sh_release) begin
                xfers_sent    <= xfers_sent + 32'd1;
                recs_live     <= recs_live + 32'(sh_nlive);
                recs_backfill <= recs_backfill + 32'(sh_nbf);
                bytes_sent    <= bytes_sent + 32'(sh_len);
            end
            // counts on the edge at which live_drop rises
            if (refuse) live_drops <= live_drops + 32'd1;
            busy <= fifo_holding || asm_holding || active;
        end
    end

endmodule

`default_nettype wire
