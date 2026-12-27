// ============================================================================
// port_sel.sv -- one of four headstage ports to the receiver, the rest idle.
// ----------------------------------------------------------------------------
// The DIP switch `conn_sel` (high = on, bit 0 = port A) picks the port. The
// lowest-numbered switch that is on wins; none on means port A. A register
// override (`ovr_en`, `ovr_port`) replaces the switch. The selected port gets
// chip select, clock and data; every other port sits idle (chip select high,
// clock low, data low). All four are idle while `rst_n` is low.
//
// UNUSED PORTS ARE SWITCHED OFF
//   An LVDS driver draws the same current whether or not its line moves, so
//   `p_off[k]` tells the pads to let go of port k. It is high for every port
//   that is neither in use nor asked for. A port that is asked for is switched
//   on first: its lines are driven, idle, for at least one clock before its
//   first chip select can fall. During reset no port is off: all are driven idle.
//   A headstage that is plugged into a port that is off sees open lines and may
//   take noise for commands. Its registers must be written again once the port
//   is selected.
//
// THE CHANGE WAITS FOR CHIP SELECT
//   `active_port` only moves at a clock edge where the core's `cs_n` is high.
//   A change inside a command would give one chip half a command and another
//   chip the other half. A change may land on the very edge where chip select
//   falls: the old port never sees it fall and the new one gets the whole
//   command.
//
// NOT PROMISED
//   A command always goes whole to one port, but a sample is many commands, so
//   one sample can mix two ports if the switch is moved while sampling. Up to
//   14 ticks of MISO after chip select rises are still being captured, so the
//   last command's bits may come from the new port. There is no debounce. All
//   accepted: it is a person moving a switch.
//
// NO REGISTER ON THE WAY THROUGH
//   The port outputs come from gates, so they add no clock. They may glitch
//   when `active_port` and `cs_n` move on the same edge, so they MUST go
//   through the pad flip-flops before they leave the chip.
// ============================================================================

`default_nettype none

module port_sel (
    input  wire        clk,           // 96 MHz
    input  wire        rst_n,         // synchronous, active low

    input  wire [3:0]  conn_sel,      // DIP switch, asynchronous, high = on; bit 0 = port A
    input  wire        ovr_en,        // 1: ovr_port selects, the switch is ignored
    input  wire [1:0]  ovr_port,      // 0..3 = A..D; synchronous to clk

    // core side
    input  wire        cs_n,
    input  wire        sclk,
    input  wire        mosi,
    output wire        miso0,         // the selected port's MISO1
    output wire        miso1,         // the selected port's MISO2

    // port side, bit k = port k. Register these in the pads
    output wire [3:0]  p_cs_n,
    output wire [3:0]  p_sclk,
    output wire [3:0]  p_mosi,
    output wire [3:0]  p_off,         // 1: port k not used, let its pads go
    input  wire [3:0]  p_miso1,
    input  wire [3:0]  p_miso2,

    output reg  [1:0]  active_port    // the port in use now
);

    (* ASYNC_REG = "TRUE" *) reg [3:0] sel_s1;
    (* ASYNC_REG = "TRUE" *) reg [3:0] sel_s2;

    wire [1:0] sw_port = sel_s2[0] ? 2'd0 :
                         sel_s2[1] ? 2'd1 :
                         sel_s2[2] ? 2'd2 :
                         sel_s2[3] ? 2'd3 : 2'd0;
    wire [1:0] want    = ovr_en ? ovr_port : sw_port;

    always @(posedge clk) begin
        if (!rst_n) begin
            sel_s1      <= 4'h0;
            sel_s2      <= 4'h0;
            active_port <= 2'd0;
        end else begin
            sel_s1 <= conn_sel;
            sel_s2 <= sel_s1;
            if (cs_n) active_port <= want;
        end
    end

    for (genvar k = 0; k < 4; k++) begin : g_port
        wire on = rst_n && (active_port == 2'(k));
        assign p_cs_n[k] = on ? cs_n : 1'b1;
        assign p_sclk[k] = on ? sclk : 1'b0;
        assign p_mosi[k] = on ? mosi : 1'b0;
        assign p_off[k]  = rst_n && (active_port != 2'(k)) && (want != 2'(k));
    end

    assign miso0 = p_miso1[active_port];
    assign miso1 = p_miso2[active_port];

endmodule

`default_nettype wire
