// ============================================================================
// crc32_byte.sv -- one byte of the zlib CRC-32, as pure logic.
// ----------------------------------------------------------------------------
// Takes the running state and one byte and gives the state after that byte.
// The polynomial is the reflected 0xEDB88320, so zlib.crc32 on the host checks
// what the FPGA computes, with no bit reversal on either side.
//
// The USER of this module starts the state at 32'hFFFF_FFFF and inverts the
// final state. The module does neither, so that the same step serves a running
// checksum over any number of bytes, with gaps between them.
//
// Eight bit steps are unrolled by a constant-bound loop. At one byte per clock
// and 96 MHz that is a short XOR tree, so no table and no block RAM.
// ============================================================================

`default_nettype none

module crc32_byte (
    input  wire [31:0] crc_in,    // running state, before this byte
    input  wire [7:0]  data,      // the byte
    output wire [31:0] crc_out    // running state, after this byte
);

    function automatic [31:0] step(input [31:0] state, input [7:0] d);
        reg [31:0] c;
        integer    i;
        begin
            c = state ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1)
                c = (c >> 1) ^ (c[0] ? 32'hEDB88320 : 32'd0);
            step = c;
        end
    endfunction

    assign crc_out = step(crc_in, data);

endmodule

`default_nettype wire
