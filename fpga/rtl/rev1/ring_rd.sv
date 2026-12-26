// ============================================================================
// ring_rd.sv -- reads whole records back out of the PSRAM ring.
// ----------------------------------------------------------------------------
// The reader walks the stream from one record to the next. It never hands out
// a record that is torn, stale or damaged, and every byte it passes over is
// reported on skip and counted in lost_bytes.
//
// WHY A WHOLE-RECORD BUFFER
//   The consumer may hold o_ready low for as long as it likes. If bytes came
//   straight from the PSRAM, the writer could overwrite the rest of a record
//   whose start had already left. So the record is read into a 512-byte block
//   RAM first, checked, and then sent from there.
//
// THE CHECKS
//   Before reading: the offset is below wr_done_off and not too close to being
//   overwritten. In the header: magic, the offset field, payload_len at most
//   256, and the length does not reach past wr_done_off. After reading: the
//   writer has still not come round (wr_head is looked at only now, and the
//   bus does one burst at a time, so this covers every byte read), and the CRC
//   is right.
//
// WHERE A JUMP LANDS
//   ring_find looks in the boundary index for the first indexed record after
//   cur_off that is still 2*GUARD away from the writer.
//
// Unknown values from the memory model must count as bad, so every byte from
// the bus is tested in a plain `if` with the good case first.
// ============================================================================

`default_nettype none

module ring_rd #(
    parameter int BURST_MAX = 32,
    parameter int IDX_SHIFT = 16,
    parameter int IXW       = 9
) (
    input  wire               clk,
    input  wire               rst_n,

    input  wire               start,      // strobe; ignored while busy
    input  wire [31:0]        from_off,
    input  wire [31:0]        to_off,
    input  wire               follow,
    input  wire               stop,       // strobe; ignored while not busy
    input  wire               clear,      // strobe: zero lost_bytes
    output reg                busy,
    output reg                done,
    output reg  [31:0]        cur_off,
    output reg                skip,
    output reg  [31:0]        skip_from,
    output reg  [31:0]        skip_to,
    output reg  [31:0]        lost_bytes,
    output wire               at_rest,    // idle, or waiting with nothing asked of the bus

    input  wire               ring_ready,
    input  wire               wr_any,
    input  wire [31:0]        wr_done_off,
    input  wire [31:0]        wr_head,
    input  wire [31:0]        first_off,
    input  wire               first_vld,
    input  wire [31:0]        lim_all,
    input  wire [31:0]        lim_jump,
    input  wire [31:0]        lim_keep,
    output wire [IXW-1:0]     ix_addr,
    input  wire [30:0]        ix_data,

    output reg                c_req,      // client port of ring_arb
    output reg  [31:0]        c_off,
    output reg  [6:0]         c_len,
    input  wire               c_gnt,
    input  wire               c_done,
    input  wire [7:0]         c_rdata,
    input  wire               c_rvalid,

    output reg                o_valid,    // pull stream, DESIGN 4.3
    input  wire               o_ready,
    output wire [7:0]         o_data,
    output reg                o_sop,
    output reg                o_eop,
    output reg  [10:0]        o_len
);

    localparam [3:0] R_IDLE = 4'd0,
                     R_PRE  = 4'd1,
                     R_CHK  = 4'd2,
                     R_LOAD = 4'd3,
                     R_POST = 4'd4,
                     R_EMIT = 4'd5,
                     R_FIND = 4'd6,
                     R_JUMP = 4'd7,
                     R_END  = 4'd8;

    reg [3:0]  state;
    reg [1:0]  ph;                  // step inside R_POST, R_FIND and R_JUMP
    reg        stop_q;
    reg [31:0] to_q;
    reg        follow_q;

    // registered in R_PRE (and d_age again in R_POST)
    reg        d_ok, d_fv;
    reg [31:0] d_avail, d_age, d_first, d_to;

    reg [31:0] tgt;                 // where a jump wants to go
    reg [31:0] new_off;             // where it goes

    // load
    reg [10:0] need, rq, cnt;
    reg        hdr_bad, hdr_ok;
    reg [7:0]  p_lo;
    reg        p_hi;
    reg        rv_q;
    reg [7:0]  rd_q;
    reg [31:0] crc;
    wire [31:0] crc_next;

    crc32_byte u_crc (.crc_in(crc), .data(rd_q), .crc_out(crc_next));

    wire [8:0]  plen  = {p_hi, p_lo};
    wire [8:0]  plen3 = plen + 9'd3;
    wire [10:0] len_h = 11'd28 + {2'b00, plen3[8:2], 2'b00};

    // the next request
    wire [31:0] req_off = cur_off + 32'(rq);
    wire [10:0] room    = 11'd1024 - {1'b0, req_off[9:0]};
    wire [10:0] left    = need - rq;
    wire [10:0] m1      = (left < 11'(BURST_MAX)) ? left : 11'(BURST_MAX);
    wire [10:0] m2      = (m1 < room) ? m1 : room;

    // the search
    reg         f_go;
    reg [31:0]  f_a, f_b;
    wire [31:0] f_ab  = f_b - f_a;
    wire [31:0] f_lo  = f_ab[31] ? f_a : f_b;       // the later of the two
    wire        f_found;
    wire [31:0] f_t;

    ring_find #(.IDX_SHIFT(IDX_SHIFT), .IXW(IXW)) u_find (
        .clk(clk), .rst_n(rst_n), .go(f_go), .lo(f_lo), .hi(wr_done_off),
        .ix_addr(ix_addr), .ix_data(ix_data), .found(f_found), .t(f_t));

    wire [31:0] to_d = tgt - to_q;

    // the record buffer
    (* ram_style = "block" *) reg [7:0] rbuf [0:511];
    reg [8:0]  ra;
    reg [7:0]  bq;
    wire [8:0] ra_n = (o_valid && o_ready) ? ra + 9'd1 : ra;

    always @(posedge clk) begin
        if (rv_q) rbuf[cnt[8:0]] <= rd_q;
        bq <= rbuf[ra_n];
    end

    assign o_data  = bq;
    assign at_rest = (state == R_IDLE) ||
                     ((state == R_PRE || state == R_CHK) && !ring_ready);

    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            state      <= R_IDLE;
            ph         <= 2'd0;
            stop_q     <= 1'b0;
            to_q       <= 32'd0;
            follow_q   <= 1'b0;
            d_ok       <= 1'b0;
            d_fv       <= 1'b0;
            d_avail    <= 32'd0;
            d_age      <= 32'd0;
            d_first    <= 32'd0;
            d_to       <= 32'd0;
            tgt        <= 32'd0;
            new_off    <= 32'd0;
            need       <= 11'd0;
            rq         <= 11'd0;
            cnt        <= 11'd0;
            hdr_bad    <= 1'b0;
            hdr_ok     <= 1'b0;
            p_lo       <= 8'd0;
            p_hi       <= 1'b0;
            rv_q       <= 1'b0;
            rd_q       <= 8'd0;
            crc        <= 32'd0;
            f_go       <= 1'b0;
            f_a        <= 32'd0;
            f_b        <= 32'd0;
            ra         <= 9'd0;
            busy       <= 1'b0;
            done       <= 1'b0;
            cur_off    <= 32'd0;
            skip       <= 1'b0;
            skip_from  <= 32'd0;
            skip_to    <= 32'd0;
            lost_bytes <= 32'd0;
            c_req      <= 1'b0;
            c_off      <= 32'd0;
            c_len      <= 7'd0;
            o_valid    <= 1'b0;
            o_sop      <= 1'b0;
            o_eop      <= 1'b0;
            o_len      <= 11'd0;
        end else begin
            done <= 1'b0;
            skip <= 1'b0;
            f_go <= 1'b0;
            ra   <= ra_n;
            if (stop && busy) stop_q <= 1'b1;

            rv_q <= c_rvalid && (state == R_LOAD);
            if (c_rvalid) rd_q <= c_rdata;

            // ---- data side of a load ----------------------------------------
            if (rv_q) begin
                cnt <= cnt + 11'd1;
                crc <= crc_next;
                case (cnt)
                    11'd0:  if (rd_q == 8'h5A) ; else hdr_bad <= 1'b1;
                    11'd1:  if (rd_q == 8'hA5) ; else hdr_bad <= 1'b1;
                    11'd18: for (i = 0; i < 8; i = i + 1)
                                if (rd_q[i] == 1'b1) p_lo[i] <= 1'b1; else p_lo[i] <= 1'b0;
                    11'd19: if (rd_q == 8'h00)                       p_hi <= 1'b0;
                            else if (rd_q == 8'h01 && p_lo == 8'h00) p_hi <= 1'b1;
                            else                                     hdr_bad <= 1'b1;
                    11'd20: if (rd_q == cur_off[7:0])   ; else hdr_bad <= 1'b1;
                    11'd21: if (rd_q == cur_off[15:8])  ; else hdr_bad <= 1'b1;
                    11'd22: if (rd_q == cur_off[23:16]) ; else hdr_bad <= 1'b1;
                    11'd23: if (rd_q == cur_off[31:24]) ; else hdr_bad <= 1'b1;
                    default: ;
                endcase
            end

            case (state)
                R_IDLE: if (start && !stop) begin
                    cur_off  <= from_off;
                    to_q     <= to_off;
                    follow_q <= follow;
                    busy     <= 1'b1;
                    stop_q   <= 1'b0;
                    state    <= R_PRE;
                end

                R_PRE: begin
                    d_ok    <= ring_ready && wr_any;
                    d_avail <= wr_done_off - cur_off;
                    d_age   <= wr_head - cur_off;
                    d_first <= cur_off - first_off;
                    d_to    <= cur_off - to_q;
                    d_fv    <= first_vld;
                    state   <= R_CHK;
                end

                R_CHK: begin
                    ph <= 2'd0;
                    if (stop_q || stop) begin
                        state <= R_END;
                    end else if (!follow_q && !d_to[31]) begin
                        state <= R_END;
                    end else if (!d_ok || d_avail[31] || d_avail == 32'd0) begin
                        state <= R_PRE;
                    end else if (d_fv && d_first[31]) begin
                        tgt   <= first_off;
                        state <= R_JUMP;
                    end else if (d_age > lim_jump) begin
                        state <= R_FIND;
                    end else if (d_avail < 32'd28) begin
                        state <= R_FIND;
                    end else begin
                        need    <= 11'd28;
                        rq      <= 11'd0;
                        cnt     <= 11'd0;
                        hdr_bad <= 1'b0;
                        hdr_ok  <= 1'b0;
                        crc     <= 32'hFFFF_FFFF;
                        state   <= R_LOAD;
                    end
                end

                R_LOAD: begin
                    // request side
                    if (c_req) begin
                        if (c_gnt) begin
                            c_req <= 1'b0;
                            rq    <= rq + 11'(c_len);
                        end
                    end else if (rq < need) begin
                        c_off <= req_off;
                        c_len <= m2[6:0];
                        c_req <= 1'b1;
                    end
                    // The header is complete after 24 bytes. The length is used
                    // then, so the second request is up before the first burst
                    // ends. A bad header is left only when all 28 bytes are in,
                    // so that no byte is still on its way.
                    if (cnt == 11'd24 && !hdr_ok && !hdr_bad) begin
                        if (32'(len_h) <= d_avail) begin
                            need   <= len_h;
                            o_len  <= len_h;
                            hdr_ok <= 1'b1;
                        end
                    end
                    if (hdr_ok && cnt == need) begin
                        ph    <= 2'd0;
                        state <= R_POST;
                    end else if (!hdr_ok && cnt == 11'd28) begin
                        ph    <= 2'd0;
                        state <= R_FIND;
                    end
                end

                R_POST: begin
                    if (ph == 2'd0) begin
                        d_age <= wr_head - cur_off;
                        ph    <= 2'd1;
                    end else begin
                        ph <= 2'd0;
                        if (d_age > lim_all) begin
                            state <= R_FIND;
                        end else if (stop_q || stop) begin
                            state <= R_END;
                        end else if (crc == 32'hDEBB20E3) begin
                            ra    <= 9'd0;
                            state <= R_EMIT;
                        end else begin
                            tgt   <= cur_off + 32'(o_len);
                            state <= R_JUMP;
                        end
                    end
                end

                R_EMIT: begin
                    o_valid <= 1'b1;
                    o_eop   <= (11'(ra_n) == o_len - 11'd1);
                    if (!o_valid) o_sop <= 1'b1;
                    else if (o_ready) o_sop <= 1'b0;
                    if (o_valid && o_ready && o_eop) begin
                        o_valid <= 1'b0;
                        o_eop   <= 1'b0;
                        cur_off <= cur_off + 32'(o_len);
                        state   <= R_PRE;
                    end
                end

                R_FIND: begin
                    if (ph == 2'd0) begin
                        f_a <= cur_off + 32'd1;
                        f_b <= wr_head - lim_keep;
                        ph  <= 2'd1;
                    end else if (ph == 2'd1) begin
                        f_go <= 1'b1;
                        ph   <= 2'd2;
                    end else if (f_found && !f_go) begin
                        tgt   <= f_t;
                        ph    <= 2'd0;
                        state <= R_JUMP;
                    end
                end

                R_JUMP: begin
                    if (ph == 2'd0) begin
                        new_off <= (!follow_q && !to_d[31] && to_d != 32'd0) ? to_q : tgt;
                        ph      <= 2'd1;
                    end else begin
                        ph         <= 2'd0;
                        skip       <= 1'b1;
                        skip_from  <= cur_off;
                        skip_to    <= new_off;
                        lost_bytes <= lost_bytes + (new_off - cur_off);
                        cur_off    <= new_off;
                        state      <= R_PRE;
                    end
                end

                R_END: begin
                    busy   <= 1'b0;
                    done   <= 1'b1;
                    stop_q <= 1'b0;
                    state  <= R_IDLE;
                end

                default: state <= R_IDLE;
            endcase

            if (clear) lost_bytes <= 32'd0;
        end
    end

endmodule

// ----------------------------------------------------------------------------
// ring_find -- the first indexed record at or after lo and before hi.
// ----------------------------------------------------------------------------
// Looks at one index entry per block, from the block of lo on. hi is the end
// of the last whole record, so it is a record boundary too and is the answer
// when no entry fits. Entries left from an earlier lap show by their offset.
// A new go starts the search again.
// ----------------------------------------------------------------------------
module ring_find #(
    parameter int IDX_SHIFT = 16,
    parameter int IXW       = 9
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               go,         // strobe; lo and hi are taken here
    input  wire [31:0]        lo,         // oldest offset wanted
    input  wire [31:0]        hi,         // a value wr_done_off has had
    output reg  [IXW-1:0]     ix_addr,
    input  wire [30:0]        ix_data,
    output reg                found,      // strobe
    output reg  [31:0]        t           // the answer, held until the next one
);

    localparam int BW = 32 - IDX_SHIFT;

    localparam [1:0] F_IDLE = 2'd0, F_TEST = 2'd1, F_WAIT = 2'd2, F_USE = 2'd3;

    reg [1:0]    state;
    reg [BW-1:0] k;
    reg [31:0]   lo_q, hi_q;

    wire [31:0] k_off = {k, {IDX_SHIFT{1'b0}}};
    wire [31:0] d_k   = k_off - hi_q;
    wire [31:0] e     = {ix_data[29:0], 2'b00};
    wire [31:0] d_lo  = e - lo_q;
    wire [31:0] d_hi  = e - hi_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            state   <= F_IDLE;
            k       <= '0;
            lo_q    <= 32'd0;
            hi_q    <= 32'd0;
            ix_addr <= '0;
            found   <= 1'b0;
            t       <= 32'd0;
        end else begin
            found <= 1'b0;
            case (state)
                F_TEST: if (!d_k[31]) begin
                    t     <= hi_q;
                    found <= 1'b1;
                    state <= F_IDLE;
                end else begin
                    ix_addr <= k[IXW-1:0];
                    state   <= F_WAIT;
                end
                F_WAIT: state <= F_USE;
                F_USE: if (ix_data[30] && !d_lo[31] && d_hi[31]) begin
                    t     <= e;
                    found <= 1'b1;
                    state <= F_IDLE;
                end else begin
                    k     <= k + 1'b1;
                    state <= F_TEST;
                end
                default: ;
            endcase
            if (go) begin
                lo_q  <= lo;
                hi_q  <= hi;
                k     <= lo[31:IDX_SHIFT];
                found <= 1'b0;
                state <= F_TEST;
            end
        end
    end

endmodule

`default_nettype wire
