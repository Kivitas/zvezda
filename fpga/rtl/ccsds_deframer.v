// CCSDS telecommand deframer (host -> FPGA). Behaves like zvezda.ccsds.packet.PacketFramer
// restricted to telecommands: a candidate must have version 0, type 1 (TC), secondary header flag,
// APID 0x280-0x2FF, sequence flags 11, a data length of 10..MAX_PAYLOAD+10 bytes and a good
// CRC-16. Otherwise one byte is discarded and the search restarts, so no packet hidden behind
// garbage or a false header is lost. Received bytes are kept in a 2^AW byte ring (block RAM) to
// allow that rewind; parsing is two cycles per byte, far faster than any UART.
//
// Output: m_apid/m_seq/m_len are stable while m_valid; one beat per payload byte with m_last on
// the final one. An empty payload gives a single beat with m_empty = m_last = 1.
// The 8-byte time field is checked by the CRC but not forwarded.
module ccsds_deframer #(
    parameter MAX_PAYLOAD = 32,
    parameter AW = 8              // 2^AW must be >= MAX_PAYLOAD + 16
) (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  s_data,
    input  wire        s_valid,
    output wire        s_ready,

    output wire [10:0] m_apid,
    output reg  [13:0] m_seq,
    output wire [15:0] m_len,     // payload bytes
    output wire [7:0]  m_data,
    output wire        m_valid,
    input  wire        m_ready,
    output wire        m_last,
    output wire        m_empty,

    output reg         crc_error,   // one-cycle strobe
    output reg  [15:0] crc_errors   // saturating count
);
    localparam integer MINLEN_I = 9;                  // time + CRC - 1
    localparam integer MAXLEN_I = MAX_PAYLOAD + 9;
    localparam [15:0] MINLEN = MINLEN_I[15:0];
    localparam [15:0] MAXLEN = MAXLEN_I[15:0];

    localparam [1:0] P_WAIT = 2'd0, P_BYTE = 2'd1, O_FETCH = 2'd2, O_SEND = 2'd3;

    reg [7:0]  mem [0:(1<<AW)-1];
    reg [7:0]  q;
    reg [AW:0] wr;       // next free
    reg [AW:0] start;    // first byte of the current candidate
    reg [AW:0] rd;       // byte being parsed / sent

    reg [1:0]  state;
    reg [7:0]  apid_lo;
    reg [15:0] len;      // data length field
    reg        crc_hi_ok;
    reg [15:0] left;     // payload bytes still to send

    wire [AW:0] used = wr - start;
    assign s_ready = !used[AW];

    wire s_fire = s_valid && s_ready;
    wire fetch  = (state == P_WAIT && rd != wr) || state == O_FETCH;

    always @(posedge clk) begin
        if (s_fire)
            mem[wr[AW-1:0]] <= s_data;
        if (fetch)
            q <= mem[rd[AW-1:0]];
    end

    wire [AW:0] off_p = rd - start;
    wire [15:0] off   = {{(15-AW){1'b0}}, off_p};
    wire [15:0] len_new  = {len[15:8], q};
    // packet bytes = 6 + len + 1; CRC sits at offsets len+5 and len+6
    wire        at_crc_hi = (off >= 16'd6) && (off == len + 16'd5);
    wire        at_crc_lo = (off >= 16'd6) && (off == len + 16'd6);

    wire [15:0] crc;
    crc16 u_crc (
        .clk(clk), .rst(rst),
        .init(state == P_BYTE && off == 16'd0),
        .data(q),
        .data_valid(state == P_BYTE && !at_crc_hi && !at_crc_lo),
        .crc(crc)
    );

    reg bad_header;
    always @* begin
        case (off)
            16'd0:   bad_header = (q != 8'h1A);           // ver 0, TC, sec hdr, APID[10:8] = 2
            16'd1:   bad_header = !q[7];                  // APID >= 0x280
            16'd2:   bad_header = (q[7:6] != 2'b11);
            16'd5:   bad_header = (len_new < MINLEN) || (len_new > MAXLEN);
            default: bad_header = 1'b0;
        endcase
    end

    wire crc_ok  = crc_hi_ok && (q == crc[7:0]);
    wire reject  = (state == P_BYTE) && (bad_header || (at_crc_lo && !crc_ok));

    wire [AW:0] start_next = start + 1'b1;
    localparam integer BODY_I = 14;
    localparam [AW:0] BODY = BODY_I[AW:0];
    // whole packet length, used to step over an accepted one
    wire [15:0] total = len + 16'd7;

    assign m_apid  = {3'b010, apid_lo};
    assign m_len   = len - MINLEN;
    assign m_valid = (state == O_SEND);
    assign m_empty = (len == MINLEN);
    assign m_last  = m_valid && (left <= 16'd1);
    assign m_data  = q;

    always @(posedge clk) begin
        if (rst) begin
            wr         <= {(AW+1){1'b0}};
            start      <= {(AW+1){1'b0}};
            rd         <= {(AW+1){1'b0}};
            state      <= P_WAIT;
            apid_lo    <= 8'd0;
            m_seq      <= 14'd0;
            len        <= 16'd0;
            crc_hi_ok  <= 1'b0;
            left       <= 16'd0;
            crc_error  <= 1'b0;
            crc_errors <= 16'd0;
        end else begin
            crc_error <= 1'b0;
            if (s_fire)
                wr <= wr + 1'b1;

            case (state)
                P_WAIT: if (rd != wr)
                    state <= P_BYTE;
                P_BYTE: begin
                    case (off)
                        16'd1: apid_lo     <= q;
                        16'd2: m_seq[13:8] <= q[5:0];
                        16'd3: m_seq[7:0]  <= q;
                        16'd4: len[15:8]   <= q;
                        16'd5: len[7:0]    <= q;
                        default: ;
                    endcase
                    if (at_crc_hi)
                        crc_hi_ok <= (q == crc[15:8]);

                    if (reject) begin
                        start <= start_next;
                        rd    <= start_next;
                        state <= P_WAIT;
                        if (!bad_header) begin
                            crc_error <= 1'b1;
                            if (crc_errors != 16'hFFFF)
                                crc_errors <= crc_errors + 16'd1;
                        end
                    end else if (at_crc_lo) begin
                        left <= len - MINLEN;
                        if (len == MINLEN) begin
                            state <= O_SEND;
                        end else begin
                            rd    <= start + BODY;
                            state <= O_FETCH;
                        end
                    end else begin
                        rd    <= rd + 1'b1;
                        state <= P_WAIT;
                    end
                end
                O_FETCH: state <= O_SEND;
                default: if (m_ready) begin   // O_SEND
                    if (m_last) begin
                        start <= start + total[AW:0];
                        rd    <= start + total[AW:0];
                        state <= P_WAIT;
                    end else begin
                        rd    <= rd + 1'b1;
                        left  <= left - 16'd1;
                        state <= O_FETCH;
                    end
                end
            endcase
        end
    end
endmodule
