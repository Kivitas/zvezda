// CCSDS Space Packet framer, byte for byte zvezda.ccsds.packet.encode:
//   6-byte primary header (version 0, type, sec-hdr flag 1, APID, seq flags 11, 14-bit count,
//   data length = bytes after the header - 1), 8-byte big-endian time, payload, CRC-16/CCITT-FALSE.
//
// Input: one beat per payload byte. s_apid, s_type and s_time are sampled on the first beat of a
// packet. s_last ends the packet; a beat with s_empty && s_last carries no byte (empty payload).
// The length field precedes the payload, so the framer is store-and-forward (MAX_PAYLOAD bytes of
// block RAM). A longer payload is consumed and discarded, `overflow` pulses and no sequence count
// is used.
//
// Sequence counts live in a 128-entry block RAM indexed by APID[6:0], which covers every TM APID
// 0x200-0x27F. APIDs that differ only above bit 6 would share a counter. The RAM is cleared after
// reset (s_ready stays low for 128 cycles).
module ccsds_framer #(
    parameter MAX_PAYLOAD = 256   // >= 2
) (
    input  wire        clk,
    input  wire        rst,

    input  wire [10:0] s_apid,
    input  wire        s_type,    // 0 TM, 1 TC
    input  wire [63:0] s_time,
    input  wire [7:0]  s_data,
    input  wire        s_valid,
    output wire        s_ready,
    input  wire        s_last,
    input  wire        s_empty,

    output wire [7:0]  m_data,
    output wire        m_valid,
    input  wire        m_ready,
    output wire        m_last,

    output reg         overflow
);
    localparam integer AW = $clog2(MAX_PAYLOAD);
    localparam integer NW = $clog2(MAX_PAYLOAD + 1);    // payload length
    localparam integer IW = $clog2(MAX_PAYLOAD + 17);   // byte index within a packet
    localparam integer MAX_I = MAX_PAYLOAD;
    localparam [NW-1:0] NMAX = MAX_I[NW-1:0];

    localparam [2:0] S_CLEAR = 3'd0, S_LOAD = 3'd1, S_SEQ = 3'd2, S_PREP = 3'd3,
                     S_FETCH = 3'd4, S_SEND = 3'd5;

    reg [2:0]    state;
    reg [6:0]    clr_addr;
    reg          in_pkt;
    reg          ovf;
    reg [NW-1:0] n;          // payload bytes stored
    reg [IW-1:0] idx;        // byte being sent
    reg [10:0]   apid_q;
    reg          type_q;
    reg [63:0]   time_q;     // shifted out MSB first
    reg [13:0]   seq_q;

    // ---- payload buffer ------------------------------------------------------------------
    reg [7:0] pay_mem [0:MAX_PAYLOAD-1];
    reg [7:0] pay_q;

    wire          s_fire    = s_valid && s_ready;
    wire          data_beat = s_fire && !(s_empty && s_last);
    wire          full      = (n == NMAX);
    wire          pay_we    = data_beat && !full;

    localparam [IW-1:0] BODY0 = 14;   // index of the first payload byte

    wire [AW-1:0] pay_off   = idx[AW-1:0] - BODY0[AW-1:0];

    always @(posedge clk) begin
        if (pay_we)
            pay_mem[n[AW-1:0]] <= s_data;
        if (state == S_FETCH)
            pay_q <= pay_mem[pay_off];
    end

    // ---- sequence count table ------------------------------------------------------------
    reg [13:0] seq_mem [0:127];
    reg [13:0] seq_rd;

    wire        seq_we    = (state == S_CLEAR) || (state == S_PREP);
    wire [6:0]  seq_waddr = (state == S_CLEAR) ? clr_addr : apid_q[6:0];
    wire [13:0] seq_wdata = (state == S_CLEAR) ? 14'd0 : seq_rd + 14'd1;

    always @(posedge clk) begin
        if (seq_we)
            seq_mem[seq_waddr] <= seq_wdata;
        if (state == S_SEQ)
            seq_rd <= seq_mem[apid_q[6:0]];
    end

    // ---- byte selection ------------------------------------------------------------------
    wire [IW-1:0] body_end = BODY0 + {{(IW-NW){1'b0}}, n};   // index of CRC high byte
    wire [15:0]   len      = {{(16-NW){1'b0}}, n} + 16'd9;
    wire [15:0]   crc;

    reg [7:0] byte_out;
    always @* begin
        if (idx == body_end)
            byte_out = crc[15:8];
        else if (idx == body_end + 1'b1)
            byte_out = crc[7:0];
        else if (idx >= BODY0)
            byte_out = pay_q;
        else begin
            case (idx[3:0])
                4'd0:    byte_out = {3'b000, type_q, 1'b1, apid_q[10:8]};
                4'd1:    byte_out = apid_q[7:0];
                4'd2:    byte_out = {2'b11, seq_q[13:8]};
                4'd3:    byte_out = seq_q[7:0];
                4'd4:    byte_out = len[15:8];
                4'd5:    byte_out = len[7:0];
                default: byte_out = time_q[63:56];
            endcase
        end
    end

    assign s_ready = (state == S_LOAD);
    assign m_valid = (state == S_SEND);
    assign m_data  = byte_out;
    assign m_last  = m_valid && (idx == body_end + 1'b1);

    wire m_fire = m_valid && m_ready;

    crc16 u_crc (
        .clk(clk), .rst(rst),
        .init(state == S_PREP),
        .data(byte_out),
        .data_valid(m_fire && (idx < body_end)),
        .crc(crc)
    );

    // ---- control -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state    <= S_CLEAR;
            clr_addr <= 7'd0;
            in_pkt   <= 1'b0;
            ovf      <= 1'b0;
            n        <= {NW{1'b0}};
            idx      <= {IW{1'b0}};
            apid_q   <= 11'd0;
            type_q   <= 1'b0;
            time_q   <= 64'd0;
            seq_q    <= 14'd0;
            overflow <= 1'b0;
        end else begin
            overflow <= 1'b0;
            case (state)
                S_CLEAR: begin
                    clr_addr <= clr_addr + 7'd1;
                    if (clr_addr == 7'd127)
                        state <= S_LOAD;
                end
                S_LOAD: if (s_fire) begin
                    if (!in_pkt) begin
                        apid_q <= s_apid;
                        type_q <= s_type;
                        time_q <= s_time;
                    end
                    in_pkt <= !s_last;
                    if (pay_we)
                        n <= n + 1'b1;
                    if (data_beat && full)
                        ovf <= 1'b1;
                    if (s_last) begin
                        if (ovf || (data_beat && full)) begin
                            overflow <= 1'b1;
                            ovf      <= 1'b0;
                            n        <= {NW{1'b0}};
                        end else begin
                            state <= S_SEQ;
                        end
                    end
                end
                S_SEQ: state <= S_PREP;
                S_PREP: begin
                    seq_q <= seq_rd;
                    idx   <= {IW{1'b0}};
                    state <= S_FETCH;
                end
                S_FETCH: state <= S_SEND;
                S_SEND: if (m_fire) begin
                    if (idx >= 6 && idx < BODY0)
                        time_q <= {time_q[55:0], 8'd0};
                    if (m_last) begin
                        n     <= {NW{1'b0}};
                        state <= S_LOAD;
                    end else begin
                        idx   <= idx + 1'b1;
                        state <= S_FETCH;
                    end
                end
                default: state <= S_CLEAR;
            endcase
        end
    end

`ifdef FORMAL
    `include "ccsds_framer_props.vh"
`endif
endmodule
