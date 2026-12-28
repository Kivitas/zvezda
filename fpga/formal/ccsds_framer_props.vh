// Properties of ccsds_framer, included inside the module under `ifdef FORMAL so that the
// k-induction invariants can see internal state. Proved by formal/ccsds_framer.sby:
//   P1 AXI-stream: m_valid/m_data/m_last are held while stalled.
//   P2 The length field equals the number of bytes actually emitted after the header, minus 1.
//   P3 The sequence count of every packet of a (arbitrary) table slot is the previous one + 1
//      modulo 2^14, starting at 0 after reset.
//   P4 Version 0, secondary header flag and sequence flags 11 are always sent.
//   P5 The last two bytes are the bit-serial CRC-16 of every byte before them.

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @* begin
        if (!f_past_valid)
            assume (rst);
`ifdef F_COVER_FULL
        else begin
            assume (!rst);
            assume (m_ready);
            assume (s_valid);
            assume (!s_empty);
            assume (s_last == (n == NMAX - 1'b1));
        end
`elsif F_COVER_SEQ
        else begin
            assume (!rst);
            assume (m_ready);
            assume (s_valid);
            assume (s_empty);
            assume (s_last);
            assume (s_apid == 11'h200);
            assume (f_slot == 7'h00);
        end
`elsif F_COVER_STALL
        else begin
            assume (!rst);
            assume (!m_ready);
            assume (s_valid);
            assume (s_empty);
            assume (s_last);
        end
`elsif F_COVER_OVF
        else begin
            assume (!rst);
            assume (s_valid);
            assume (!s_empty);
            assume (s_last == (n == NMAX));
            assume (m_ready);
        end
`endif
    end

    function [15:0] f_crc_step;
        input [15:0] c;
        input [7:0]  d;
        integer i;
        begin
            f_crc_step = c;
            for (i = 7; i >= 0; i = i - 1)
                f_crc_step = {f_crc_step[14:0], 1'b0} ^ ((f_crc_step[15] ^ d[i]) ? 16'h1021 : 16'h0000);
        end
    endfunction

    (* anyconst *) reg [6:0] f_slot;
    reg [13:0] f_next;       // expected count of the next packet in f_slot
    reg [15:0] f_cnt;        // bytes emitted of the current packet
    reg [15:0] f_len;        // length field as seen on the wire
    reg [15:0] f_crc;

    wire f_tracked = (apid_q[6:0] == f_slot);
    wire f_sending = (state == S_FETCH || state == S_SEND);

    always @(posedge clk) begin
        if (rst) begin
            f_next <= 14'd0;
            f_cnt  <= 16'd0;
            f_len  <= 16'd0;
            f_crc  <= 16'hFFFF;
        end else begin
            if (state == S_PREP)
                f_crc <= 16'hFFFF;
            else if (m_fire && idx < body_end)
                f_crc <= f_crc_step(f_crc, m_data);
            if (m_fire) begin
                f_cnt <= m_last ? 16'd0 : f_cnt + 16'd1;
                if (f_cnt == 16'd4) f_len[15:8] <= m_data;
                if (f_cnt == 16'd5) f_len[7:0]  <= m_data;
                if (m_last && f_tracked) f_next <= f_next + 14'd1;
            end
        end
    end

    // P1
    always @(posedge clk) begin
        if (f_past_valid && !$past(rst) && $past(m_valid && !m_ready)) begin
            assert (m_valid);
            assert (m_data == $past(m_data));
            assert (m_last == $past(m_last));
        end
    end

    always @* begin
        if (f_past_valid && !rst) begin
            if (m_valid) begin
                // P2
                if (m_last)
                    assert (f_cnt + 16'd1 == f_len + 16'd7);
                // P3
                if (f_tracked && f_cnt == 16'd2) assert (m_data[5:0] == f_next[13:8]);
                if (f_tracked && f_cnt == 16'd3) assert (m_data == f_next[7:0]);
                // P4
                if (f_cnt == 16'd0) assert (m_data[7:5] == 3'b000 && m_data[3]);
                if (f_cnt == 16'd2) assert (m_data[7:6] == 2'b11);
                // P5
                if (idx == body_end) assert (m_data == f_crc[15:8]);
                if (m_last) assert (m_data == f_crc[7:0]);
            end

            // ---- invariants for induction ----
            assert (state <= S_SEND);
            assert (n <= NMAX);
            if (ovf) assert (n == NMAX && in_pkt && state == S_LOAD);
            if (state != S_LOAD) assert (!in_pkt);
            if (state == S_CLEAR) begin
                assert (n == 0 && f_next == 14'd0);
                if (clr_addr > f_slot) assert (seq_mem[f_slot] == 14'd0);
            end else if (f_sending && f_tracked) begin
                assert (seq_q == f_next);
                assert (seq_mem[f_slot] == f_next + 14'd1);
            end else begin
                assert (seq_mem[f_slot] == f_next);
            end
            if (state == S_PREP) assert (seq_rd == seq_mem[apid_q[6:0]]);
            if (f_sending) begin
                assert (idx <= body_end + 1'b1);
                assert (f_cnt == {{(16-IW){1'b0}}, idx});
                if (idx >= 5) assert (f_len[15:8] == len[15:8]);
                if (idx >= 6) assert (f_len == len);
                if (idx <= body_end) assert (crc == f_crc);
                else assert (crc == f_crc);
            end else begin
                assert (f_cnt == 16'd0);
            end
        end
    end

`ifdef F_COVER_FULL
    always @(posedge clk) begin
        cover (f_past_valid && m_valid && m_ready && m_last && n == NMAX);
    end
`elsif F_COVER_SEQ
    always @(posedge clk) begin
        cover (f_past_valid && m_valid && m_last && f_tracked && seq_q == 14'd1);
    end
`elsif F_COVER_STALL
    always @(posedge clk) begin
        cover (f_past_valid && m_valid && !m_ready);
    end
`elsif F_COVER_OVF
    always @(posedge clk) begin
        cover (f_past_valid && !rst && overflow);
    end
`else
    always @(posedge clk) begin
        cover (f_past_valid && m_valid && m_ready && m_last && n == NMAX);
        cover (f_past_valid && m_valid && m_last && f_tracked && seq_q == 14'd1);
    end
`endif
