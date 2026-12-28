// CRC-16/CCITT-FALSE, one byte per clock: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
// Same value as binascii.crc_hqx(data, 0xFFFF) / zvezda.ccsds.packet.crc16.
// `init` restarts the CRC; if `data_valid` is high in the same cycle that byte is the first one.
module crc16 (
    input  wire        clk,
    input  wire        rst,
    input  wire        init,
    input  wire [7:0]  data,
    input  wire        data_valid,
    output reg  [15:0] crc
);
    wire [15:0] base = init ? 16'hFFFF : crc;

    // Byte-wide update of the 0x1021 LFSR, in XOR form (see formal/crc16.sby for equivalence
    // with the bit-serial definition).
    wire [7:0]  x0   = base[15:8] ^ data;
    wire [7:0]  x    = x0 ^ {4'd0, x0[7:4]};
    wire [15:0] next = {base[7:0], 8'd0} ^ {x[3:0], 12'd0} ^ {3'd0, x, 5'd0} ^ {8'd0, x};

    always @(posedge clk) begin
        if (rst)
            crc <= 16'hFFFF;
        else if (data_valid)
            crc <= next;
        else
            crc <= base;
    end
endmodule
