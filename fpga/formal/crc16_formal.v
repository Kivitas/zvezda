// Unbounded equivalence of rtl/crc16.v with the bit-serial CRC-16/CCITT-FALSE definition.
module crc16_formal (
    input wire       clk,
    input wire       rst,
    input wire       init,
    input wire [7:0] data,
    input wire       data_valid
);
    wire [15:0] crc;
    crc16 dut (.clk(clk), .rst(rst), .init(init), .data(data), .data_valid(data_valid), .crc(crc));

    function [15:0] bitwise;
        input [15:0] c;
        input [7:0]  d;
        integer i;
        reg fb;
        begin
            bitwise = c;
            for (i = 7; i >= 0; i = i - 1) begin
                fb = bitwise[15] ^ d[i];
                bitwise = {bitwise[14:0], 1'b0} ^ (fb ? 16'h1021 : 16'h0000);
            end
        end
    endfunction

    reg [15:0] ref_crc;
    always @(posedge clk) begin
        if (rst)
            ref_crc <= 16'hFFFF;
        else if (data_valid)
            ref_crc <= bitwise(init ? 16'hFFFF : ref_crc, data);
        else if (init)
            ref_crc <= 16'hFFFF;
    end

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;

    always @* begin
        if (!past_valid)
            assume (rst);
        else
            assert (crc == ref_crc);
    end
endmodule
