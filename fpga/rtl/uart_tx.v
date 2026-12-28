// UART transmitter, 8N1, LSB first.
// Bit time is CLK_HZ/BAUD rounded to the nearest clock (104 cycles at 12 MHz / 115200, +0.16 %).
module uart_tx #(
    parameter CLK_HZ = 12_000_000,
    parameter BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] s_data,
    input  wire       s_valid,
    output wire       s_ready,
    output reg        tx
);
    localparam integer DIV = (CLK_HZ + BAUD / 2) / BAUD;
    localparam integer CW  = $clog2(DIV + 1);
    localparam integer LAST_I = DIV - 1;
    localparam [CW-1:0] LAST = LAST_I[CW-1:0];

    reg [CW-1:0] cnt;
    reg [3:0]    bits_left;   // 0 = idle
    reg [8:0]    shift;       // data then stop bit

    assign s_ready = (bits_left == 4'd0);

    always @(posedge clk) begin
        if (rst) begin
            cnt       <= {CW{1'b0}};
            bits_left <= 4'd0;
            shift     <= 9'h1ff;
            tx        <= 1'b1;
        end else if (s_ready) begin
            if (s_valid) begin
                tx        <= 1'b0;               // start bit
                shift     <= {1'b1, s_data};
                bits_left <= 4'd10;
                cnt       <= {CW{1'b0}};
            end
        end else if (cnt == LAST) begin
            cnt       <= {CW{1'b0}};
            tx        <= shift[0];
            shift     <= {1'b1, shift[8:1]};
            bits_left <= bits_left - 4'd1;
        end else begin
            cnt <= cnt + 1'b1;
        end
    end
endmodule
