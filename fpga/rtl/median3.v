// Streaming 3-sample median, one output per input. The first sample after reset fills the
// whole window (golden.dsp.Median3). Latency 1 cycle, 1 sample/cycle.
module median3 #(
    parameter W = 16
) (
    input  wire                clk,
    input  wire                rst,
    input  wire                in_valid,
    output wire                in_ready,
    input  wire signed [W-1:0] in_data,
    output reg                 out_valid,
    input  wire                out_ready,
    output reg  signed [W-1:0] out_data
);
    reg signed [W-1:0] h1, h2;   // previous, the one before
    reg                primed;

    wire signed [W-1:0] a = primed ? h2 : in_data;
    wire signed [W-1:0] b = primed ? h1 : in_data;
    wire signed [W-1:0] lo = (a < b) ? a : b;
    wire signed [W-1:0] hi = (a < b) ? b : a;
    wire signed [W-1:0] med = (in_data < lo) ? lo : (in_data > hi) ? hi : in_data;

    assign in_ready = !out_valid || out_ready;

    always @(posedge clk) begin
        if (rst) begin
            h1        <= {W{1'b0}};
            h2        <= {W{1'b0}};
            primed    <= 1'b0;
            out_valid <= 1'b0;
            out_data  <= {W{1'b0}};
        end else begin
            if (out_ready)
                out_valid <= 1'b0;
            if (in_valid && in_ready) begin
                h2        <= b;
                h1        <= in_data;
                primed    <= 1'b1;
                out_data  <= med;
                out_valid <= 1'b1;
            end
        end
    end
endmodule
