// Dual-redundant comparator for streaming/lockstep pipelines (e.g. residual/CUSUM).
// When en is high, registers mismatch = (a != b) and increments the 16-bit saturating
// mismatch_count on disagreement. When en is low, mismatch clears to 0 and the
// accumulated mismatch_count holds.
module dup_compare #(
    parameter WIDTH = 16
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             en,
    input  wire [WIDTH-1:0] a,
    input  wire [WIDTH-1:0] b,
    output reg              mismatch,
    output reg       [15:0] mismatch_count
);
    wire diff = (a != b);

    always @(posedge clk) begin
        if (rst) begin
            mismatch       <= 1'b0;
            mismatch_count <= 16'd0;
        end else if (en) begin
            mismatch <= diff;
            if (diff && (mismatch_count != 16'hFFFF))
                mismatch_count <= mismatch_count + 16'd1;
        end else begin
            mismatch <= 1'b0;
        end
    end
endmodule
