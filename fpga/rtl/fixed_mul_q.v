// Signed fixed-point multiply: (a * b) / 2^FRAC, rounded half away from zero, saturated to
// WIDTH bits (golden.dsp.fixed_mul_q). Combinational; on iCE40UP5K the 16x16 product maps to
// one SB_MAC16 with `synth_ice40 -dsp`.
module fixed_mul_q #(
    parameter WIDTH = 16,
    parameter FRAC  = 15
) (
    input  wire signed [WIDTH-1:0] a,
    input  wire signed [WIDTH-1:0] b,
    output wire signed [WIDTH-1:0] p
);
    wire signed [2*WIDTH-1:0] prod = a * b;

    round_sat #(.IN_W(2*WIDTH), .OUT_W(WIDTH), .SHIFT(FRAC)) u_round (.d(prod), .q(p));
endmodule
