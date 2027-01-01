// Arithmetic right shift by SHIFT, rounding half away from zero, then saturation to OUT_W bits.
// This is the rounding rule of fpga/CONTRACTS.md (golden.dsp.round_shift_sat).
// Requires IN_W >= OUT_W and SHIFT < IN_W.
module round_sat #(
    parameter IN_W  = 32,
    parameter OUT_W = 16,
    parameter SHIFT = 15
) (
    input  wire signed [IN_W-1:0]  d,
    output wire signed [OUT_W-1:0] q
);
    // Add half, minus 1 for negative inputs so that ties go away from zero. Written as
    // (half - 1) + carry-in so that it costs one adder: the appended 1 turns the other
    // operand's low bit into the carry.
    localparam [IN_W:0] HALF    = ({{IN_W{1'b0}}, 1'b1} << SHIFT) >> 1;
    localparam [IN_W:0] HALF_M1 = HALF - 1'b1;
    wire                   neg = (SHIFT != 0) && d[IN_W-1];
    /* verilator lint_off UNUSED */
    wire        [IN_W+1:0] add = {d[IN_W-1], d, 1'b1} + {HALF_M1, ~neg};   // bit 0 is the carry seed
    /* verilator lint_on UNUSED */
    wire signed [IN_W:0]   sum = $signed(add[IN_W+1:1]);
    wire signed [IN_W:0]   sh  = sum >>> SHIFT;

    // in range when every bit above the output sign bit equals it
    wire [IN_W-OUT_W+1:0]  top = sh[IN_W:OUT_W-1];
    wire                   fits = (&top) || !(|top);

    assign q = fits ? $signed(sh[OUT_W-1:0])
                    : $signed({sh[IN_W], {(OUT_W-1){~sh[IN_W]}}});
endmodule
