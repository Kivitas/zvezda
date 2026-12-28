// Pure combinational bitwise 2-of-3 TMR majority voter (ZV-FDIR-003).
// Keep attributes prevent Yosys from folding away voter structure when fed
// distinct preserved registers.
module tmr_voter #(
    parameter WIDTH = 8
) (
    input  wire [WIDTH-1:0] a,
    input  wire [WIDTH-1:0] b,
    input  wire [WIDTH-1:0] c,
    output wire [WIDTH-1:0] voted,
    output wire             mismatch,
    output wire [2:0]       err_mask
);
    (* keep = "true" *) wire [WIDTH-1:0] ab = a & b;
    (* keep = "true" *) wire [WIDTH-1:0] bc = b & c;
    (* keep = "true" *) wire [WIDTH-1:0] ac = a & c;
    (* keep = "true" *) wire [WIDTH-1:0] voted_i = ab | bc | ac;

    (* keep = "true" *) wire [WIDTH-1:0] diff_ab = a ^ b;
    (* keep = "true" *) wire [WIDTH-1:0] diff_bc = b ^ c;
    (* keep = "true" *) wire             mismatch_i = (|diff_ab) | (|diff_bc);

    (* keep = "true" *) wire err_a = |(a ^ voted_i);
    (* keep = "true" *) wire err_b = |(b ^ voted_i);
    (* keep = "true" *) wire err_c = |(c ^ voted_i);

    assign voted    = voted_i;
    assign mismatch = mismatch_i;
    assign err_mask = {err_c, err_b, err_a};

`ifdef FORMAL
    `include "tmr_voter_props.vh"
`endif
endmodule
