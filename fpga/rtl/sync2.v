// Two flip-flop synchroniser for asynchronous inputs.
// RST_VAL lets an idle-high line (UART RX) come out of reset without a false edge.
module sync2 #(
    parameter W = 1,
    parameter [W-1:0] RST_VAL = {W{1'b0}}
) (
    input  wire         clk,
    input  wire         rst,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
    reg [W-1:0] meta;
    reg [W-1:0] sync;

    always @(posedge clk) begin
        if (rst) begin
            meta <= RST_VAL;
            sync <= RST_VAL;
        end else begin
            meta <= d;
            sync <= meta;
        end
    end

    assign q = sync;
endmodule
