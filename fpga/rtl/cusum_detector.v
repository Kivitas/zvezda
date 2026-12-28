// Two-sided CUSUM on an int16 residual stream with integer k and h (golden.dsp.Cusum),
// the integer form of zvezda.anomaly.detectors.Cusum:
//   g+ = max(0, g+ + x - K),   g- = max(0, g- - x - K),   saturating at 2^G_W - 1
//   alarm when g > H
// Outputs are the CUSUM TM payload fields. out_flags: bit0 = "+" alarm (g+ > H),
// bit1 = "-" alarm (g- > H); a level flag, no debounce. With RESET_ON_ALARM the statistic
// that alarmed restarts from 0 on the next sample (the output still shows the value that
// tripped). K, H and the residual share one unit (e.g. 1/128 degC).
// Latency 1 cycle, 1 sample/cycle.
module cusum_detector #(
    parameter [7:0]  CHANNEL        = 8'd0,
    parameter [15:0] K              = 16'd32,
    parameter [31:0] H              = 32'd305,
    parameter        RESET_ON_ALARM = 0,
    parameter        G_W            = 32          // statistic width, 17..32
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    output wire               in_ready,
    input  wire signed [15:0] in_data,
    output reg                out_valid,
    input  wire               out_ready,
    output wire        [7:0]  out_channel,
    output reg         [7:0]  out_flags,
    output reg  signed [15:0] out_residual,
    output reg         [31:0] out_g_pos,
    output reg         [31:0] out_g_neg
);
    (* keep = "true", syn_preserve = 1 *) reg [G_W-1:0] g_pos;
    (* keep = "true", syn_preserve = 1 *) reg [G_W-1:0] g_neg;

    // two extra bits: one for the sign, one for overflow above G_W
    wire signed [G_W+1:0] x_ext = $signed({{(G_W-14){in_data[15]}}, in_data});
    wire signed [G_W+1:0] k_ext = $signed({{(G_W-14){1'b0}}, K});
    wire signed [G_W+1:0] sum_pos = $signed({2'b00, g_pos}) + x_ext - k_ext;
    wire signed [G_W+1:0] sum_neg = $signed({2'b00, g_neg}) - x_ext - k_ext;

    wire [G_W-1:0] pos_next = sum_pos[G_W+1] ? {G_W{1'b0}} :
                              sum_pos[G_W]   ? {G_W{1'b1}} : sum_pos[G_W-1:0];
    wire [G_W-1:0] neg_next = sum_neg[G_W+1] ? {G_W{1'b0}} :
                              sum_neg[G_W]   ? {G_W{1'b1}} : sum_neg[G_W-1:0];

    wire [31:0] pos32;
    wire [31:0] neg32;
    generate
        if (G_W < 32) begin : gen_g_ext
            assign pos32 = {{(32-G_W){1'b0}}, pos_next};
            assign neg32 = {{(32-G_W){1'b0}}, neg_next};
        end else begin : gen_g_full
            assign pos32 = pos_next;
            assign neg32 = neg_next;
        end
    endgenerate
    wire alarm_pos = pos32 > H;
    wire alarm_neg = neg32 > H;

    assign out_channel = CHANNEL;
    assign in_ready = !out_valid || out_ready;

    (* keep = "true", syn_preserve = 1 *)
    always @(posedge clk) begin
        if (rst) begin
            g_pos        <= {G_W{1'b0}};
            g_neg        <= {G_W{1'b0}};
            out_valid    <= 1'b0;
            out_flags    <= 8'd0;
            out_residual <= 16'sd0;
        end else begin
            if (out_ready)
                out_valid <= 1'b0;
            if (in_valid && in_ready) begin
                g_pos        <= (RESET_ON_ALARM != 0 && alarm_pos) ? {G_W{1'b0}} : pos_next;
                g_neg        <= (RESET_ON_ALARM != 0 && alarm_neg) ? {G_W{1'b0}} : neg_next;
                out_valid    <= 1'b1;
                out_flags    <= {6'd0, alarm_neg, alarm_pos};
                out_residual <= in_data;
            end
        end
    end

    generate
        if (RESET_ON_ALARM == 0) begin : gen_out_g_alias
            // g_pos/g_neg already hold pos_next/neg_next without clearing on alarm,
            // so aliasing saves 2*G_W duplicate FFs per lane and prevents cross-lane merge.
            if (G_W < 32) begin : gen_alias_ext
                always @(*) begin
                    out_g_pos = {{(32-G_W){1'b0}}, g_pos};
                    out_g_neg = {{(32-G_W){1'b0}}, g_neg};
                end
            end else begin : gen_alias_full
                always @(*) begin
                    out_g_pos = g_pos;
                    out_g_neg = g_neg;
                end
            end
        end else begin : gen_out_g_reg
            always @(posedge clk) begin
                if (rst) begin
                    out_g_pos <= 32'd0;
                    out_g_neg <= 32'd0;
                end else if (in_valid && in_ready) begin
                    out_g_pos <= pos32;
                    out_g_neg <= neg32;
                end
            end
        end
    endgenerate
endmodule
