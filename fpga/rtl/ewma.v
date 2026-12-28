// Exponentially weighted moving average of an int16 stream (golden.dsp.Ewma).
//   s += alpha * (x - y),   y = round_sat(s, 15)
// s keeps 15 fraction bits and y is s rounded half away from zero, so there is no dead band:
// a constant input is always reached. alpha = ALPHA/2^15 (Q1.15, 1..32767, one DSP used
// twice per sample: ALPHA*x then ALPHA*y), or 2^-SHIFT when SHIFT is 1..15 (no multiplier;
// same result as ALPHA = 2^(15-SHIFT)).
// PRIME = 1: the first sample after reset loads the state (y = x). PRIME = 0: state starts
// at 0, as w_0 = 0 in zvezda.anomaly.detectors.Ewma.
// Latency: 3 cycles (ALPHA) or 2 cycles (SHIFT); one sample in flight.
module ewma #(
    parameter [15:0] ALPHA = 16'd3277,   // ~0.1
    parameter        SHIFT = 0,
    parameter        PRIME = 1
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    output wire               in_ready,
    input  wire signed [15:0] in_data,
    output reg                out_valid,
    input  wire               out_ready,
    output reg  signed [15:0] out_data
);
    localparam [1:0] S_IDLE = 2'd0, S_ADD = 2'd1, S_SUB = 2'd2, S_OUT = 2'd3;

    reg [1:0]         state;
    reg signed [32:0] s;
    reg signed [15:0] xr, yr;
    reg               primed;

    wire signed [15:0] y;
    round_sat #(.IN_W(33), .OUT_W(16), .SHIFT(15)) u_round (.d(s), .q(y));

    wire signed [32:0] step;
    generate
        if (SHIFT == 0) begin : g_mul
            wire signed [15:0] op = (state == S_SUB) ? yr : xr;
            wire signed [31:0] prod = $signed(ALPHA) * op;
            assign step = (state == S_SUB) ? -$signed({prod[31], prod}) : $signed({prod[31], prod});
        end else begin : g_shift
            wire signed [16:0] diff = $signed({xr[15], xr}) - $signed({yr[15], yr});
            assign step = $signed({{16{diff[16]}}, diff}) <<< (15 - SHIFT);
        end
    endgenerate

    assign in_ready = (state == S_IDLE) && (!out_valid || out_ready);

    always @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            s         <= 33'sd0;
            xr        <= 16'sd0;
            yr        <= 16'sd0;
            primed    <= 1'b0;
            out_valid <= 1'b0;
            out_data  <= 16'sd0;
        end else begin
            if (out_ready)
                out_valid <= 1'b0;
            case (state)
                S_IDLE: if (in_valid && in_ready) begin
                    xr     <= in_data;
                    yr     <= y;
                    primed <= 1'b1;
                    if (PRIME != 0 && !primed) begin
                        s     <= $signed({{2{in_data[15]}}, in_data, 15'd0});
                        state <= S_OUT;
                    end else begin
                        state <= S_ADD;
                    end
                end
                S_ADD: begin
                    s     <= s + step;
                    state <= (SHIFT == 0) ? S_SUB : S_OUT;
                end
                S_SUB: begin
                    s     <= s + step;
                    state <= S_OUT;
                end
                default: begin   // S_OUT
                    out_data  <= y;
                    out_valid <= 1'b1;
                    state     <= S_IDLE;
                end
            endcase
        end
    end
endmodule
