// N-tap FIR, int16 samples, Q1.15 coefficients, one time-multiplexed MAC (golden.dsp.Fir).
//   y[n] = round_sat( sum_{k=0}^{N-1} coeff[k] * x[n-k] , 15 )
// Coefficient k is COEFFS[16*k +: 16]. The accumulator is 32+clog2(N) bits, so it cannot
// overflow; rounding (half away from zero) and saturation happen once, on the final sum.
// The first sample after reset fills the whole delay line (no start-up transient from zero).
// The delay line rotates during the MAC, so it needs no N:1 sample multiplexer.
// Throughput: one sample every N+2 cycles. N >= 2.
module fir #(
    parameter            N      = 8,
    parameter [16*N-1:0] COEFFS = {N{16'h1000}}   // 8-tap moving average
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
    localparam IDX_W = $clog2(N);
    localparam ACC_W = 32 + IDX_W;
    localparam integer LAST_I = N - 1;
    localparam [IDX_W-1:0] LAST = LAST_I[IDX_W-1:0];

    reg [16*N-1:0]         hist;    // hist[15:0] is the newest sample between runs
    reg signed [ACC_W-1:0] acc;
    reg [IDX_W-1:0]        k;
    reg                    busy, done, primed;

    wire signed [15:0] x_k = hist[15:0];
    wire signed [15:0] c_k = COEFFS[{k, 4'b0000} +: 16];
    wire signed [31:0] prod = x_k * c_k;

    wire signed [15:0] y;
    round_sat #(.IN_W(ACC_W), .OUT_W(16), .SHIFT(15)) u_round (.d(acc), .q(y));

    assign in_ready = !busy && !done && (!out_valid || out_ready);

    always @(posedge clk) begin
        if (rst) begin
            hist      <= {(16*N){1'b0}};
            acc       <= {ACC_W{1'b0}};
            k         <= {IDX_W{1'b0}};
            busy      <= 1'b0;
            done      <= 1'b0;
            primed    <= 1'b0;
            out_valid <= 1'b0;
            out_data  <= 16'sd0;
        end else begin
            if (out_ready)
                out_valid <= 1'b0;
            if (in_valid && in_ready) begin
                hist   <= primed ? {hist[16*N-17:0], in_data} : {N{in_data}};
                primed <= 1'b1;
                acc    <= {ACC_W{1'b0}};
                k      <= {IDX_W{1'b0}};
                busy   <= 1'b1;
            end else if (busy) begin
                acc  <= acc + {{(ACC_W-32){prod[31]}}, prod};
                hist <= {hist[15:0], hist[16*N-1:16]};
                k    <= k + 1'b1;
                if (k == LAST) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
            if (done) begin
                done      <= 1'b0;
                out_data  <= y;
                out_valid <= 1'b1;
            end
        end
    end
endmodule
