// Formal wrapper around rtl/plausibility.v adding port-level assertions and non-vacuity covers
// while keeping all assertions embedded inside rtl/plausibility.v active.
module plausibility_formal #(
    parameter signed [15:0] LO        = -16'sd12800,
    parameter signed [15:0] HI        = 16'sd19200,
    parameter        [16:0] MAX_DELTA = 17'd1280,
    parameter        [15:0] STUCK_N   = 16'd300
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    output wire               in_ready,
    input  wire signed [15:0] in_data,
    output wire               out_valid,
    input  wire               out_ready,
    output wire signed [15:0] out_data,
    output wire        [7:0]  out_flags
);
    plausibility #(
        .LO(LO),
        .HI(HI),
        .MAX_DELTA(MAX_DELTA),
        .STUCK_N(STUCK_N)
    ) dut (
        .clk(clk),
        .rst(rst),
        .in_valid(in_valid),
        .in_ready(in_ready),
        .in_data(in_data),
        .out_valid(out_valid),
        .out_ready(out_ready),
        .out_data(out_data),
        .out_flags(out_flags)
    );

    reg f_past = 1'b0;
    always @(posedge clk) f_past <= 1'b1;
    always @* if (!f_past) assume (rst);

    // Track reference/history from accepted samples at the module boundary
    reg                f_have_ref;
    reg                f_saw_range_since_ref;
    reg signed [15:0]  f_ref_v;
    wire               f_take     = in_valid && in_ready;
    wire               f_in_range = (in_data >= LO) && (in_data <= HI);
    wire signed [16:0] f_diff     = $signed({in_data[15], in_data}) - $signed({f_ref_v[15], f_ref_v});
    wire        [16:0] f_delta    = f_diff[16] ? -f_diff : f_diff;

    always @(posedge clk) begin
        if (rst) begin
            f_have_ref            <= 1'b0;
            f_saw_range_since_ref <= 1'b0;
            f_ref_v               <= 16'sd0;
        end else if (f_take) begin
            if (f_in_range) begin
                f_have_ref            <= 1'b1;
                f_saw_range_since_ref <= 1'b0;
                f_ref_v               <= in_data;
            end else begin
                f_saw_range_since_ref <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (f_past && !$past(rst)) begin
            // AXI-stream hold property under backpressure (1-inductive)
            if ($past(out_valid && !out_ready)) begin
                assert (out_valid);
                assert (out_data == $past(out_data));
                assert (out_flags == $past(out_flags));
            end

            // Taken sample produces upper bits zero, valid iff no fault, and range_fail exclusive (1-inductive).
            // Full rate_fail/stuck mutual exclusion relies on the internal invariant (const_n != 0 -> const_v == ref_v),
            // verified end-to-end by the bmc task below.
            if ($past(f_take)) begin
                assert (out_valid);
                assert (out_data == $past(in_data));
                assert (out_flags[7:4] == 4'd0);
                assert (out_flags[0] == (out_flags[3:1] == 3'd0));
                if (out_flags[1])
                    assert (out_flags[3:0] == 4'b0010);
            end

`ifdef F_BMC
            // End-to-end invariant for every valid output and reference non-interference
            if (out_valid) begin
                assert (out_flags[7:4] == 4'd0);
                assert (out_flags[3:0] == 4'b0001 ||
                        out_flags[3:0] == 4'b0010 ||
                        out_flags[3:0] == 4'b0100 ||
                        out_flags[3:0] == 4'b1000);
            end
            if ($past(f_take && f_in_range)) begin
                assert (out_flags[2] == ($past(f_have_ref) && ($past(f_delta) > MAX_DELTA)));
            end
`endif

            // Non-vacuity cover points
            cover (out_valid && out_flags == 8'b0000_0001);                                // valid
            cover (out_valid && out_flags == 8'b0000_0010);                                // range_fail
            cover (out_valid && out_flags == 8'b0000_0010 && $past(f_have_ref));           // range_fail with ref set
            cover (out_valid && out_flags == 8'b0000_0100);                                // rate_fail
            cover (out_valid && out_flags == 8'b0000_0100 && $past(f_saw_range_since_ref));// rate_fail right after range_fail
            cover (out_valid && out_flags == 8'b0000_1000);                                // stuck
            cover (out_valid && !out_ready);                                               // backpressure stall
        end
    end
endmodule
