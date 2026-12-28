// L0 plausibility checks for one int16 channel (golden.dsp.Plausibility), mirroring
// zvezda.fdir.supervisor._plausibility with sample counts in place of message time.
// out_flags uses the THERMAL payload bits: 0 valid, 1 range_fail, 2 rate_fail, 3 stuck.
//   range : x < LO or x > HI
//   rate  : |x - ref| > MAX_DELTA, ref = previous in-range sample (also one that failed the
//           rate check). A range-failed sample never changes ref.
//   stuck : STUCK_N or more identical in-range samples; range-failed samples neither count
//           nor break the run. STUCK_N = 0 disables.
//   valid : none of the three.
// Defaults follow config/fdir/supervisor.yaml at 1 sample/s, LSB 1/128 degC.
// Latency 1 cycle, 1 sample/cycle.
module plausibility #(
    parameter signed [15:0] LO        = -16'sd12800,  // -100 degC
    parameter signed [15:0] HI        = 16'sd19200,   //  150 degC
    parameter        [16:0] MAX_DELTA = 17'd1280,     //  10 degC per sample
    parameter        [15:0] STUCK_N   = 16'd300
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    output wire               in_ready,
    input  wire signed [15:0] in_data,
    output reg                out_valid,
    input  wire               out_ready,
    output reg  signed [15:0] out_data,
    output reg         [7:0]  out_flags
);
    reg signed [15:0] ref_v, const_v;
    reg               have_ref;
    reg        [15:0] const_n;       // 0 = no run yet; saturates

    wire signed [16:0] diff = $signed({in_data[15], in_data}) - $signed({ref_v[15], ref_v});
    wire        [16:0] delta = diff[16] ? -diff : diff;

    wire range_fail = (in_data < LO) || (in_data > HI);
    wire rate_fail  = !range_fail && have_ref && (delta > MAX_DELTA);
    wire same       = (const_n != 16'd0) && (in_data == const_v);
    wire [15:0] n_next = !same ? 16'd1 : (&const_n) ? const_n : const_n + 16'd1;
    wire stuck      = !range_fail && (STUCK_N != 16'd0) && (n_next >= STUCK_N);
    wire valid      = !(range_fail || rate_fail || stuck);

    wire take = in_valid && in_ready;
    assign in_ready = !out_valid || out_ready;

    always @(posedge clk) begin
        if (rst) begin
            ref_v     <= 16'sd0;
            const_v   <= 16'sd0;
            have_ref  <= 1'b0;
            const_n   <= 16'd0;
            out_valid <= 1'b0;
            out_data  <= 16'sd0;
            out_flags <= 8'd0;
        end else begin
            if (out_ready)
                out_valid <= 1'b0;
            if (take) begin
                out_valid <= 1'b1;
                out_data  <= in_data;
                out_flags <= {4'd0, stuck, rate_fail, range_fail, valid};
                if (!range_fail) begin
                    ref_v    <= in_data;
                    have_ref <= 1'b1;
                    const_v  <= in_data;   // unchanged while the run continues
                    const_n  <= n_next;
                end
            end
        end
    end

`ifdef FORMAL
    reg f_past = 1'b0;
    always @(posedge clk) f_past <= 1'b1;
    always @(*) if (!f_past) assume (rst);

    always @(posedge clk) if (f_past && !$past(rst)) begin
        // a range-failed sample never changes the rate reference or the stuck run
        if ($past(take && range_fail)) begin
            assert (ref_v == $past(ref_v));
            assert (have_ref == $past(have_ref));
            assert (const_n == $past(const_n));
            assert (out_flags == 8'b0000_0010);
        end
        // the reference only moves when a sample is taken
        if (!$past(take))
            assert (ref_v == $past(ref_v) && have_ref == $past(have_ref));
        // the reference, once set, is always in range
        if (have_ref)
            assert (ref_v >= LO && ref_v <= HI);
        // stuck-run value always matches the rate reference
        if (const_n != 16'd0)
            assert (const_v == ref_v);
        // valid is exactly "no failure bit"
        if (out_valid)
            assert (out_flags[0] == (out_flags[3:1] == 3'd0));
    end
`endif
endmodule
