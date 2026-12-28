// Common time base: a 1 us strobe and a 48-bit microsecond counter (wraps after ~8.9 years).
// Exact for any CLK_HZ >= 1 MHz: whole-MHz clocks (12 MHz -> every 12th cycle) use a plain
// divider, others a phase accumulator with no long-term drift.
// `load` presets the counter and restarts the prescaler, so the next tick is one full period later.
module timestamp_unit #(
    parameter CLK_HZ = 12_000_000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        load,
    input  wire [47:0] load_value,
    output reg  [47:0] now_us,
    output reg         tick_us
);
    localparam integer WHOLE = (CLK_HZ % 1_000_000 == 0) ? 1 : 0;
    localparam integer STEP  = (WHOLE != 0) ? 1 : 1_000_000;
    localparam integer MOD   = (WHOLE != 0) ? CLK_HZ / 1_000_000 : CLK_HZ;
    localparam integer W     = $clog2(MOD + STEP);
    localparam integer THRESH_I = MOD - STEP;
    localparam [W-1:0] STEP_W   = STEP[W-1:0];
    localparam [W-1:0] THRESH   = THRESH_I[W-1:0];

    reg  [W-1:0] acc;
    wire         wrap = (acc >= THRESH);

    always @(posedge clk) begin
        if (rst) begin
            acc     <= {W{1'b0}};
            now_us  <= 48'd0;
            tick_us <= 1'b0;
        end else if (load) begin
            acc     <= {W{1'b0}};
            now_us  <= load_value;
            tick_us <= 1'b0;
        end else begin
            tick_us <= wrap;
            if (wrap) begin
                acc    <= acc - THRESH;
                now_us <= now_us + 48'd1;
            end else begin
                acc <= acc + STEP_W;
            end
        end
    end
endmodule
