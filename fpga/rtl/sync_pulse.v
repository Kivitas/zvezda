// PPS-style pulse for the ESP32s: high for WIDTH_US every PERIOD_US, counted in `tick_us` strobes.
// The first pulse rises on the PERIOD_US-th tick after reset. Requires 0 < WIDTH_US < PERIOD_US.
module sync_pulse #(
    parameter PERIOD_US = 1_000_000,
    parameter WIDTH_US  = 1000
) (
    input  wire clk,
    input  wire rst,
    input  wire tick_us,
    output reg  pulse
);
    localparam integer W = $clog2(PERIOD_US);
    localparam integer LAST_I = PERIOD_US - 1;
    localparam integer FALL_I = WIDTH_US - 1;
    localparam [W-1:0] LAST = LAST_I[W-1:0];
    localparam [W-1:0] FALL = FALL_I[W-1:0];

    reg [W-1:0] cnt;
    reg         started;   // suppresses a short "pulse tail" before the first rising edge

    always @(posedge clk) begin
        if (rst) begin
            cnt     <= {W{1'b0}};
            pulse   <= 1'b0;
            started <= 1'b0;
        end else if (tick_us) begin
            if (cnt == LAST) begin
                cnt     <= {W{1'b0}};
                pulse   <= 1'b1;
                started <= 1'b1;
            end else begin
                cnt <= cnt + 1'b1;
                if (started && cnt == FALL)
                    pulse <= 1'b0;
            end
        end
    end
endmodule
