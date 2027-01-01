// N-channel ultrasonic echo capture with a staggered round-robin trigger schedule
// (golden.echo). Each channel owns one slot of SLOT_US; only that channel is triggered and
// listened to, so channels never fire together. All times count tick_us strobes.
//
//   slot:  |-- trig TRIG_US --|------- echo window TIMEOUT_US -------|-- quiet --|
//
// The selected (synchronised) echo input goes through a glitch filter that needs FILTER
// equal samples to change level; both edges are delayed alike, so widths are unbiased.
// echo_us = tick strobes from the rising to the falling edge. The echo must rise and fall
// inside the window. One result per slot (ECHO TM payload), out_flags:
//   bit0 valid
//   bit1 no rising edge before the timeout
//   bit2 echo rose but did not fall before the timeout
//   bit3 echo already high when the trigger ended
// echo_us is 0 unless valid. A result is held while !out_ready; a newer one is then dropped.
// enable = 0 lets the current slot finish and starts no new one; once idle, re-enabling
// restarts the schedule at channel 0.
// Requires SLOT_US > TRIG_US + TIMEOUT_US and TRIG_US longer than FILTER+1 clocks.
module echo_timer #(
    parameter N          = 4,
    parameter TRIG_US    = 10,
    parameter TIMEOUT_US = 30000,
    parameter SLOT_US    = 60000,
    parameter FILTER     = 4
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         tick_us,
    input  wire         enable,
    input  wire [N-1:0] echo,
    output reg  [N-1:0] trig,
    output reg          out_valid,
    input  wire         out_ready,
    output reg  [7:0]   out_channel,
    output reg  [7:0]   out_flags,
    output reg  [31:0]  out_echo_us
);
    localparam SLOT_W = $clog2(SLOT_US);
    localparam US_W   = $clog2(TIMEOUT_US + 1);
    localparam CH_W   = (N > 1) ? $clog2(N) : 1;
    localparam F_W    = (FILTER > 1) ? $clog2(FILTER) : 1;

    localparam integer SLOT_LAST_I  = SLOT_US - 1;
    localparam integer OPEN_I       = TRIG_US - 1;
    localparam integer CLOSE_I      = TRIG_US + TIMEOUT_US - 1;
    localparam integer CH_LAST_I    = N - 1;
    localparam integer F_LAST_I     = FILTER - 1;

    localparam [7:0] F_VALID = 8'h01, F_NO_ECHO = 8'h02, F_LONG = 8'h04, F_STUCK = 8'h08;
    localparam [1:0] S_IDLE = 2'd0, S_WAIT = 2'd1, S_MEAS = 2'd2;

    wire [N-1:0] echo_s;
    sync2 #(.W(N)) u_sync (.clk(clk), .rst(rst), .d(echo), .q(echo_s));

    // ------------------------------------------------------------ slot schedule
    reg              running;
    reg [SLOT_W-1:0] slot_us;
    reg [CH_W-1:0]   chan;

    wire slot_end   = running && (slot_us == SLOT_LAST_I[SLOT_W-1:0]);
    wire slot_start = tick_us && enable && (!running || slot_end);
    wire open_ev    = tick_us && running && (slot_us == OPEN_I[SLOT_W-1:0]);
    wire close_ev   = tick_us && running && (slot_us == CLOSE_I[SLOT_W-1:0]);

    wire [CH_W-1:0] chan_next = (!running || chan == CH_LAST_I[CH_W-1:0])
                                ? {CH_W{1'b0}} : chan + 1'b1;

    always @(posedge clk) begin
        if (rst) begin
            running <= 1'b0;
            slot_us <= {SLOT_W{1'b0}};
            chan    <= {CH_W{1'b0}};
            trig    <= {N{1'b0}};
        end else if (slot_start) begin
            running <= 1'b1;
            slot_us <= {SLOT_W{1'b0}};
            chan    <= chan_next;
            trig    <= {{(N-1){1'b0}}, 1'b1} << chan_next;
        end else if (tick_us && running) begin
            if (slot_end)
                running <= 1'b0;
            else
                slot_us <= slot_us + 1'b1;
            if (open_ev)
                trig <= {N{1'b0}};
        end
    end

    // ------------------------------------------------------------ glitch filter
    wire          raw = echo_s[chan];
    reg           filt, filt_d;
    reg [F_W-1:0] fcnt;

    always @(posedge clk) begin
        if (rst || slot_start) begin
            filt   <= 1'b0;
            filt_d <= 1'b0;
            fcnt   <= {F_W{1'b0}};
        end else begin
            filt_d <= filt;
            if (raw == filt) begin
                fcnt <= {F_W{1'b0}};
            end else if (fcnt == F_LAST_I[F_W-1:0]) begin
                filt <= raw;
                fcnt <= {F_W{1'b0}};
            end else begin
                fcnt <= fcnt + 1'b1;
            end
        end
    end

    // ------------------------------------------------------------ measurement
    reg [1:0]      state;
    reg [US_W-1:0] us;
    reg            emit;
    reg [7:0]      emit_flags;

    wire rise = filt && !filt_d;

    always @(*) begin
        emit       = 1'b0;
        emit_flags = 8'd0;
        if (open_ev && filt) begin
            emit = 1'b1; emit_flags = F_STUCK;
        end else if (state == S_WAIT && close_ev) begin
            emit = 1'b1; emit_flags = F_NO_ECHO;
        end else if (state == S_MEAS && !filt) begin
            emit = 1'b1; emit_flags = F_VALID;
        end else if (state == S_MEAS && close_ev) begin
            emit = 1'b1; emit_flags = F_LONG;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            state       <= S_IDLE;
            us          <= {US_W{1'b0}};
            out_valid   <= 1'b0;
            out_channel <= 8'd0;
            out_flags   <= 8'd0;
            out_echo_us <= 32'd0;
        end else begin
            if (open_ev) begin
                state <= filt ? S_IDLE : S_WAIT;
                us    <= {US_W{1'b0}};
            end else if (emit) begin
                state <= S_IDLE;
            end else if (state == S_WAIT && rise) begin
                state <= S_MEAS;
                us    <= {{(US_W-1){1'b0}}, tick_us};
            end else if (state == S_MEAS) begin
                us <= us + {{(US_W-1){1'b0}}, tick_us};
            end

            if (out_ready)
                out_valid <= 1'b0;
            if (emit && (!out_valid || out_ready)) begin
                out_valid   <= 1'b1;
                out_channel <= {{(8-CH_W){1'b0}}, chan};
                out_flags   <= emit_flags;
                out_echo_us <= (emit_flags == F_VALID) ? {{(32-US_W){1'b0}}, us} : 32'd0;
            end
        end
    end
endmodule
