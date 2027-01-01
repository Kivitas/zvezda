// iCEBreaker (iCE40UP5K-SG48) board wrapper for zvezda_avionics.
//
// Instantiates SB_IO open-drain tri-state buffers for I2C SCL/SDA, provides a
// short glitch-free power-on + pushbutton reset, maps status LEDs (active-low),
// and leaves debug observability ports unconnected so Yosys trims only unused
// debug logic while preserving all 48 TMR flip-flops inside supervisor.
module top (
    input  wire       clk,         // 12 MHz onboard oscillator (pin 35)
    input  wire       btn_n,       // active-low onboard button -> manual reset (pin 10)
    input  wire       uart_rx,     // FTDI UART RX -> FPGA (pin 6)
    output wire       uart_tx,     // FPGA -> FTDI UART TX (pin 9)
    output wire       ledr_n,      // active-low red LED: SAFE/SURVIVAL or TMR mismatch (pin 11)
    output wire       ledg_n,      // active-low green LED: heater gate / NOMINAL (pin 37)
    output wire       heater_gate, // P1A1 (pin 4)
    input  wire       arm_switch,  // P1A2 (pin 2)
    output wire       sync_pulse,  // P1A3 (pin 47)
    inout  wire       i2c_scl,     // P1A4 (pin 45, open-drain)
    inout  wire       i2c_sda,     // P1A7 (pin 3, open-drain)
    output wire [2:0] sonar_trig,  // P1A8..P1A10 (pins 48, 46, 44)
    input  wire [2:0] sonar_echo   // P1B1..P1B3 (pins 43, 38, 34)
);
    // Power-on reset saturating counter (iCE40 FFs initialize to 0 after config;
    // 4095 cycles ~= 341 us @ 12 MHz) combined with 2-FF synchronized active-low pushbutton reset.
    reg [11:0] por_sr = 12'd0;
    always @(posedge clk) begin
        if (por_sr != 12'hFFF)
            por_sr <= por_sr + 12'd1;
    end

    reg btn_meta = 1'b0;
    reg btn_sync = 1'b0;
    always @(posedge clk) begin
        btn_meta <= ~btn_n;
        btn_sync <= btn_meta;
    end

    wire rst = (por_sr != 12'hFFF) | btn_sync;

    wire [2:0] mode_w;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [3:0] load_enable_w;
    wire       i2c_scl_o;
    wire       i2c_scl_oe;
    wire       i2c_sda_o;
    wire       i2c_sda_oe;
    wire       i2c_sda_i;
    wire       unused_scl_i;
    wire [2:0]  dbg_mode;
    wire        dbg_heater_gate;
    wire        dbg_tmr_mismatch;
    wire        dbg_dup_mismatch;
    wire [15:0] dbg_tmr_state_a;
    wire [15:0] dbg_tmr_state_b;
    wire [15:0] dbg_tmr_state_c;
    wire [15:0] dbg_tmr_voted;
    wire [15:0] dbg_fi_tmr_a;
    wire [15:0] dbg_fi_dup_b;
    wire        dbg_inject_mode;
    wire [15:0] dbg_tmr_mismatch_count;
    wire [15:0] dbg_dup_mismatch_count;
    /* verilator lint_on UNUSEDSIGNAL */

    // Open-drain I2C pads using Lattice iCE40 SB_IO primitives (PIN_TYPE 1010_01:
    // simple input + tristatable output; internal ~100 kOhm PULLUP is enabled only
    // as a bench fallback — fit external 2.2-4.7 kOhm pull-ups per icebreaker.pcf).
    SB_IO #(
        .PIN_TYPE(6'b1010_01),
        .PULLUP  (1'b1)
    ) u_i2c_scl_io (
        .PACKAGE_PIN  (i2c_scl),
        .OUTPUT_ENABLE(i2c_scl_oe),
        .D_OUT_0      (i2c_scl_o),
        .D_IN_0       (unused_scl_i)
    );

    SB_IO #(
        .PIN_TYPE(6'b1010_01),
        .PULLUP  (1'b1)
    ) u_i2c_sda_io (
        .PACKAGE_PIN  (i2c_sda),
        .OUTPUT_ENABLE(i2c_sda_oe),
        .D_OUT_0      (i2c_sda_o),
        .D_IN_0       (i2c_sda_i)
    );

    zvezda_avionics #(
        .CLK_HZ             (12_000_000),
        .BAUD               (115_200),
        .FAULT_INJECT_EN    (0),         // flight/board default disabled; sim/replay enables explicitly
        .REPLAY_EN          (0),         // replay-injection (SET_INJECT_MODE) is bench-only: rejected
                                         //   with TC_ACK reason DISABLED on the board build (review C1)
        .THERM_PERSIST_TICKS(1),         // 1 x 500 ms = 0.5 s max (0..500 ms phase; ZV_THERM_PERSIST_MS)
        .PWR_PERSIST_TICKS  (4),         // 4 x 500 ms = 2.0 s max (1.5..2.0 s phase; ZV_PWR_PERSIST_MS)
        .HB_TIMEOUT_TICKS   (11),        // 11 x 500 ms -> trips in (5.0 s, 5.5 s] (ZV-FDIR-002 > 5 s)
                                         //   without resetting shared sup_div_q on hb_valid (which
                                         //   would starve F1 thermal/power/HK ticks if HB < 500 ms)
        .SUP_TICK_DIV_MS    (500),
        .CUSUM_K            (16'd32),
        .CUSUM_H            (32'd305),
        .CUSUM_G_W          (17),        // area-tuned for iCE40UP5K: saves 30 FFs + carry chains
                                         //   across dual-rail CUSUM while still covering 0..131071
                                         //   (>429x H=305). Wire format on 0x261 stays u32; replay
                                         //   with default CUSUM_G_W=32 matches unless g > 131071.
        .PROBE_DEPTH        (128)
    ) u_avionics (
        .clk                   (clk),
        .rst                   (rst),
        .uart_rx_i             (uart_rx),
        .uart_tx_o             (uart_tx),
        .arm_switch_i          (arm_switch),
        .heater_gate_o         (heater_gate),
        .load_enable_o         (load_enable_w),
        .mode_o                (mode_w),
        .sync_pulse_o          (sync_pulse),
        .sonar_echo_i          (sonar_echo),
        .sonar_trig_o          (sonar_trig),
        .i2c_scl_o             (i2c_scl_o),
        .i2c_scl_oe            (i2c_scl_oe),
        .i2c_sda_i             (i2c_sda_i),
        .i2c_sda_o             (i2c_sda_o),
        .i2c_sda_oe            (i2c_sda_oe),
        .dbg_mode              (dbg_mode),
        .dbg_heater_gate       (dbg_heater_gate),
        .dbg_tmr_mismatch      (dbg_tmr_mismatch),
        .dbg_dup_mismatch      (dbg_dup_mismatch),
        .dbg_tmr_state_a       (dbg_tmr_state_a),
        .dbg_tmr_state_b       (dbg_tmr_state_b),
        .dbg_tmr_state_c       (dbg_tmr_state_c),
        .dbg_tmr_voted         (dbg_tmr_voted),
        .dbg_fi_tmr_a          (dbg_fi_tmr_a),
        .dbg_fi_dup_b          (dbg_fi_dup_b),
        .dbg_inject_mode       (dbg_inject_mode),
        .dbg_tmr_mismatch_count(dbg_tmr_mismatch_count),
        .dbg_dup_mismatch_count(dbg_dup_mismatch_count)
    );

    // Visible ~200 ms LED pulse stretcher at 12 MHz for single-cycle SEU mismatch pulses
    localparam [21:0] SEU_LED_STRETCH_LOAD = 22'd2_399_999; // 2,400,000 cycles = 200 ms @ 12 MHz
    reg [21:0] seu_led_cnt = 22'd0;
    always @(posedge clk) begin
        if (rst) begin
            seu_led_cnt <= 22'd0;
        end else if (dbg_tmr_mismatch || dbg_dup_mismatch) begin
            seu_led_cnt <= SEU_LED_STRETCH_LOAD;
        end else if (seu_led_cnt != 22'd0) begin
            seu_led_cnt <= seu_led_cnt - 22'd1;
        end
    end

    // Active-low onboard status LEDs
    wire fault_led = (mode_w >= 3'd3) || dbg_tmr_mismatch || dbg_dup_mismatch || (seu_led_cnt != 22'd0);
    wire ok_led    = heater_gate || (mode_w == 3'd1);
    assign ledr_n = ~fault_led;
    assign ledg_n = ~ok_led;
endmodule
