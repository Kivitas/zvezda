// ZVEZDA FPGA Avionics Box top-level integration (pure Verilog-2005).
//
// Integrates the host CCSDS/UART link, deterministic timebase, 3-channel
// staggered ultrasonic echo timer, L0 plausibility checker, dual-rail CUSUM
// anomaly detector with dup_compare, fault_injector, TMR-protected supervisor,
// BRAM logic_probe, and lightweight open-drain I2C master.
//
// Area-lean architecture for iCE40UP5K-SG48:
//   - Holds tc_ready low while pending TM packets from the current TC drain
//     into ccsds_framer (incoming TCs queue safely inside ccsds_deframer's
//     BRAM ring buffer), allowing TM serialization to read held outputs from
//     tc_buf, plausibility, cusum_detector, dup_compare, and supervisor
//     directly instead of duplicating snapshot register banks.
//   - Uses a single 48-bit fr_time bus (upper 16 CCSDS timestamp bits are 0).
//
// Replay-injection mode (TC 0x286 SET_INJECT_MODE):
//   When inject_mode == 1, live echo/I2C/HK timers and free-running tick_ms are
//   gated off. Samples arrive exclusively via TC 0x283 INJECT_SAMPLE. TM headers
//   use the latched sample t_us (zero-extended to 64 bits), and supervisor
//   tick_ms pulses once per INJECT_SAMPLE whose t_us advances by >=
//   SUP_TICK_DIV_MS * 1000 us since the previous injected tick (jumps spanning
//   multiple ticks still emit a single pulse). logic_probe samples
//   deterministically once after each TC executes (twice for FAULT_INJECT:
//   flipped then scrubbed). Every TC produces a 0x240 TC_ACK; bad-CRC TCs are
//   dropped silently and counted in rx_crc_errors. HEARTBEAT in inject mode
//   also emits 0x230 HK.
//
// Replay-injection is a bench-only feature (review C1):
//   - SET_INJECT_MODE is accepted only when REPLAY_EN == 1; otherwise it is
//     rejected with TC_ACK status 2 / reason DISABLED and inject_mode stays
//     constant 0 (synthesis removes the injection datapath). The iCEBreaker
//     flight/board build sets REPLAY_EN = 0.
//   - While inject_mode == 1 the supervisor tick comes only from INJECT_SAMPLE
//     (deterministic replay), so the heartbeat watchdog does not advance in
//     real time. The physical heater output (heater_gate_o and
//     load_enable_o[2]) is therefore forced to 0 whenever inject_mode == 1;
//     TM (HK flags/duty, PROBE bit 3) and dbg_heater_gate still report the
//     supervisor's internal heater decision so replay stays bit-exact.
module zvezda_avionics #(
    parameter integer CLK_HZ              = 12_000_000,
    parameter integer BAUD                = 115_200,
    parameter integer FAULT_INJECT_EN     = 0,         // bench/sim only; set explicitly
    parameter integer REPLAY_EN           = 0,         // bench/sim only: allow SET_INJECT_MODE
    parameter integer THERM_PERSIST_TICKS = 500,       // ZV_THERM_PERSIST_MS
    parameter integer PWR_PERSIST_TICKS   = 2000,      // ZV_PWR_PERSIST_MS
    parameter integer HB_TIMEOUT_TICKS    = 5000,      // ZV_HEARTBEAT_TIMEOUT_MS
    parameter integer AUTO_SELF_TEST      = 1,
    parameter integer HB_REQUIRE_FROM_BOOT = 1,
    parameter integer SCRUB_EN            = 1,
    parameter [15:0]  CUSUM_K             = 16'd32,
    parameter [31:0]  CUSUM_H             = 32'd305,
    parameter integer CUSUM_G_W           = 32,        // 17..32
    parameter integer SUP_TICK_DIV_MS     = 1,         // e.g. 100 on iCE40 for 100 ms supervisor tick
    parameter integer PROBE_DEPTH         = 128,       // power of 2
    parameter integer ECHO_TRIG_US        = 10,
    parameter integer ECHO_TIMEOUT_US     = 30000,
    parameter integer ECHO_SLOT_US        = 60000,
    parameter integer ECHO_FILTER         = 4,
    parameter integer SYNC_PERIOD_US      = 1_000_000,
    parameter integer SYNC_WIDTH_US       = 1000,
    parameter integer HK_PERIOD_MS        = 1000,
    parameter integer I2C_HZ              = 100_000
) (
    input  wire        clk,
    input  wire        rst,

    // Host UART (8N1)
    input  wire        uart_rx_i,
    output wire        uart_tx_o,

    // Discrete control / status
    input  wire        arm_switch_i,
    output wire        heater_gate_o,
    output wire [3:0]  load_enable_o,
    output wire [2:0]  mode_o,
    output wire        sync_pulse_o,

    // 3-channel ultrasonic sonar
    input  wire [2:0]  sonar_echo_i,
    output wire [2:0]  sonar_trig_o,

    // Open-drain I2C master (split signals for board SB_IO)
    output wire        i2c_scl_o,
    output wire        i2c_scl_oe,
    input  wire        i2c_sda_i,
    output wire        i2c_sda_o,
    output wire        i2c_sda_oe,

    // Debug / VCD observability ports (leave unconnected on board if unused)
    output wire [2:0]  dbg_mode,
    output wire        dbg_heater_gate,
    output wire        dbg_tmr_mismatch,
    output wire        dbg_dup_mismatch,
    output wire [15:0] dbg_tmr_state_a,
    output wire [15:0] dbg_tmr_state_b,
    output wire [15:0] dbg_tmr_state_c,
    output wire [15:0] dbg_tmr_voted,
    output wire [15:0] dbg_fi_tmr_a,
    output wire [15:0] dbg_fi_dup_b,
    output wire        dbg_inject_mode,
    output wire [15:0] dbg_tmr_mismatch_count,
    output wire [15:0] dbg_dup_mismatch_count
);
    `include "zv_sup_cfg.vh"
    `include "zv_codes.vh"

    localparam integer MAX_TM_PAYLOAD    = 64;
    localparam integer MAX_TC_PAYLOAD    = 32;
    localparam integer PROBE_CHUNK_WORDS = 8;

    localparam integer PW        = $clog2(PROBE_DEPTH + 1);
    localparam integer EW        = $clog2(ECHO_TIMEOUT_US + 1);
    localparam integer HK_SUP_DIV = (HK_PERIOD_MS > SUP_TICK_DIV_MS) ? (HK_PERIOD_MS / SUP_TICK_DIV_MS) : 1;
    localparam integer HK_W      = (HK_SUP_DIV > 1) ? $clog2(HK_SUP_DIV) : 1;
    localparam integer HK_LAST_I = (HK_SUP_DIV > 1) ? (HK_SUP_DIV - 1) : 0;
    localparam [HK_W-1:0] HK_LAST = HK_LAST_I[HK_W-1:0];

    // -------------------------------------------------------------------------
    // 1. Synchronisers & Timebase
    // -------------------------------------------------------------------------
    wire arm_switch_s;
    sync2 #(.W(1), .RST_VAL(1'b0)) u_sync_arm (
        .clk(clk),
        .rst(rst),
        .d  (arm_switch_i),
        .q  (arm_switch_s)
    );

    wire [47:0] now_us;
    wire        tick_us;
    timestamp_unit #(.CLK_HZ(CLK_HZ)) u_timebase (
        .clk       (clk),
        .rst       (rst),
        .load      (1'b0),
        .load_value(48'd0),
        .now_us    (now_us),
        .tick_us   (tick_us)
    );

    sync_pulse #(
        .PERIOD_US(SYNC_PERIOD_US),
        .WIDTH_US (SYNC_WIDTH_US)
    ) u_sync_pulse (
        .clk    (clk),
        .rst    (rst),
        .tick_us(tick_us),
        .pulse  (sync_pulse_o)
    );

    reg [9:0] ms_div_q;
    reg       tick_ms_live;
    reg       tick_sup_live;
    localparam integer SUP_DIV_W      = (SUP_TICK_DIV_MS > 1) ? $clog2(SUP_TICK_DIV_MS) : 1;
    localparam integer SUP_DIV_LAST_I = (SUP_TICK_DIV_MS > 1) ? (SUP_TICK_DIV_MS - 1) : 0;
    localparam [SUP_DIV_W-1:0] SUP_DIV_LAST = SUP_DIV_LAST_I[SUP_DIV_W-1:0];
    always @(posedge clk) begin
        if (rst) begin
            ms_div_q     <= 10'd0;
            tick_ms_live <= 1'b0;
        end else begin
            tick_ms_live <= 1'b0;
            if (tick_us) begin
                if (ms_div_q == 10'd999) begin
                    ms_div_q     <= 10'd0;
                    tick_ms_live <= 1'b1;
                end else begin
                    ms_div_q <= ms_div_q + 10'd1;
                end
            end
        end
    end

    generate
        if (SUP_TICK_DIV_MS > 1) begin : gen_sup_div
            // Intentionally free-running (not reset on hb_valid) because this tick
            // also clocks F1 thermal persistence, power persistence, and HK uptime;
            // resetting it on hb_valid would starve F1 whenever HBs arrive faster
            // than SUP_TICK_DIV_MS. Board wrappers size HB_TIMEOUT_TICKS with +1
            // tick margin (e.g. 11 x 500 ms) so ZV-FDIR-002 never trips before 5 s.
            reg [SUP_DIV_W-1:0] sup_div_q;
            always @(posedge clk) begin
                if (rst) begin
                    sup_div_q     <= {SUP_DIV_W{1'b0}};
                    tick_sup_live <= 1'b0;
                end else begin
                    tick_sup_live <= 1'b0;
                    if (tick_ms_live) begin
                        if (sup_div_q == SUP_DIV_LAST) begin
                            sup_div_q     <= {SUP_DIV_W{1'b0}};
                            tick_sup_live <= 1'b1;
                        end else begin
                            sup_div_q <= sup_div_q + 1'b1;
                        end
                    end
                end
            end
        end else begin : gen_sup_nodiv
            always @(*) tick_sup_live = tick_ms_live;
        end
    endgenerate

    // inject_mode_q is constant 0 unless REPLAY_EN != 0 (the raw flip-flop is
    // also only ever written with 1 when REPLAY_EN != 0).
    reg        inject_mode_r;
    wire       inject_mode_q = (REPLAY_EN != 0) && inject_mode_r;
    reg [31:0] inject_time_q;
    reg [31:0] last_tick_t_us_q;

    reg [HK_W-1:0] hk_div_q;
    reg            hk_tick_live;
    reg [15:0]     uptime_s_q;
    always @(posedge clk) begin
        if (rst) begin
            hk_div_q     <= {HK_W{1'b0}};
            hk_tick_live <= 1'b0;
            uptime_s_q   <= 16'd0;
        end else begin
            hk_tick_live <= 1'b0;
            if (tick_sup_live && !inject_mode_q) begin
                if (hk_div_q == HK_LAST) begin
                    hk_div_q     <= {HK_W{1'b0}};
                    hk_tick_live <= 1'b1;
                    uptime_s_q   <= uptime_s_q + 16'd1;
                end else begin
                    hk_div_q <= hk_div_q + 1'b1;
                end
            end
        end
    end

    wire [47:0] active_time_us = inject_mode_q ? {16'd0, inject_time_q} : now_us;

    // -------------------------------------------------------------------------
    // 2. Host UART + CCSDS Deframer / Framer
    // -------------------------------------------------------------------------
    wire [7:0] rx_byte;
    wire       rx_valid;
    wire       rx_ready;
    /* verilator lint_off UNUSEDSIGNAL */
    wire       rx_framing_err;
    wire       rx_overrun;
    /* verilator lint_on UNUSEDSIGNAL */

    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_uart_rx (
        .clk          (clk),
        .rst          (rst),
        .rx           (uart_rx_i),
        .m_data       (rx_byte),
        .m_valid      (rx_valid),
        .m_ready      (rx_ready),
        .framing_error(rx_framing_err),
        .overrun      (rx_overrun)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire [10:0] tc_apid;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [13:0] tc_seq;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] tc_len;
    wire        tc_crc_error_stb;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [7:0]  tc_data;
    wire        tc_valid;
    wire        tc_ready;
    wire        tc_last;
    wire        tc_empty;
    wire [15:0] rx_crc_errors;

    ccsds_deframer #(
        .MAX_PAYLOAD(MAX_TC_PAYLOAD),
        .AW         (6)
    ) u_deframer (
        .clk       (clk),
        .rst       (rst),
        .s_data    (rx_byte),
        .s_valid   (rx_valid),
        .s_ready   (rx_ready),
        .m_apid    (tc_apid),
        .m_seq     (tc_seq),
        .m_len     (tc_len),
        .m_data    (tc_data),
        .m_valid   (tc_valid),
        .m_ready   (tc_ready),
        .m_last    (tc_last),
        .m_empty   (tc_empty),
        .crc_error (tc_crc_error_stb),
        .crc_errors(rx_crc_errors)
    );

    reg  [10:0] fr_apid;
    reg  [7:0]  fr_data;
    reg         fr_valid;
    wire        fr_ready;
    reg         fr_last;
    wire [7:0]  tx_byte;
    wire        tx_valid;
    wire        tx_ready;
    /* verilator lint_off UNUSEDSIGNAL */
    wire        tx_last;
    wire        fr_overflow;
    /* verilator lint_on UNUSEDSIGNAL */

    ccsds_framer #(.MAX_PAYLOAD(MAX_TM_PAYLOAD)) u_framer (
        .clk     (clk),
        .rst     (rst),
        .s_apid  (fr_apid),
        .s_type  (1'b0),
        .s_time  ({16'd0, active_time_us}),
        .s_data  (fr_data),
        .s_valid (fr_valid),
        .s_ready (fr_ready),
        .s_last  (fr_last),
        .s_empty (1'b0),
        .m_data  (tx_byte),
        .m_valid (tx_valid),
        .m_ready (tx_ready),
        .m_last  (tx_last),
        .overflow(fr_overflow)
    );

    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_uart_tx (
        .clk    (clk),
        .rst    (rst),
        .s_data (tx_byte),
        .s_valid(tx_valid),
        .s_ready(tx_ready),
        .tx     (uart_tx_o)
    );

    // -------------------------------------------------------------------------
    // 3. Peripherals: Ultrasonic Echo Timer & Lightweight Open-Drain I2C Master
    // -------------------------------------------------------------------------
    wire        echo_out_valid;
    wire        echo_out_ready;
    wire [7:0]  echo_out_ch;
    wire [7:0]  echo_out_flags;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] echo_out_us;
    /* verilator lint_on UNUSEDSIGNAL */

    echo_timer #(
        .N         (3),
        .TRIG_US   (ECHO_TRIG_US),
        .TIMEOUT_US(ECHO_TIMEOUT_US),
        .SLOT_US   (ECHO_SLOT_US),
        .FILTER    (ECHO_FILTER)
    ) u_echo (
        .clk        (clk),
        .rst        (rst),
        .tick_us    (tick_us),
        .enable     (!inject_mode_q),
        .echo       (sonar_echo_i),
        .trig       (sonar_trig_o),
        .out_valid  (echo_out_valid),
        .out_ready  (echo_out_ready),
        .out_channel(echo_out_ch),
        .out_flags  (echo_out_flags),
        .out_echo_us(echo_out_us)
    );

    wire       i2c_cmd_ready;
    wire       i2c_busy;
    /* verilator lint_off UNUSEDSIGNAL */
    wire       i2c_rsp_valid;
    wire [7:0] i2c_rsp_rdata;
    wire       i2c_rsp_ack_err;
    /* verilator lint_on UNUSEDSIGNAL */
    // Bring-up stub: periodically polls I2C addr 0x48; live thermal/power decoding
    // into supervisor is not yet implemented (samples come via INJECT_SAMPLE).
    wire       i2c_poll_fire = hk_tick_live && !inject_mode_q && i2c_cmd_ready && !i2c_busy;

    i2c_master #(
        .CLK_HZ(CLK_HZ),
        .I2C_HZ(I2C_HZ)
    ) u_i2c (
        .clk        (clk),
        .rst        (rst),
        .cmd_valid  (i2c_poll_fire),
        .cmd_ready  (i2c_cmd_ready),
        .cmd_addr   (7'h48),
        .cmd_rw     (1'b1),
        .cmd_wdata  (8'h00),
        .cmd_stop   (1'b1),
        .rsp_valid  (i2c_rsp_valid),
        .rsp_rdata  (i2c_rsp_rdata),
        .rsp_ack_err(i2c_rsp_ack_err),
        .busy       (i2c_busy),
        .scl_o      (i2c_scl_o),
        .scl_oe     (i2c_scl_oe),
        .sda_i      (i2c_sda_i),
        .sda_o      (i2c_sda_o),
        .sda_oe     (i2c_sda_oe)
    );

    // -------------------------------------------------------------------------
    // 4. L0 Plausibility, Dual-Rail CUSUM + dup_compare, Fault Injector
    // -------------------------------------------------------------------------
    reg                plaus_in_valid;
    reg  signed [15:0] plaus_in_data;
    /* verilator lint_off UNUSEDSIGNAL */
    wire               plaus_in_ready;
    /* verilator lint_on UNUSEDSIGNAL */
    wire               plaus_out_valid;
    wire signed [15:0] plaus_out_data;
    wire        [7:0]  plaus_out_flags;

    plausibility #(
        .LO       (ZV_PLAUS_RANGE_LO_Q7),
        .HI       (ZV_PLAUS_RANGE_HI_Q7),
        .MAX_DELTA(17'd1280),
        .STUCK_N  (ZV_STUCK_N)
    ) u_plaus (
        .clk      (clk),
        .rst      (rst),
        .in_valid (plaus_in_valid),
        .in_ready (plaus_in_ready),
        .in_data  (plaus_in_data),
        .out_valid(plaus_out_valid),
        .out_ready(1'b1),
        .out_data (plaus_out_data),
        .out_flags(plaus_out_flags)
    );

    reg         inj_valid;
    reg  [7:0]  inj_target;
    reg  [7:0]  inj_bit;
    wire [15:0] fi_tmr_a;
    wire [15:0] fi_tmr_b;
    wire [15:0] fi_tmr_c;
    wire [15:0] fi_dup_b;

    fault_injector #(
        .FAULT_INJECT_EN(FAULT_INJECT_EN),
        .TMR_WIDTH      (16),
        .DUP_WIDTH      (16)
    ) u_fi (
        .inj_valid (inj_valid),
        .inj_target(inj_target),
        .inj_bit   (inj_bit),
        .fi_tmr_a  (fi_tmr_a),
        .fi_tmr_b  (fi_tmr_b),
        .fi_tmr_c  (fi_tmr_c),
        .fi_dup_b  (fi_dup_b)
    );

    reg [15:0] dup_b_mask_q;

    reg                cusum_in_valid;
    reg  signed [15:0] cusum_in_data;
    wire signed [15:0] cusum_b_in_data = $signed(cusum_in_data ^ dup_b_mask_q);
    /* verilator lint_off UNUSEDSIGNAL */
    wire               cs_a_in_ready, cs_b_in_ready;
    wire [7:0]         cs_a_ch, cs_b_ch;
    /* verilator lint_on UNUSEDSIGNAL */
    wire               cs_a_out_valid, cs_b_out_valid;
    wire        [7:0]  cs_a_flags, cs_b_flags;
    wire signed [15:0] cs_a_res, cs_b_res;
    wire        [31:0] cs_a_gpos, cs_b_gpos;
    wire        [31:0] cs_a_gneg, cs_b_gneg;

    (* keep = "true", syn_preserve = 1 *)
    cusum_detector #(
        .CHANNEL       (8'd0),
        .K             (CUSUM_K),
        .H             (CUSUM_H),
        .RESET_ON_ALARM(0),
        .G_W           (CUSUM_G_W)
    ) u_cusum_a (
        .clk         (clk),
        .rst         (rst),
        .in_valid    (cusum_in_valid),
        .in_ready    (cs_a_in_ready),
        .in_data     (cusum_in_data),
        .out_valid   (cs_a_out_valid),
        .out_ready   (1'b1),
        .out_channel (cs_a_ch),
        .out_flags   (cs_a_flags),
        .out_residual(cs_a_res),
        .out_g_pos   (cs_a_gpos),
        .out_g_neg   (cs_a_gneg)
    );

    (* keep = "true", syn_preserve = 1 *)
    cusum_detector #(
        .CHANNEL       (8'd0),
        .K             (CUSUM_K),
        .H             (CUSUM_H),
        .RESET_ON_ALARM(0),
        .G_W           (CUSUM_G_W)
    ) u_cusum_b (
        .clk         (clk),
        .rst         (rst),
        .in_valid    (cusum_in_valid),
        .in_ready    (cs_b_in_ready),
        .in_data     (cusum_b_in_data),
        .out_valid   (cs_b_out_valid),
        .out_ready   (1'b1),
        .out_channel (cs_b_ch),
        .out_flags   (cs_b_flags),
        .out_residual(cs_b_res),
        .out_g_pos   (cs_b_gpos),
        .out_g_neg   (cs_b_gneg)
    );

    wire        dup_mismatch;
    wire [15:0] dup_mismatch_count;
    (* keep = "true", syn_preserve = 1 *)
    dup_compare #(.WIDTH(88)) u_dup_cmp (
        .clk           (clk),
        .rst           (rst),
        .en            (cs_a_out_valid || cs_b_out_valid),
        .a             ({cs_a_flags, cs_a_res, cs_a_gpos, cs_a_gneg}),
        .b             ({cs_b_flags, cs_b_res, cs_b_gpos, cs_b_gneg}),
        .mismatch      (dup_mismatch),
        .mismatch_count(dup_mismatch_count)
    );

    // -------------------------------------------------------------------------
    // 5. TMR-Protected Supervisor
    // -------------------------------------------------------------------------
    reg                sup_tick_ms_inj;
    wire               sup_tick_ms = inject_mode_q ? sup_tick_ms_inj : tick_sup_live;
    reg                sup_th_valid;
    reg  [3:0]         sup_th_node;
    reg  signed [15:0] sup_th_temp;
    reg  [7:0]         sup_th_flags;
    reg                sup_pw_valid;
    reg  [2:0]         sup_pw_group;
    reg  [15:0]        sup_pw_power_mw;
    reg                sup_hb_valid;
    reg                sup_rec_valid;
    reg                sup_load_valid;
    reg  [2:0]         sup_load_group;
    reg                sup_load_auth;
    reg  [15:0]        sup_load_power_mw;

    wire [2:0]  sup_mode;
    wire        sup_heater_gate;
    wire [15:0] sup_heater_duty_q10;
    wire [3:0]  sup_load_enable;
    wire [3:0]  sup_shed_mask;
    wire [3:0]  sup_faulted_groups;
    wire [63:0] sup_group_power_mw;
    wire        sup_host_lost;
    wire        sup_heater_latched;
    wire        sup_sensor_blind;
    wire        sup_self_test_passed;
    wire        sup_tmr_mismatch;
    wire [15:0] sup_tmr_mismatch_count;
    wire [15:0] sup_tmr_state_a;
    wire [15:0] sup_tmr_state_b;
    wire [15:0] sup_tmr_state_c;

    wire        sup_ev_valid;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] sup_ev_code;
    wire [7:0]  sup_ev_sev;
    wire [7:0]  sup_ev_chan;
    wire [31:0] sup_ev_val;
    wire [31:0] sup_ev_lim;
    /* verilator lint_on UNUSEDSIGNAL */

    wire        sup_mc_valid;
    wire [2:0]  sup_mc_from;
    wire [2:0]  sup_mc_to;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] sup_mc_reason;
    /* verilator lint_on UNUSEDSIGNAL */

    wire        sup_ack_valid;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] sup_ack_apid;
    wire [7:0]  sup_ack_status;
    wire [7:0]  sup_ack_reason;
    /* verilator lint_on UNUSEDSIGNAL */

    supervisor #(
        .THERM_PERSIST_TICKS (THERM_PERSIST_TICKS),
        .PWR_PERSIST_TICKS   (PWR_PERSIST_TICKS),
        .HB_TIMEOUT_TICKS    (HB_TIMEOUT_TICKS),
        .AUTO_SELF_TEST      (AUTO_SELF_TEST),
        .HB_REQUIRE_FROM_BOOT(HB_REQUIRE_FROM_BOOT),
        .SCRUB_EN            (SCRUB_EN)
    ) u_sup (
        .clk               (clk),
        .rst               (rst),
        .tick_ms           (sup_tick_ms),
        .th_valid          (sup_th_valid),
        .th_node           (sup_th_node),
        .th_temp           (sup_th_temp),
        .th_flags          (sup_th_flags),
        .pw_valid          (sup_pw_valid),
        .pw_group          (sup_pw_group),
        .pw_power_mw       (sup_pw_power_mw),
        .hb_valid          (sup_hb_valid),
        .rec_valid         (sup_rec_valid),
        .load_valid        (sup_load_valid),
        .load_group        (sup_load_group),
        .load_auth         (sup_load_auth),
        .load_power_mw     (sup_load_power_mw),
        .self_test_done    (1'b0),
        .self_test_ok      (1'b1),
        .arm_switch        (arm_switch_s),
        .fi_tmr_a          (fi_tmr_a),
        .fi_tmr_b          (fi_tmr_b),
        .fi_tmr_c          (fi_tmr_c),
        .mode              (sup_mode),
        .heater_gate       (sup_heater_gate),
        .heater_duty_q10   (sup_heater_duty_q10),
        .load_enable       (sup_load_enable),
        .shed_mask         (sup_shed_mask),
        .faulted_groups    (sup_faulted_groups),
        .group_power_mw    (sup_group_power_mw),
        .host_lost         (sup_host_lost),
        .heater_latched    (sup_heater_latched),
        .sensor_blind      (sup_sensor_blind),
        .self_test_passed  (sup_self_test_passed),
        .tmr_mismatch      (sup_tmr_mismatch),
        .tmr_mismatch_count(sup_tmr_mismatch_count),
        .tmr_state_a       (sup_tmr_state_a),
        .tmr_state_b       (sup_tmr_state_b),
        .tmr_state_c       (sup_tmr_state_c),
        .ev_valid          (sup_ev_valid),
        .ev_code           (sup_ev_code),
        .ev_sev            (sup_ev_sev),
        .ev_chan           (sup_ev_chan),
        .ev_val            (sup_ev_val),
        .ev_lim            (sup_ev_lim),
        .mc_valid          (sup_mc_valid),
        .mc_from           (sup_mc_from),
        .mc_to             (sup_mc_to),
        .mc_reason         (sup_mc_reason),
        .ack_valid         (sup_ack_valid),
        .ack_apid          (sup_ack_apid),
        .ack_status        (sup_ack_status),
        .ack_reason        (sup_ack_reason)
    );

    wire [15:0] sup_tmr_voted = (sup_tmr_state_a & sup_tmr_state_b) |
                                (sup_tmr_state_b & sup_tmr_state_c) |
                                (sup_tmr_state_a & sup_tmr_state_c);

    // Physical heater output is hard-off in replay-injection mode (review C1):
    // the injected tick freezes the heartbeat watchdog, so the pin must not
    // depend on the supervisor while inject_mode is active.
    wire   heater_pin = sup_heater_gate && !inject_mode_q;
    assign heater_gate_o = heater_pin;
    assign load_enable_o = {sup_load_enable[3], heater_pin, sup_load_enable[1:0]};
    assign mode_o        = sup_mode;

    // -------------------------------------------------------------------------
    // 6. Logic Probe (BRAM-backed 32-bit waveform capture -> 0x270 PROBE)
    // -------------------------------------------------------------------------
    // Canonical 0x270 PROBE 32-bit word layout (event bits in [15:0] for trigger_mask):
    //   [2:0] mode, [3] heater_gate, [4] tmr_mismatch (0x0010),
    //   [5] dup_mismatch (0x0020), [6] fi_active (0x0040), [7] inject_mode,
    //   [15:8] tmr_state_a[7:0], [23:16] tmr_state_b[7:0], [31:24] tmr_state_c[7:0]
    reg         fi_active_q;
    wire [31:0] probe_word = {
        sup_tmr_state_c[7:0],
        sup_tmr_state_b[7:0],
        sup_tmr_state_a[7:0],
        inject_mode_q,
        fi_active_q,
        dup_mismatch,
        sup_tmr_mismatch,
        sup_heater_gate,
        sup_mode
    };

    reg         probe_sample_en;
    reg         probe_arm_valid;
    reg  [15:0] probe_trig_mask;
    reg  [15:0] probe_pre_samples;
    /* verilator lint_off UNUSEDSIGNAL */
    wire        probe_armed;
    wire        probe_triggered;
    wire        probe_rd_valid;
    /* verilator lint_on UNUSEDSIGNAL */
    wire        probe_done;
    wire [15:0] probe_sample_count;
    wire        probe_rd_req;
    wire [PW-1:0] probe_rd_idx_s;
    wire [31:0] probe_rd_data;

    logic_probe #(
        .WIDTH(32),
        .DEPTH(PROBE_DEPTH)
    ) u_probe (
        .clk         (clk),
        .rst         (rst),
        .probe_in    (probe_word),
        .sample_en   (probe_sample_en),
        .arm_valid   (probe_arm_valid),
        .trigger_mask(probe_trig_mask),
        .pre_samples (probe_pre_samples),
        .armed       (probe_armed),
        .triggered   (probe_triggered),
        .done        (probe_done),
        .sample_count(probe_sample_count),
        .rd_req      (probe_rd_req),
        .rd_index    ({{(16-PW){1'b0}}, probe_rd_idx_s}),
        .rd_valid    (probe_rd_valid),
        .rd_data     (probe_rd_data)
    );

    // -------------------------------------------------------------------------
    // 7. Lean TC FSM + Zero-Duplicate Pending TM Arbiter
    // -------------------------------------------------------------------------
    localparam [2:0]
        TC_RECV  = 3'd0,
        TC_EXEC  = 3'd1,
        TC_POST1 = 3'd2,
        TC_POST2 = 3'd3,
        TC_POST3 = 3'd4;

    localparam [1:0]
        TM_IDLE       = 2'd0,
        TM_SEND       = 2'd1,
        TM_PROBE_REQ  = 2'd2,
        TM_PROBE_WAIT = 2'd3;

    localparam [3:0]
        SRC_ACK   = 4'd0,
        SRC_MODE  = 4'd1,
        SRC_EVENT = 4'd2,
        SRC_SEU   = 4'd3,
        SRC_ANOM  = 4'd4,
        SRC_THERM = 4'd5,
        SRC_PWR   = 4'd6,
        SRC_CUSUM = 4'd7,
        SRC_ECHO  = 4'd8,
        SRC_HK    = 4'd9,
        SRC_PROBE = 4'd10;

    // Incoming TC buffer (max valid payload is 8 bytes; held steady until TM drains)
    reg [2:0]  tc_state;
    reg [6:0]  tc_apid_lo_q;  // deframer guarantees APID in 0x280..0x2FF (top bits 4'b0101)
    wire [10:0] tc_apid_q = {4'b0101, tc_apid_lo_q};
    reg [13:0] tc_seq_q;
    reg [3:0]  tc_rx_len_q;
    reg [7:0]  tc_buf_0, tc_buf_1, tc_buf_2, tc_buf_3;
    reg [7:0]  tc_buf_4, tc_buf_5, tc_buf_6, tc_buf_7;
    reg        tc_do_tick_q;
    reg        tc_pw_over_q;
    reg        tc_tmr_flip_seen_q;
    reg [15:0] tc_tmr_snap_q;
    reg        go_load_q, go_hb_q, go_rec_q, go_probe_arm_q;
    reg        go_fi_q, go_thm_q, go_pwr_q, go_res_q;

    // Pending TM flags (compact: payload data read from held module outputs)
    reg pend_ack, pend_mode, pend_event, pend_seu, pend_anom;
    reg pend_therm, pend_pwr, pend_cusum, pend_echo, pend_hk;
    reg probe_done_d;
    reg probe_dump_active;
    reg [PW-1:0] probe_dump_base;
    reg [PW-1:0] probe_dump_rem;
    reg [3:0]    probe_chunk_cnt;

    // Minimal snapshots only for pulses that clear immediately
    reg [1:0]  ack_status_q;
    reg [4:0]  ack_reason_q;

    reg [2:0]  mc_from_q, mc_to_q;
    reg [3:0]  mc_reason_q;

    reg [3:0]  ev_code_lo_q;  // supervisor emits 0x0101..0x010E (top bits 12'h010)
    reg [1:0]  ev_sev_q;
    reg [3:0]  ev_chan_q;
    reg [16:0] ev_val_lo_q, ev_lim_lo_q;
    reg        ev_val_neg_q, ev_lim_neg_q;

    reg        seu_is_dup_q;
    reg [4:0]  pw_flags_q;

    reg [7:0]  ec_ch_q, ec_flags_q;
    reg [EW-1:0] ec_us_q;

    // Arbiter registers
    reg [1:0]  tm_state;
    reg [3:0]  tx_src;
    reg [5:0]  tx_pos;
    reg [5:0]  tx_len;
    reg [3:0]  probe_word_off;
    reg [1:0]  probe_word_byte;

    // Combinational BRAM read request aligns probe_rd_data exactly on TM_PROBE_WAIT
    assign probe_rd_req   = (tm_state == TM_PROBE_REQ);
    assign probe_rd_idx_s = probe_dump_base + {{(PW-4){1'b0}}, probe_word_off};

    wire pend_any = pend_ack || pend_mode || pend_event || pend_seu || pend_anom ||
                    pend_therm || pend_pwr || pend_cusum || pend_echo || pend_hk;
    wire tm_idle_all = (tm_state == TM_IDLE) && !pend_any && !probe_dump_active;

    // Gate accepting next TC until prior TC's TM packets drain into ccsds_framer
    // (incoming UART TCs wait safely inside ccsds_deframer's 64-byte BRAM ring).
    assign tc_ready       = (tc_state == TC_RECV) && tm_idle_all;
    assign echo_out_ready = !inject_mode_q && !pend_echo;

    wire [15:0] tc_val_u16 = {tc_buf_2, tc_buf_3};
    wire [31:0] tc_t_us    = {tc_buf_4, tc_buf_5, tc_buf_6, tc_buf_7};
    // Pre-compute timestamp delta during TC_RECV byte 7 to decouple 32-bit carry chain from TC_EXEC
    wire [31:0] tc_t_us_rx = {tc_buf_4, tc_buf_5, tc_buf_6, tc_data};
    localparam integer INJ_TICK_US_I = SUP_TICK_DIV_MS * 1000;
    localparam [31:0]  INJ_TICK_US   = INJ_TICK_US_I[31:0];
    wire [32:0] t_diff_rx   = {1'b0, tc_t_us_rx} - {1'b0, last_tick_t_us_q};
    wire        inj_tick_rx = !t_diff_rx[32] && (t_diff_rx[31:0] >= INJ_TICK_US);

    wire [15:0] tc_val_rx  = {tc_buf_2, tc_data};
    wire [15:0] pw_cmd_sel = (tc_buf_1[1:0] == 2'd0) ? sup_group_power_mw[15:0]  :
                             (tc_buf_1[1:0] == 2'd1) ? sup_group_power_mw[31:16] :
                             (tc_buf_1[1:0] == 2'd2) ? sup_group_power_mw[47:32] :
                                                       sup_group_power_mw[63:48];
    wire        pw_is_over_rx = ({1'b0, tc_val_rx} > ({1'b0, pw_cmd_sel} + {1'b0, ZV_PWR_MARGIN_MW}));
    wire [7:0]  hk_flags_now = {
        1'b0,
        sup_sensor_blind,
        sup_heater_latched,
        (FAULT_INJECT_EN != 0) ? 1'b1 : 1'b0,
        sup_self_test_passed,
        sup_heater_gate,
        inject_mode_q,
        sup_host_lost
    };

    wire [31:0] anom_val_now = cs_a_flags[0] ? cs_a_gpos : cs_a_gneg;
    wire [31:0] seu_val_now  = seu_is_dup_q ? {{16{cs_a_res[15]}}, cs_a_res[15:0]} : {16'd0, tc_tmr_snap_q};
    wire [31:0] seu_lim_now  = seu_is_dup_q ? {{16{cs_b_res[15]}}, cs_b_res[15:0]} : {16'd0, sup_tmr_voted};

    // Pre-decode next TC fields on tc_last edge to eliminate multi-level decode before u_sup
    wire [6:0]  rx_apid_lo = (tc_rx_len_q == 4'd0) ? tc_apid[6:0] : tc_apid_lo_q;
    wire [10:0] rx_apid_full = {4'b0101, rx_apid_lo};
    wire [3:0]  rx_len_next = tc_empty ? 4'd0 : ((tc_rx_len_q < 4'd9) ? (tc_rx_len_q + 4'd1) : tc_rx_len_q);
    wire [7:0]  rx_b0_next = (tc_rx_len_q == 4'd0 && !tc_empty) ? tc_data : tc_buf_0;
    wire [7:0]  rx_b1_next = (tc_rx_len_q == 4'd1 && !tc_empty) ? tc_data : tc_buf_1;

    // Combinational pulses driven cleanly from registered go_*_q strobes
    always @(*) begin
        plaus_in_valid    = (tc_state == TC_EXEC) && go_thm_q;
        plaus_in_data     = $signed(tc_val_u16);
        cusum_in_valid    = (tc_state == TC_EXEC) && go_res_q;
        cusum_in_data     = $signed(tc_val_u16);
        inj_valid         = (tc_state == TC_EXEC) && go_fi_q && arm_switch_s;
        inj_target        = tc_buf_0;
        inj_bit           = tc_buf_1;
        sup_th_valid      = (tc_state == TC_POST1) && go_thm_q && plaus_out_valid;
        sup_th_node       = tc_buf_1[3:0];
        sup_th_temp       = plaus_out_data;
        sup_th_flags      = plaus_out_flags;
        sup_pw_valid      = (tc_state == TC_EXEC) && go_pwr_q;
        sup_pw_group      = (tc_buf_1 > 8'd7) ? 3'd7 : tc_buf_1[2:0];
        sup_pw_power_mw   = tc_val_u16;
        sup_hb_valid      = (tc_state == TC_EXEC) && go_hb_q;
        sup_rec_valid     = (tc_state == TC_EXEC) && go_rec_q;
        sup_load_valid    = (tc_state == TC_EXEC) && go_load_q;
        sup_load_group    = (tc_buf_0 > 8'd7) ? 3'd7 : tc_buf_0[2:0];
        sup_load_auth     = tc_buf_1[0];
        sup_load_power_mw = tc_val_u16;
        sup_tick_ms_inj   = tc_do_tick_q && (((tc_state == TC_EXEC) && (go_pwr_q || go_res_q)) ||
                                             ((tc_state == TC_POST1) && go_thm_q));
        probe_arm_valid   = (tc_state == TC_EXEC) && go_probe_arm_q;
        probe_trig_mask   = {tc_buf_0, tc_buf_1};
        probe_pre_samples = tc_val_u16;
        probe_sample_en   = 1'b0;

        if (!inject_mode_q && tick_us)
            probe_sample_en = 1'b1;
        else if ((tc_state == TC_POST1) && go_fi_q && inject_mode_q && (tc_buf_0 <= 8'd2))
            probe_sample_en = 1'b1;
        else if ((tc_state == TC_POST2) && inject_mode_q && !go_probe_arm_q)
            probe_sample_en = 1'b1;
    end

    // Shared 16-byte big-endian payload shift register (eliminates 11x16 byte mux)
    reg [127:0] tx_shift;
    always @(*) begin
        fr_valid = (tm_state == TM_SEND);
        fr_data  = tx_shift[127:120];
        fr_last  = (tm_state == TM_SEND) && (tx_pos == (tx_len - 6'd1));
    end

    wire [3:0]    next_chunk_cnt = (probe_dump_rem > PROBE_CHUNK_WORDS[PW-1:0])
                                   ? 4'd8 : probe_dump_rem[3:0];
    wire [5:0]    next_probe_len = 6'd4 + {next_chunk_cnt, 2'b00};
    wire [15:0]   probe_base_16  = {{(16-PW){1'b0}}, probe_dump_base};

    always @(posedge clk) begin
        if (rst) begin
            inject_mode_r       <= 1'b0;
            inject_time_q       <= 32'd0;
            last_tick_t_us_q    <= 32'd0;
            dup_b_mask_q        <= 16'd0;
            fi_active_q         <= 1'b0;

            tc_state            <= TC_RECV;
            tc_apid_lo_q        <= 7'd0;
            tc_seq_q            <= 14'd0;
            tc_rx_len_q         <= 4'd0;
            tc_buf_0            <= 8'd0;
            tc_buf_1            <= 8'd0;
            tc_buf_2            <= 8'd0;
            tc_buf_3            <= 8'd0;
            tc_buf_4            <= 8'd0;
            tc_buf_5            <= 8'd0;
            tc_buf_6            <= 8'd0;
            tc_buf_7            <= 8'd0;
            tc_do_tick_q        <= 1'b0;
            tc_pw_over_q        <= 1'b0;
            tc_tmr_flip_seen_q  <= 1'b0;
            tc_tmr_snap_q       <= 16'd0;
            go_load_q           <= 1'b0;
            go_hb_q             <= 1'b0;
            go_rec_q            <= 1'b0;
            go_probe_arm_q      <= 1'b0;
            go_fi_q             <= 1'b0;
            go_thm_q            <= 1'b0;
            go_pwr_q            <= 1'b0;
            go_res_q            <= 1'b0;

            pend_ack            <= 1'b0;
            pend_mode           <= 1'b0;
            pend_event          <= 1'b0;
            pend_seu            <= 1'b0;
            pend_anom           <= 1'b0;
            pend_therm          <= 1'b0;
            pend_pwr            <= 1'b0;
            pend_cusum          <= 1'b0;
            pend_echo           <= 1'b0;
            pend_hk             <= 1'b0;

            probe_done_d        <= 1'b0;
            probe_dump_active   <= 1'b0;
            probe_dump_base     <= {PW{1'b0}};
            probe_dump_rem      <= {PW{1'b0}};
            probe_chunk_cnt     <= 4'd0;

            ack_status_q        <= 2'd0;
            ack_reason_q        <= 5'd0;
            mc_from_q           <= 3'd0;
            mc_to_q             <= 3'd0;
            mc_reason_q         <= 4'd0;
            ev_code_lo_q        <= 4'd0;
            ev_sev_q            <= 2'd0;
            ev_chan_q           <= 4'd0;
            ev_val_lo_q         <= 17'd0;
            ev_lim_lo_q         <= 17'd0;
            ev_val_neg_q        <= 1'b0;
            ev_lim_neg_q        <= 1'b0;
            seu_is_dup_q        <= 1'b0;
            pw_flags_q          <= 5'd0;
            ec_ch_q             <= 8'd0;
            ec_flags_q          <= 8'd0;
            ec_us_q             <= {EW{1'b0}};

            tm_state            <= TM_IDLE;
            tx_src              <= SRC_ACK;
            tx_pos              <= 6'd0;
            tx_len              <= 6'd0;
            tx_shift            <= 128'd0;
            fr_apid             <= 11'd0;
            probe_word_off      <= 4'd0;
            probe_word_byte     <= 2'd0;
        end else begin
            probe_done_d <= probe_done;
            fi_active_q  <= 1'b0;

            if (probe_done && !probe_done_d && (probe_sample_count != 16'd0)) begin
                probe_dump_active <= 1'b1;
                probe_dump_base   <= {PW{1'b0}};
                probe_dump_rem    <= probe_sample_count[PW-1:0];
            end

            // Live-mode asynchronous TM sources (gated off in replay-injection mode)
            if (!inject_mode_q) begin
                if (sup_ev_valid && !pend_event) begin
                    pend_event   <= 1'b1;
                    ev_code_lo_q <= sup_ev_code[3:0];
                    ev_sev_q     <= sup_ev_sev[1:0];
                    ev_chan_q    <= sup_ev_chan[3:0];
                    ev_val_lo_q  <= sup_ev_val[16:0];
                    ev_val_neg_q <= sup_ev_val[31];
                    ev_lim_lo_q  <= sup_ev_lim[16:0];
                    ev_lim_neg_q <= sup_ev_lim[31];
                end
                if (sup_mc_valid && !pend_mode) begin
                    pend_mode   <= 1'b1;
                    mc_from_q   <= sup_mc_from;
                    mc_to_q     <= sup_mc_to;
                    mc_reason_q <= sup_mc_reason[3:0];
                end
                if (echo_out_valid && echo_out_ready) begin
                    pend_echo  <= 1'b1;
                    ec_ch_q    <= echo_out_ch;
                    ec_flags_q <= echo_out_flags;
                    ec_us_q    <= echo_out_us[EW-1:0];
                end
                if (hk_tick_live && !pend_hk)
                    pend_hk <= 1'b1;
            end

            // ---------------- TC FSM ----------------
            case (tc_state)
                TC_RECV: begin
                    if (tc_valid && tc_ready) begin
                        if (tc_rx_len_q == 4'd0) begin
                            tc_apid_lo_q <= tc_apid[6:0];
                            tc_seq_q     <= tc_seq;
                        end
                        if (tc_empty) begin
                            tc_rx_len_q <= 4'd0;
                            tc_state    <= TC_EXEC;
                        end else begin
                            case (tc_rx_len_q)
                                4'd0: tc_buf_0 <= tc_data;
                                4'd1: tc_buf_1 <= tc_data;
                                4'd2: tc_buf_2 <= tc_data;
                                4'd3: begin
                                    tc_buf_3     <= tc_data;
                                    tc_pw_over_q <= pw_is_over_rx;
                                end
                                4'd4: tc_buf_4 <= tc_data;
                                4'd5: tc_buf_5 <= tc_data;
                                4'd6: tc_buf_6 <= tc_data;
                                4'd7: begin
                                    tc_buf_7     <= tc_data;
                                    tc_do_tick_q <= inj_tick_rx;
                                end
                                default: ;
                            endcase
                            if (tc_rx_len_q < 4'd9)
                                tc_rx_len_q <= tc_rx_len_q + 4'd1;
                            if (tc_last)
                                tc_state <= TC_EXEC;
                        end
                        if (tc_empty || tc_last) begin
                            go_load_q      <= (rx_apid_full == ZV_APID_TC_SET_LOAD) && (rx_len_next == 4'd4);
                            go_hb_q        <= (rx_apid_full == ZV_APID_TC_HEARTBEAT) && (rx_len_next == 4'd0);
                            go_rec_q       <= (rx_apid_full == ZV_APID_TC_MODE_RECOVER) && (rx_len_next == 4'd0);
                            go_probe_arm_q <= (rx_apid_full == ZV_APID_TC_PROBE_ARM) && (rx_len_next == 4'd4);
                            go_fi_q        <= (rx_apid_full == ZV_APID_TC_FAULT_INJECT) && (rx_len_next == 4'd4) &&
                                              (FAULT_INJECT_EN != 0) && (rx_b0_next <= 8'd3);
                            go_thm_q       <= (rx_apid_full == ZV_APID_TC_INJECT_SAMPLE) && (rx_len_next == 4'd8) &&
                                              inject_mode_q && (rx_b0_next == ZV_INJECT_KIND_THERMAL) && (rx_b1_next < 8'd10);
                            go_pwr_q       <= (rx_apid_full == ZV_APID_TC_INJECT_SAMPLE) && (rx_len_next == 4'd8) &&
                                              inject_mode_q && (rx_b0_next == ZV_INJECT_KIND_POWER) && (rx_b1_next < 8'd4);
                            go_res_q       <= (rx_apid_full == ZV_APID_TC_INJECT_SAMPLE) && (rx_len_next == 4'd8) &&
                                              inject_mode_q && (rx_b0_next == ZV_INJECT_KIND_RESIDUAL);
                        end
                    end
                end

                TC_EXEC: begin
                    case (tc_apid_q)
                        ZV_APID_TC_SET_INJECT_MODE: begin
                            if (tc_rx_len_q != 4'd1) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else if (REPLAY_EN == 0) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_DISABLED[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else begin
                                inject_mode_r <= tc_buf_0[0];
                                if (tc_buf_0[0]) begin
                                    inject_time_q    <= 32'd0;
                                    last_tick_t_us_q <= 32'd0;
                                    dup_b_mask_q     <= 16'd0;
                                end
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q <= ZV_TC_REASON_OK[4:0];
                                tc_state     <= TC_POST2;
                            end
                        end

                        ZV_APID_TC_HEARTBEAT: begin
                            if (tc_rx_len_q != 4'd0) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q <= ZV_TC_REASON_OK[4:0];
                                tc_state     <= TC_POST1;
                            end
                        end

                        ZV_APID_TC_MODE_RECOVER,
                        ZV_APID_TC_SET_LOAD: begin
                            if (((tc_apid_q == ZV_APID_TC_MODE_RECOVER) && (tc_rx_len_q != 4'd0)) ||
                                ((tc_apid_q == ZV_APID_TC_SET_LOAD)     && (tc_rx_len_q != 4'd4))) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else begin
                                tc_state <= TC_POST1;
                            end
                        end

                        ZV_APID_TC_PROBE_ARM: begin
                            if (tc_rx_len_q != 4'd4) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                            end else begin
                                probe_dump_active <= 1'b0;
                                probe_dump_base   <= {PW{1'b0}};
                                probe_dump_rem    <= {PW{1'b0}};
                                pend_ack          <= 1'b1;
                                ack_status_q      <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q      <= ZV_TC_REASON_OK[4:0];
                            end
                            tc_state    <= TC_RECV;
                            tc_rx_len_q <= 4'd0;
                        end

                        ZV_APID_TC_FAULT_INJECT: begin
                            if (tc_rx_len_q != 4'd4) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else if (FAULT_INJECT_EN == 0 || !arm_switch_s) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_DISABLED[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else if (tc_buf_0 > 8'd3) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_TARGET[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else begin
                                if (tc_buf_0 == ZV_FAULT_TARGET_DUP_B)
                                    dup_b_mask_q <= dup_b_mask_q | fi_dup_b;
                                else
                                    fi_active_q <= 1'b1;
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q <= ZV_TC_REASON_OK[4:0];
                                tc_state     <= TC_POST1;
                            end
                        end

                        ZV_APID_TC_INJECT_SAMPLE: begin
                            if (tc_rx_len_q != 4'd8) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_BAD_LEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else if (!inject_mode_q) begin
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                ack_reason_q <= ZV_TC_REASON_MODE_FORBIDDEN[4:0];
                                tc_state     <= TC_RECV;
                                tc_rx_len_q  <= 4'd0;
                            end else begin
                                case (tc_buf_0)
                                    ZV_INJECT_KIND_THERMAL: begin
                                        if (tc_buf_1 >= 8'd10) begin
                                            pend_ack     <= 1'b1;
                                            ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                            ack_reason_q <= ZV_TC_REASON_BAD_NODE[4:0];
                                            tc_state     <= TC_RECV;
                                            tc_rx_len_q  <= 4'd0;
                                        end else begin
                                            inject_time_q <= tc_t_us;
                                            if (tc_do_tick_q)
                                                last_tick_t_us_q <= tc_t_us;
                                            tc_state <= TC_POST1;
                                        end
                                    end
                                    ZV_INJECT_KIND_POWER: begin
                                        if (tc_buf_1 >= 8'd4) begin
                                            pend_ack     <= 1'b1;
                                            ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                            ack_reason_q <= ZV_TC_REASON_BAD_GROUP[4:0];
                                            tc_state     <= TC_RECV;
                                            tc_rx_len_q  <= 4'd0;
                                        end else begin
                                            inject_time_q <= tc_t_us;
                                            if (tc_do_tick_q)
                                                last_tick_t_us_q <= tc_t_us;
                                            pend_pwr   <= 1'b1;
                                            pw_flags_q <= {
                                                ZV_PROTECTED_GROUP_MASK[tc_buf_1[1:0]],
                                                sup_shed_mask[tc_buf_1[1:0]],
                                                sup_faulted_groups[tc_buf_1[1:0]],
                                                tc_pw_over_q,
                                                1'b1
                                            };
                                            pend_ack     <= 1'b1;
                                            ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                            ack_reason_q <= ZV_TC_REASON_OK[4:0];
                                            tc_state     <= TC_POST1;
                                        end
                                    end
                                    ZV_INJECT_KIND_RESIDUAL: begin
                                        inject_time_q <= tc_t_us;
                                        if (tc_do_tick_q)
                                            last_tick_t_us_q <= tc_t_us;
                                        dup_b_mask_q <= 16'd0;
                                        pend_ack     <= 1'b1;
                                        ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                        ack_reason_q <= ZV_TC_REASON_OK[4:0];
                                        tc_state     <= TC_POST1;
                                    end
                                    default: begin
                                        pend_ack     <= 1'b1;
                                        ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                                        ack_reason_q <= ZV_TC_REASON_BAD_TARGET[4:0];
                                        tc_state     <= TC_RECV;
                                        tc_rx_len_q  <= 4'd0;
                                    end
                                endcase
                            end
                        end

                        default: begin
                            pend_ack     <= 1'b1;
                            ack_status_q <= ZV_TC_ACK_REJECTED[1:0];
                            ack_reason_q <= ZV_TC_REASON_UNKNOWN_APID[4:0];
                            tc_state     <= TC_RECV;
                            tc_rx_len_q  <= 4'd0;
                        end
                    endcase
                end

                TC_POST1: begin
                    case (tc_apid_q)
                        ZV_APID_TC_HEARTBEAT: begin
                            if (sup_ev_valid && !pend_event) begin
                                pend_event   <= 1'b1;
                                ev_code_lo_q <= sup_ev_code[3:0];
                                ev_sev_q     <= sup_ev_sev[1:0];
                                ev_chan_q    <= sup_ev_chan[3:0];
                                ev_val_lo_q  <= sup_ev_val[16:0];
                                ev_val_neg_q <= sup_ev_val[31];
                                ev_lim_lo_q  <= sup_ev_lim[16:0];
                                ev_lim_neg_q <= sup_ev_lim[31];
                            end
                            if (sup_mc_valid && !pend_mode) begin
                                pend_mode   <= 1'b1;
                                mc_from_q   <= sup_mc_from;
                                mc_to_q     <= sup_mc_to;
                                mc_reason_q <= sup_mc_reason[3:0];
                            end
                            if (inject_mode_q)
                                pend_hk <= 1'b1;
                            tc_state <= TC_POST2;
                        end

                        ZV_APID_TC_MODE_RECOVER,
                        ZV_APID_TC_SET_LOAD: begin
                            pend_ack <= 1'b1;
                            if (sup_ack_valid) begin
                                ack_status_q <= sup_ack_status[1:0];
                                ack_reason_q <= sup_ack_reason[4:0];
                            end else begin
                                ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q <= ZV_TC_REASON_OK[4:0];
                            end
                            if (sup_ev_valid && !pend_event) begin
                                pend_event   <= 1'b1;
                                ev_code_lo_q <= sup_ev_code[3:0];
                                ev_sev_q     <= sup_ev_sev[1:0];
                                ev_chan_q    <= sup_ev_chan[3:0];
                                ev_val_lo_q  <= sup_ev_val[16:0];
                                ev_val_neg_q <= sup_ev_val[31];
                                ev_lim_lo_q  <= sup_ev_lim[16:0];
                                ev_lim_neg_q <= sup_ev_lim[31];
                            end
                            if (sup_mc_valid && !pend_mode) begin
                                pend_mode   <= 1'b1;
                                mc_from_q   <= sup_mc_from;
                                mc_to_q     <= sup_mc_to;
                                mc_reason_q <= sup_mc_reason[3:0];
                            end
                            tc_state <= TC_POST2;
                        end

                        ZV_APID_TC_FAULT_INJECT: begin
                            tc_tmr_flip_seen_q <= sup_tmr_mismatch;
                            case (tc_buf_0[1:0])
                                2'd1:    tc_tmr_snap_q <= sup_tmr_state_b;
                                2'd2:    tc_tmr_snap_q <= sup_tmr_state_c;
                                default: tc_tmr_snap_q <= sup_tmr_state_a;
                            endcase
                            tc_state <= TC_POST2;
                        end

                        ZV_APID_TC_INJECT_SAMPLE: begin
                            if (tc_buf_0 == ZV_INJECT_KIND_THERMAL) begin
                                pend_therm   <= 1'b1;
                                pend_ack     <= 1'b1;
                                ack_status_q <= ZV_TC_ACK_COMPLETED[1:0];
                                ack_reason_q <= ZV_TC_REASON_OK[4:0];
                            end else begin
                                if (sup_ev_valid && !pend_event) begin
                                    pend_event   <= 1'b1;
                                    ev_code_lo_q <= sup_ev_code[3:0];
                                    ev_sev_q     <= sup_ev_sev[1:0];
                                    ev_chan_q    <= sup_ev_chan[3:0];
                                    ev_val_lo_q  <= sup_ev_val[16:0];
                                    ev_val_neg_q <= sup_ev_val[31];
                                    ev_lim_lo_q  <= sup_ev_lim[16:0];
                                    ev_lim_neg_q <= sup_ev_lim[31];
                                end
                                if (sup_mc_valid && !pend_mode) begin
                                    pend_mode   <= 1'b1;
                                    mc_from_q   <= sup_mc_from;
                                    mc_to_q     <= sup_mc_to;
                                    mc_reason_q <= sup_mc_reason[3:0];
                                end
                                if (tc_buf_0 == ZV_INJECT_KIND_RESIDUAL && cs_a_out_valid) begin
                                    pend_cusum <= 1'b1;
                                    if (cs_a_flags[1:0] != 2'b00)
                                        pend_anom <= 1'b1;
                                end
                            end
                            tc_state <= TC_POST2;
                        end

                        default: tc_state <= TC_POST2;
                    endcase
                end

                TC_POST2: begin
                    if (tc_apid_q == ZV_APID_TC_FAULT_INJECT && tc_tmr_flip_seen_q) begin
                        pend_seu           <= 1'b1;
                        seu_is_dup_q       <= 1'b0;
                        tc_tmr_flip_seen_q <= 1'b0;
                    end
                    if (tc_apid_q == ZV_APID_TC_INJECT_SAMPLE &&
                        tc_buf_0 == ZV_INJECT_KIND_THERMAL) begin
                        if (sup_ev_valid && !pend_event) begin
                            pend_event   <= 1'b1;
                            ev_code_lo_q <= sup_ev_code[3:0];
                            ev_sev_q     <= sup_ev_sev[1:0];
                            ev_chan_q    <= sup_ev_chan[3:0];
                            ev_val_lo_q  <= sup_ev_val[16:0];
                            ev_val_neg_q <= sup_ev_val[31];
                            ev_lim_lo_q  <= sup_ev_lim[16:0];
                            ev_lim_neg_q <= sup_ev_lim[31];
                        end
                        if (sup_mc_valid && !pend_mode) begin
                            pend_mode   <= 1'b1;
                            mc_from_q   <= sup_mc_from;
                            mc_to_q     <= sup_mc_to;
                            mc_reason_q <= sup_mc_reason[3:0];
                        end
                    end
                    if (tc_apid_q == ZV_APID_TC_INJECT_SAMPLE &&
                        tc_buf_0 == ZV_INJECT_KIND_RESIDUAL &&
                        dup_mismatch) begin
                        pend_seu     <= 1'b1;
                        seu_is_dup_q <= 1'b1;
                    end
                    tc_state <= TC_POST3;
                end

                TC_POST3: begin
                    tc_state    <= TC_RECV;
                    tc_rx_len_q <= 4'd0;
                end

                default: begin
                    tc_state    <= TC_RECV;
                    tc_rx_len_q <= 4'd0;
                end
            endcase

            // ---------------- TM Arbiter (loads single 128-bit tx_shift) ----------------
            case (tm_state)
                TM_IDLE: begin
                    if (fr_ready && (tc_state == TC_RECV)) begin
                        tx_pos          <= 6'd0;
                        probe_word_off  <= 4'd0;
                        probe_word_byte <= 2'd0;

                        if (pend_ack) begin
                            pend_ack <= 1'b0;
                            tx_src   <= SRC_ACK;
                            tx_len   <= 6'd6;
                            fr_apid  <= ZV_APID_TM_TC_ACK;
                            tx_shift <= {5'd0, tc_apid_q, 2'd0, tc_seq_q, 6'd0, ack_status_q, 3'd0, ack_reason_q, 80'd0};
                            tm_state <= TM_SEND;
                        end else if (pend_mode) begin
                            pend_mode <= 1'b0;
                            tx_src    <= SRC_MODE;
                            tx_len    <= 6'd4;
                            fr_apid   <= ZV_APID_TM_MODE;
                            tx_shift  <= {5'd0, mc_from_q, 5'd0, mc_to_q, 12'd0, mc_reason_q, 96'd0};
                            tm_state  <= TM_SEND;
                        end else if (pend_event) begin
                            pend_event <= 1'b0;
                            tx_src     <= SRC_EVENT;
                            tx_len     <= 6'd12;
                            fr_apid    <= ZV_APID_TM_EVENT;
                            tx_shift   <= {
                                12'h010, ev_code_lo_q, 6'd0, ev_sev_q, 4'd0, ev_chan_q,
                                {15{ev_val_neg_q}}, ev_val_lo_q,
                                {15{ev_lim_neg_q}}, ev_lim_lo_q,
                                32'd0
                            };
                            tm_state   <= TM_SEND;
                        end else if (pend_seu) begin
                            pend_seu <= 1'b0;
                            tx_src   <= SRC_SEU;
                            tx_len   <= 6'd12;
                            fr_apid  <= ZV_APID_TM_EVENT;
                            tx_shift <= {
                                seu_is_dup_q ? ZV_EV_SEU_DUP_MISMATCH : ZV_EV_SEU_TMR_MISMATCH,
                                ZV_SEV_YELLOW,
                                8'd0,
                                seu_val_now,
                                seu_lim_now,
                                32'd0
                            };
                            tm_state <= TM_SEND;
                        end else if (pend_anom) begin
                            pend_anom <= 1'b0;
                            tx_src    <= SRC_ANOM;
                            tx_len    <= 6'd12;
                            fr_apid   <= ZV_APID_TM_EVENT;
                            tx_shift  <= {ZV_EV_ANOM_CUSUM, ZV_SEV_YELLOW, tc_buf_1, anom_val_now, CUSUM_H, 32'd0};
                            tm_state  <= TM_SEND;
                        end else if (pend_therm) begin
                            pend_therm <= 1'b0;
                            tx_src     <= SRC_THERM;
                            tx_len     <= 6'd4;
                            fr_apid    <= ZV_APID_TM_THERMAL;
                            tx_shift   <= {tc_buf_1, plaus_out_flags, plaus_out_data, 96'd0};
                            tm_state   <= TM_SEND;
                        end else if (pend_pwr) begin
                            pend_pwr <= 1'b0;
                            tx_src   <= SRC_PWR;
                            tx_len   <= 6'd4;
                            fr_apid  <= ZV_APID_TM_POWER;
                            tx_shift <= {tc_buf_1, 3'd0, pw_flags_q, tc_val_u16, 96'd0};
                            tm_state <= TM_SEND;
                        end else if (pend_cusum) begin
                            pend_cusum <= 1'b0;
                            tx_src     <= SRC_CUSUM;
                            tx_len     <= 6'd12;
                            fr_apid    <= ZV_APID_TM_CUSUM;
                            tx_shift   <= {tc_buf_1, cs_a_flags, cs_a_res, cs_a_gpos, cs_a_gneg, 32'd0};
                            tm_state   <= TM_SEND;
                        end else if (pend_echo) begin
                            pend_echo <= 1'b0;
                            tx_src    <= SRC_ECHO;
                            tx_len    <= 6'd6;
                            fr_apid   <= ZV_APID_TM_ECHO;
                            tx_shift  <= {ec_ch_q, ec_flags_q, {(32-EW){1'b0}}, ec_us_q, 80'd0};
                            tm_state  <= TM_SEND;
                        end else if (pend_hk) begin
                            pend_hk  <= 1'b0;
                            tx_src   <= SRC_HK;
                            tx_len   <= 6'd16;
                            fr_apid  <= ZV_APID_TM_HK;
                            tx_shift <= {
                                5'd0, sup_mode,
                                4'd0, sup_load_enable,
                                4'd0, sup_shed_mask,
                                hk_flags_now,
                                sup_heater_duty_q10,
                                sup_tmr_mismatch_count,
                                dup_mismatch_count,
                                rx_crc_errors,
                                16'd0, uptime_s_q
                            };
                            tm_state <= TM_SEND;
                        end else if (probe_dump_active && (probe_dump_rem != {PW{1'b0}})) begin
                            probe_chunk_cnt <= next_chunk_cnt;
                            tx_src          <= SRC_PROBE;
                            tx_len          <= next_probe_len;
                            fr_apid         <= ZV_APID_TM_PROBE;
                            tx_shift        <= {probe_base_16, 12'd0, next_chunk_cnt, 96'd0};
                            tm_state        <= TM_SEND;
                        end
                    end
                end

                TM_SEND: begin
                    if (fr_ready) begin
                        if (tx_pos == (tx_len - 6'd1)) begin
                            tm_state <= TM_IDLE;
                            if (tx_src == SRC_PROBE) begin
                                probe_dump_base <= probe_dump_base + {{(PW-4){1'b0}}, probe_chunk_cnt};
                                probe_dump_rem  <= probe_dump_rem  - {{(PW-4){1'b0}}, probe_chunk_cnt};
                                if (probe_dump_rem == {{(PW-4){1'b0}}, probe_chunk_cnt})
                                    probe_dump_active <= 1'b0;
                            end
                        end else begin
                            tx_pos   <= tx_pos + 6'd1;
                            tx_shift <= {tx_shift[119:0], 8'd0};
                            if (tx_src == SRC_PROBE) begin
                                if (tx_pos == 6'd3) begin
                                    probe_word_off  <= 4'd0;
                                    probe_word_byte <= 2'd0;
                                    tm_state        <= TM_PROBE_REQ;
                                end else if (tx_pos > 6'd3) begin
                                    if (probe_word_byte == 2'd3) begin
                                        probe_word_byte <= 2'd0;
                                        probe_word_off  <= probe_word_off + 4'd1;
                                        tm_state        <= TM_PROBE_REQ;
                                    end else begin
                                        probe_word_byte <= probe_word_byte + 2'd1;
                                    end
                                end
                            end
                        end
                    end
                end

                TM_PROBE_REQ: begin
                    tm_state <= TM_PROBE_WAIT;
                end

                TM_PROBE_WAIT: begin
                    tx_shift <= {probe_rd_data, 96'd0};
                    tm_state <= TM_SEND;
                end

                default: tm_state <= TM_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 8. Debug / VCD Visibility Outputs
    // -------------------------------------------------------------------------
    assign dbg_mode               = sup_mode;
    assign dbg_heater_gate        = sup_heater_gate;
    assign dbg_tmr_mismatch       = sup_tmr_mismatch;
    assign dbg_dup_mismatch       = dup_mismatch;
    assign dbg_tmr_state_a        = sup_tmr_state_a;
    assign dbg_tmr_state_b        = sup_tmr_state_b;
    assign dbg_tmr_state_c        = sup_tmr_state_c;
    assign dbg_tmr_voted          = sup_tmr_voted;
    assign dbg_fi_tmr_a           = fi_tmr_a;
    assign dbg_fi_dup_b           = fi_dup_b | dup_b_mask_q;
    assign dbg_inject_mode        = inject_mode_q;
    assign dbg_tmr_mismatch_count = sup_tmr_mismatch_count;
    assign dbg_dup_mismatch_count = dup_mismatch_count;

`ifdef FORMAL
    `include "avionics_props.vh"
`endif
endmodule
