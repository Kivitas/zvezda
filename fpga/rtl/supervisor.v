// Onboard L1/L2 fault supervisor for ZVEZDA (Verilog-2005, iCE40UP5K).
//
// Decision-level FPGA counterpart to core/zvezda/fdir/supervisor.py for the
// lab_rig configuration, using pure integer Q7 (1/128 degC) thermal arithmetic,
// mW power arithmetic, and a 1 ms tick timebase (`tick_ms`). Limits, masks,
// and default timing come from generated headers zv_sup_cfg.vh and zv_codes.vh.
//
// Key safety notes:
//   - FPGA safety tightening (CONTRACTS.md F2): turning heater_1 on (any
//     increase from 0 mW, or any increase when heater_latch is set) requires
//     NOMINAL mode and load_auth == 1, and heater_gate is ANDed with the
//     physical arm_switch input.
//   - Critical state (mode, heater_cutoff_latch, red_latched, crit_latched,
//     shed_mask, blind summary bits, host_lost) is stored in tmr_reg (16 bits,
//     3 kept copies + 2-of-3 majority voter + single-cycle scrub, ZV-FDIR-003).
//   - Heater SEU hardening (review I1): the heater-on decision never depends on
//     the unprotected 16-bit cmd_mw_2_q. A separate auxiliary tmr_reg
//     (u_tmr_aux) triplicates a 1-bit heater_en flag plus the heartbeat
//     countdown hb_rem. heater_en is set only by an accepted SET_LOAD to
//     heater_1 and cleared whenever the heater command becomes 0; while it is
//     0 the current heater command is treated as 0 mW for SET_LOAD checks, so
//     a flip in cmd_mw_2_q alone can never turn the heater on from 0.
//     heater_gate is a registered function of the voted next state (no
//     combinational path from the command register to the pin), ANDed only
//     with arm_switch and !rst so it still drops in the same cycle.
//   - Lean iCE40UP5K architecture: one-hot decoded per-node/per-group
//     down-counters (trip at zero, zero wide comparators or barrel shifters),
//     single shared thermal/power limit muxes, constant-folded hysteresis
//     thresholds, and shift-add Q0.10 heater duty scaling.
//   - Defaults for THERM_PERSIST_TICKS (0), PWR_PERSIST_TICKS (0),
//     HB_TIMEOUT_TICKS (0), AUTO_SELF_TEST (-1), and HB_REQUIRE_FROM_BOOT (-1)
//     resolve directly to ZV_* constants from zv_sup_cfg.vh; tests and formal
//     proofs override them to small counts.
module supervisor #(
    parameter integer THERM_PERSIST_TICKS  = 0,  // 0 => ZV_THERM_PERSIST_MS
    parameter integer PWR_PERSIST_TICKS    = 0,  // 0 => ZV_PWR_PERSIST_MS
    parameter integer HB_TIMEOUT_TICKS     = 0,  // 0 => ZV_HEARTBEAT_TIMEOUT_MS
    parameter integer AUTO_SELF_TEST       = -1, // -1 => ZV_SELF_TEST_AUTO
    parameter integer HB_REQUIRE_FROM_BOOT = -1, // -1 => ZV_HB_REQUIRE_FROM_BOOT
    parameter integer SCRUB_EN             = 1
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               tick_ms,

    // Thermal sample input (signed Q7, 1/128 degC; th_flags[0]=valid, [3:1]=plaus fail)
    input  wire               th_valid,
    input  wire        [3:0]  th_node,
    input  wire signed [15:0] th_temp,
    input  wire        [7:0]  th_flags,

    // Power sample input (uint16, mW)
    input  wire               pw_valid,
    input  wire        [2:0]  pw_group,
    input  wire        [15:0] pw_power_mw,

    // Telecommand inputs
    input  wire               hb_valid,
    input  wire               rec_valid,
    input  wire               load_valid,
    input  wire        [2:0]  load_group,
    input  wire               load_auth,
    input  wire        [15:0] load_power_mw,

    // Self-test inputs
    input  wire               self_test_done,
    input  wire               self_test_ok,

    // Physical heater arm switch (active-high)
    input  wire               arm_switch,

    // Fault-injection masks for 16-bit TMR state register (ZV-FDIR-003)
    input  wire        [15:0] fi_tmr_a,
    input  wire        [15:0] fi_tmr_b,
    input  wire        [15:0] fi_tmr_c,

    // Mode, heater gate, load enables, commanded powers
    output wire        [2:0]  mode,
    output wire               heater_gate,
    output wire        [15:0] heater_duty_q10,
    output wire        [3:0]  load_enable,
    output wire        [3:0]  shed_mask,
    output wire        [3:0]  faulted_groups,
    output wire        [63:0] group_power_mw,

    // Status outputs (for HK 0x230 and debug)
    output wire               host_lost,
    output wire               heater_latched,
    output wire               sensor_blind,
    output wire               self_test_passed,

    // TMR observability outputs
    output wire               tmr_mismatch,
    output wire        [15:0] tmr_mismatch_count,
    output wire        [15:0] tmr_state_a,
    output wire        [15:0] tmr_state_b,
    output wire        [15:0] tmr_state_c,

    // Event pulse (APID 0x220)
    output reg                ev_valid,
    output reg         [15:0] ev_code,
    output reg         [7:0]  ev_sev,
    output reg         [7:0]  ev_chan,
    output reg         [31:0] ev_val,
    output reg         [31:0] ev_lim,

    // Mode change pulse (APID 0x221)
    output reg                mc_valid,
    output reg         [2:0]  mc_from,
    output reg         [2:0]  mc_to,
    output reg         [15:0] mc_reason,

    // TC_ACK pulse (APID 0x240)
    output reg                ack_valid,
    output reg         [15:0] ack_apid,
    output reg         [7:0]  ack_status,
    output reg         [7:0]  ack_reason
);
    `include "zv_sup_cfg.vh"
    `include "zv_codes.vh"

    // Pure Verilog-2005 ceil(log2(x)) returning at least 1.
    function integer zv_clog2;
        input integer val;
        integer v;
        begin
            v = val - 1;
            zv_clog2 = 0;
            while (v > 0) begin
                zv_clog2 = zv_clog2 + 1;
                v = v >> 1;
            end
            if (zv_clog2 < 1)
                zv_clog2 = 1;
        end
    endfunction

    // Effective timing and policy parameters resolved from zv_sup_cfg.vh.
    localparam integer EFF_THERM_PERSIST_I = (THERM_PERSIST_TICKS > 0)   ? THERM_PERSIST_TICKS   : ZV_THERM_PERSIST_MS;
    localparam integer EFF_PWR_PERSIST_I   = (PWR_PERSIST_TICKS > 0)     ? PWR_PERSIST_TICKS     : ZV_PWR_PERSIST_MS;
    localparam integer EFF_HB_TIMEOUT_I    = (HB_TIMEOUT_TICKS > 0)      ? HB_TIMEOUT_TICKS      : ZV_HEARTBEAT_TIMEOUT_MS;
    localparam integer EFF_AUTO_ST_I       = (AUTO_SELF_TEST >= 0)       ? ((AUTO_SELF_TEST != 0) ? 1 : 0)
                                                                         : ((ZV_SELF_TEST_AUTO != 1'b0) ? 1 : 0);
    localparam integer EFF_HB_REQ_BOOT_I   = (HB_REQUIRE_FROM_BOOT >= 0) ? ((HB_REQUIRE_FROM_BOOT != 0) ? 1 : 0)
                                                                         : ((ZV_HB_REQUIRE_FROM_BOOT != 1'b0) ? 1 : 0);

    // Down-counter reload = PERSIST - 1; trips on tick_ms when counter == 0.
    localparam integer TH_RELOAD_I = (EFF_THERM_PERSIST_I > 1) ? (EFF_THERM_PERSIST_I - 1) : 0;
    localparam integer PW_RELOAD_I = (EFF_PWR_PERSIST_I > 1)   ? (EFF_PWR_PERSIST_I - 1)   : 0;
    localparam integer HB_RELOAD_I = (EFF_HB_TIMEOUT_I > 1)    ? (EFF_HB_TIMEOUT_I - 1)    : 0;

    localparam integer TH_CNT_W = zv_clog2(TH_RELOAD_I + 1);
    localparam integer PW_CNT_W = zv_clog2(PW_RELOAD_I + 1);
    localparam integer HB_CNT_W = zv_clog2(HB_RELOAD_I + 1);

    localparam integer ONE_I = 1;
    localparam [TH_CNT_W-1:0] TH_RELOAD = TH_RELOAD_I[TH_CNT_W-1:0];
    localparam [PW_CNT_W-1:0] PW_RELOAD = PW_RELOAD_I[PW_CNT_W-1:0];
    localparam [HB_CNT_W-1:0] HB_RELOAD = HB_RELOAD_I[HB_CNT_W-1:0];
    localparam [TH_CNT_W-1:0] TH_ONE    = ONE_I[TH_CNT_W-1:0];
    localparam [PW_CNT_W-1:0] PW_ONE    = ONE_I[PW_CNT_W-1:0];
    localparam [HB_CNT_W-1:0] HB_ONE    = ONE_I[HB_CNT_W-1:0];

    localparam [1:0] G_BUS_5V   = ZV_GROUP_IDX_BUS_5V[1:0];
    localparam [1:0] G_HEATER_1 = ZV_GROUP_IDX_HEATER_1[1:0];
    localparam [1:0] G_PAYLOAD  = ZV_GROUP_IDX_PAYLOAD[1:0];

    localparam [2:0] M_BOOT     = ZV_MODE_BOOT[2:0];
    localparam [2:0] M_NOMINAL  = ZV_MODE_NOMINAL[2:0];
    localparam [2:0] M_DEGRADED = ZV_MODE_DEGRADED[2:0];
    localparam [2:0] M_SAFE     = ZV_MODE_SAFE[2:0];
    localparam [2:0] M_SURVIVAL = ZV_MODE_SURVIVAL[2:0];

    // BOOT cap power-up values: min(nominal_mw[g], cap_mw(BOOT, g)).
    localparam [15:0] INIT_MW_G0 = ZV_GROUP_NOMINAL_MW_BUS_3V3;
    localparam [15:0] INIT_MW_G1 = ZV_GROUP_NOMINAL_MW_BUS_5V;
    localparam [15:0] INIT_MW_G2 = ZV_GROUP_CAP_BOOT_MW_HEATER_1;
    localparam [15:0] INIT_MW_G3 = ZV_GROUP_CAP_BOOT_MW_PAYLOAD;

    // Node group masks for TMR blind-summary encoding.
    localparam [9:0] BLIND_SAFE_MASK    = ZV_SAFE_NODE_MASK;
    localparam [9:0] BLIND_HEATER_MASK  = ZV_GROUP_HEATS_NODE_MASK_HEATER_1;
    localparam [9:0] BLIND_PAYLOAD_MASK = ZV_GROUP_HEATS_NODE_MASK_PAYLOAD;
    localparam [9:0] BLIND_MFR_MASK     = ZV_GROUP_HEATS_NODE_MASK_BUS_3V3 |
                                          ZV_GROUP_HEATS_NODE_MASK_BUS_5V;
    localparam [9:0] BLIND_OTHER_MASK   = ~(BLIND_SAFE_MASK | BLIND_HEATER_MASK |
                                            BLIND_PAYLOAD_MASK | BLIND_MFR_MASK);

    // -------------------------------------------------------------------------
    // TMR-protected critical state (16 bits):
    //   [2:0]  mode (BOOT..SURVIVAL)
    //   [3]    heater_cutoff_latch (sticky until accepted MODE_RECOVER)
    //   [4]    red_latched (sticky until accepted MODE_RECOVER)
    //   [5]    crit_latched (sticky until accepted MODE_RECOVER)
    //   [9:6]  shed_mask[3:0]
    //   [10]   blind_safe (battery)
    //   [11]   blind_heater (panel_pz)
    //   [12]   blind_payload (payload)
    //   [13]   blind_mfr (mcu/fpga/radio)
    //   [14]   blind_other (structure/regulator/radiator/panel_nz)
    //   [15]   host_lost
    // -------------------------------------------------------------------------
    localparam [15:0] TMR_RESET_VAL = {13'd0, M_BOOT};

    wire [15:0] tmr_voted;
    wire [15:0] tmr_next;
    wire        tmr_en;
    wire        tmr_main_mismatch;

    (* keep = "true" *)
    tmr_reg #(
        .WIDTH    (16),
        .RESET_VAL(TMR_RESET_VAL),
        .SCRUB_EN (SCRUB_EN)
    ) u_tmr_state (
        .clk           (clk),
        .rst           (rst),
        .en            (tmr_en),
        .d             (tmr_next),
        .fi_a          (fi_tmr_a),
        .fi_b          (fi_tmr_b),
        .fi_c          (fi_tmr_c),
        .voted         (tmr_voted),
        .reg_a         (tmr_state_a),
        .reg_b         (tmr_state_b),
        .reg_c         (tmr_state_c),
        .mismatch      (tmr_main_mismatch),
        .mismatch_count(tmr_mismatch_count)
    );

    wire [2:0] mode_v          = tmr_voted[2:0];
    wire       heater_latch_v  = tmr_voted[3];
    wire       red_latched_v   = tmr_voted[4];
    wire       crit_latched_v  = tmr_voted[5];
    wire [3:0] shed_mask_v     = tmr_voted[9:6];
    wire       blind_safe_v    = tmr_voted[10];
    wire       blind_heater_v  = tmr_voted[11];
    wire       blind_payload_v = tmr_voted[12];
    wire       blind_mfr_v     = tmr_voted[13];
    wire       blind_other_v   = tmr_voted[14];
    wire       host_lost_v     = tmr_voted[15];

    // -------------------------------------------------------------------------
    // Per-node thermal, per-group power, watchdog, and capture registers
    // -------------------------------------------------------------------------
    reg [9:0]  node_yellow_q;
    reg [9:0]  node_red_breach_q;
    reg [9:0]  node_red_active_q;
    reg [9:0]  node_crit_breach_q;
    reg [9:0]  node_crit_active_q;
    reg [9:0]  blind_node_q;

    reg [15:0] last_red_temp_q;
    reg [15:0] last_crit_temp_q;
    reg [15:0] last_over_mw_q;

    reg [15:0] cmd_mw_0_q;
    reg [15:0] cmd_mw_1_q;
    reg [15:0] cmd_mw_2_q;
    reg [15:0] cmd_mw_3_q;

`ifdef F_SEU_CMD2
    // Formal-only SEU model on the unprotected heater command register: any
    // single-bit flip (or none) may be applied on every capture.
    wire [15:0] f_seu_cmd2 = $anyseq;
    always @(*) assume ((f_seu_cmd2 & (f_seu_cmd2 - 16'd1)) == 16'd0);
`else
    wire [15:0] f_seu_cmd2 = 16'd0;
`endif

    reg [3:0]  pwr_over_q;
    reg [3:0]  pwr_tripped_q;
    reg [3:0]  faulted_groups_q;

    // hb_rem_q and heater_en_v are the voted outputs of u_tmr_aux (section 5i).
    wire [HB_CNT_W-1:0] hb_rem_q;
    wire                heater_en_v;
    reg                hb_seen_q;
    reg                self_test_passed_q;

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_th_flags = |th_flags[7:4];
    /* verilator lint_on UNUSEDSIGNAL */

    // -------------------------------------------------------------------------
    // 1. One-hot decode & shared constant-folded thermal threshold mux
    // -------------------------------------------------------------------------
    wire th_node_ok          = (th_node < 4'd10);
    wire th_sample_valid     = th_valid && th_node_ok && th_flags[0] && (th_flags[3:1] == 3'b000);
    wire th_sample_plaus_fail= th_valid && th_node_ok && (th_flags[3:1] != 3'b000);

    reg [9:0]         th_node_oh;
    reg signed [15:0] sel_red_q7;
    reg signed [15:0] sel_red_clr_q7;
    reg signed [15:0] sel_yellow_q7;
    reg signed [15:0] sel_yellow_clr_q7;
    reg signed [15:0] sel_crit_q7;
    reg signed [15:0] sel_crit_clr_q7;

    always @(*) begin
        th_node_oh        = 10'd0;
        sel_red_q7        = 16'sd0;
        sel_red_clr_q7    = 16'sd0;
        sel_yellow_q7     = 16'sd0;
        sel_yellow_clr_q7 = 16'sd0;
        sel_crit_q7       = 16'sd0;
        sel_crit_clr_q7   = 16'sd0;
        case (th_node)
            4'd0: begin
                th_node_oh        = 10'h001;
                sel_red_q7        = ZV_NODE_STRUCTURE_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_STRUCTURE_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_STRUCTURE_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_STRUCTURE_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_STRUCTURE_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_STRUCTURE_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd1: begin
                th_node_oh        = 10'h002;
                sel_red_q7        = ZV_NODE_BATTERY_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_BATTERY_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_BATTERY_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_BATTERY_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_BATTERY_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_BATTERY_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd2: begin
                th_node_oh        = 10'h004;
                sel_red_q7        = ZV_NODE_REGULATOR_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_REGULATOR_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_REGULATOR_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_REGULATOR_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_REGULATOR_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_REGULATOR_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd3: begin
                th_node_oh        = 10'h008;
                sel_red_q7        = ZV_NODE_MCU_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_MCU_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_MCU_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_MCU_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_MCU_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_MCU_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd4: begin
                th_node_oh        = 10'h010;
                sel_red_q7        = ZV_NODE_FPGA_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_FPGA_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_FPGA_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_FPGA_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_FPGA_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_FPGA_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd5: begin
                th_node_oh        = 10'h020;
                sel_red_q7        = ZV_NODE_RADIO_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_RADIO_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_RADIO_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_RADIO_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_RADIO_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_RADIO_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd6: begin
                th_node_oh        = 10'h040;
                sel_red_q7        = ZV_NODE_PAYLOAD_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_PAYLOAD_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_PAYLOAD_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_PAYLOAD_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_PAYLOAD_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_PAYLOAD_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd7: begin
                th_node_oh        = 10'h080;
                sel_red_q7        = ZV_NODE_RADIATOR_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_RADIATOR_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_RADIATOR_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_RADIATOR_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_RADIATOR_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_RADIATOR_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd8: begin
                th_node_oh        = 10'h100;
                sel_red_q7        = ZV_NODE_PANEL_PZ_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_PANEL_PZ_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_PANEL_PZ_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_PANEL_PZ_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_PANEL_PZ_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_PANEL_PZ_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            4'd9: begin
                th_node_oh        = 10'h200;
                sel_red_q7        = ZV_NODE_PANEL_NZ_RED_Q7;
                sel_red_clr_q7    = ZV_NODE_PANEL_NZ_RED_Q7 - ZV_THERM_HYST_Q7;
                sel_yellow_q7     = ZV_NODE_PANEL_NZ_YELLOW_Q7;
                sel_yellow_clr_q7 = ZV_NODE_PANEL_NZ_YELLOW_Q7 - ZV_THERM_HYST_Q7;
                sel_crit_q7       = ZV_NODE_PANEL_NZ_CRIT_Q7;
                sel_crit_clr_q7   = ZV_NODE_PANEL_NZ_CRIT_Q7 - ZV_THERM_HYST_Q7;
            end
            default: begin
                th_node_oh        = 10'd0;
            end
        endcase
    end

    wire th_ge_yellow     = (th_temp >= sel_yellow_q7);
    wire th_lt_yellow_clr = (th_temp <  sel_yellow_clr_q7);
    wire th_ge_red        = (th_temp >= sel_red_q7);
    wire th_lt_red_clr    = (th_temp <  sel_red_clr_q7);
    wire th_ge_crit       = (th_temp >= sel_crit_q7);
    wire th_lt_crit_clr   = (th_temp <  sel_crit_clr_q7);

    wire [9:0] th_hit_valid_oh = th_sample_valid      ? th_node_oh : 10'd0;
    wire [9:0] th_hit_plaus_oh = th_sample_plaus_fail ? th_node_oh : 10'd0;

    wire th_blind_is_safe = |(th_hit_plaus_oh & ZV_SAFE_NODE_MASK);
    wire th_blind_new_ev  = |(th_hit_plaus_oh & ~blind_node_q);
    wire th_yellow_new_ev = |(th_hit_valid_oh & ~node_yellow_q) && th_ge_yellow;

    // -------------------------------------------------------------------------
    // 2. Per-node thermal breach flags and down-counters (generate, zero mux bloat)
    // -------------------------------------------------------------------------
    wire [9:0] next_yellow      = (node_yellow_q & ~(th_lt_yellow_clr ? th_hit_valid_oh : 10'd0))
                                  | (th_ge_yellow ? th_hit_valid_oh : 10'd0);
    wire [9:0] next_red_breach  = (node_red_breach_q & ~th_hit_plaus_oh & ~(th_ge_red ? 10'd0 : th_hit_valid_oh))
                                  | (th_ge_red ? th_hit_valid_oh : 10'd0);
    wire [9:0] next_crit_breach = (node_crit_breach_q & ~th_hit_plaus_oh & ~(th_ge_crit ? 10'd0 : th_hit_valid_oh))
                                  | (th_ge_crit ? th_hit_valid_oh : 10'd0);

    wire [9:0] red_clr_oh       = th_lt_red_clr  ? th_hit_valid_oh : 10'd0;
    wire [9:0] crit_clr_oh      = th_lt_crit_clr ? th_hit_valid_oh : 10'd0;
    wire [9:0] red_pre_active   = node_red_active_q  & ~red_clr_oh;
    wire [9:0] crit_pre_active  = node_crit_active_q & ~crit_clr_oh;

    wire [9:0] red_trip_mask;
    wire [9:0] crit_trip_mask;

    genvar gn;
    generate
        for (gn = 0; gn < 10; gn = gn + 1) begin : gen_th_tmr
            reg [TH_CNT_W-1:0] red_rem_q;
            reg [TH_CNT_W-1:0] crit_rem_q;

            wire red_run  = next_red_breach[gn]  && !red_pre_active[gn];
            wire crit_run = next_crit_breach[gn] && !crit_pre_active[gn];

            assign red_trip_mask[gn]  = tick_ms && red_run  && (red_rem_q  == {TH_CNT_W{1'b0}});
            assign crit_trip_mask[gn] = tick_ms && crit_run && (crit_rem_q == {TH_CNT_W{1'b0}});

            always @(posedge clk) begin
                if (rst) begin
                    red_rem_q  <= TH_RELOAD;
                    crit_rem_q <= TH_RELOAD;
                end else begin
                    if (!red_run)
                        red_rem_q <= TH_RELOAD;
                    else if (tick_ms && (red_rem_q != {TH_CNT_W{1'b0}}))
                        red_rem_q <= red_rem_q - TH_ONE;

                    if (!crit_run)
                        crit_rem_q <= TH_RELOAD;
                    else if (tick_ms && (crit_rem_q != {TH_CNT_W{1'b0}}))
                        crit_rem_q <= crit_rem_q - TH_ONE;
                end
            end
        end
    endgenerate

    wire [9:0] next_red_active  = red_pre_active  | red_trip_mask;
    wire [9:0] next_crit_active = crit_pre_active | crit_trip_mask;
    wire       red_trip_any     = |red_trip_mask;
    wire       crit_trip_any    = |crit_trip_mask;

    // Lowest-index winning node for event reporting.
    reg [3:0] red_trip_idx;
    reg [3:0] crit_trip_idx;
    integer ni;
    always @(*) begin
        red_trip_idx  = 4'd0;
        crit_trip_idx = 4'd0;
        for (ni = 9; ni >= 0; ni = ni - 1) begin
            if (red_trip_mask[ni])  red_trip_idx  = ni[3:0];
            if (crit_trip_mask[ni]) crit_trip_idx = ni[3:0];
        end
    end

    // -------------------------------------------------------------------------
    // 3. One-hot power overcurrent check & per-group down-counters
    // -------------------------------------------------------------------------
    wire pw_sample_valid = pw_valid && (pw_group < 3'd4);
    reg [3:0]  pw_grp_oh;
    reg [15:0] pw_cmd_sel;
    always @(*) begin
        pw_grp_oh  = 4'd0;
        pw_cmd_sel = cmd_mw_0_q;
        if (pw_sample_valid) begin
            case (pw_group[1:0])
                2'd0: begin pw_grp_oh = 4'h1; pw_cmd_sel = cmd_mw_0_q; end
                2'd1: begin pw_grp_oh = 4'h2; pw_cmd_sel = cmd_mw_1_q; end
                2'd2: begin pw_grp_oh = 4'h4; pw_cmd_sel = cmd_mw_2_q; end
                default: begin pw_grp_oh = 4'h8; pw_cmd_sel = cmd_mw_3_q; end
            endcase
        end
    end
    wire [16:0] pw_limit_mw = {1'b0, pw_cmd_sel} + {1'b0, ZV_PWR_MARGIN_MW};
    wire        pw_is_over  = ({1'b0, pw_power_mw} > pw_limit_mw);
    wire [3:0]  next_pwr_over = (pwr_over_q & ~pw_grp_oh) | (pw_is_over ? pw_grp_oh : 4'd0);

    wire [3:0] pw_trip_mask;
    wire       recover_accepted;

    genvar gg;
    generate
        for (gg = 0; gg < 4; gg = gg + 1) begin : gen_pw_tmr
            reg [PW_CNT_W-1:0] pw_rem_q;
            wire pw_run = next_pwr_over[gg] && !pwr_tripped_q[gg];
            assign pw_trip_mask[gg] = tick_ms && pw_run && (pw_rem_q == {PW_CNT_W{1'b0}});

            always @(posedge clk) begin
                if (rst || recover_accepted) begin
                    pw_rem_q <= PW_RELOAD;
                end else if (!pw_run) begin
                    pw_rem_q <= PW_RELOAD;
                end else if (tick_ms && (pw_rem_q != {PW_CNT_W{1'b0}})) begin
                    pw_rem_q <= pw_rem_q - PW_ONE;
                end
            end
        end
    endgenerate

    wire       pw_trip_any = |pw_trip_mask;
    reg [1:0]  pw_trip_idx;
    reg [15:0] pw_trip_cmd;
    always @(*) begin
        pw_trip_idx = 2'd0;
        pw_trip_cmd = cmd_mw_0_q;
        if      (pw_trip_mask[0]) begin pw_trip_idx = 2'd0; pw_trip_cmd = cmd_mw_0_q; end
        else if (pw_trip_mask[1]) begin pw_trip_idx = 2'd1; pw_trip_cmd = cmd_mw_1_q; end
        else if (pw_trip_mask[2]) begin pw_trip_idx = 2'd2; pw_trip_cmd = cmd_mw_2_q; end
        else if (pw_trip_mask[3]) begin pw_trip_idx = 2'd3; pw_trip_cmd = cmd_mw_3_q; end
    end

    // -------------------------------------------------------------------------
    // 4. Heartbeat watchdog down-counter
    // -------------------------------------------------------------------------
    wire hb_active = (EFF_HB_REQ_BOOT_I != 0) || hb_seen_q;
    wire hb_trip   = !hb_valid && tick_ms && hb_active && !host_lost_v &&
                     (hb_rem_q == {HB_CNT_W{1'b0}});

    // -------------------------------------------------------------------------
    // 5. Mode, TMR next-state, MODE_RECOVER, SET_LOAD, and event priority
    // -------------------------------------------------------------------------
    wire st_trigger = (mode_v == M_BOOT) &&
                      (self_test_done ||
                       ((EFF_AUTO_ST_I != 0) &&
                        (th_valid || pw_valid || hb_valid || load_valid || rec_valid || tick_ms)));
    wire st_ok_eff  = self_test_done ? self_test_ok : 1'b1;

    wire [3:0] th_blind_shed_vec = {
        |(th_hit_plaus_oh & ZV_GROUP_HEATS_NODE_MASK_PAYLOAD),
        |(th_hit_plaus_oh & ZV_GROUP_HEATS_NODE_MASK_HEATER_1),
        1'b0,
        1'b0
    };

    wire [9:0] all_hot_mask = next_red_breach | next_red_active |
                              next_crit_breach | next_crit_active;
    wire recover_blocked    = (|all_hot_mask) || (|next_pwr_over) ||
                              crit_trip_any || red_trip_any || pw_trip_any || hb_trip;

    // Limit constant lookups for event reporting (single tiny mux each).
    function signed [15:0] node_red_lim;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:    node_red_lim = ZV_NODE_STRUCTURE_RED_Q7;
                4'd1:    node_red_lim = ZV_NODE_BATTERY_RED_Q7;
                4'd2:    node_red_lim = ZV_NODE_REGULATOR_RED_Q7;
                4'd3:    node_red_lim = ZV_NODE_MCU_RED_Q7;
                4'd4:    node_red_lim = ZV_NODE_FPGA_RED_Q7;
                4'd5:    node_red_lim = ZV_NODE_RADIO_RED_Q7;
                4'd6:    node_red_lim = ZV_NODE_PAYLOAD_RED_Q7;
                4'd7:    node_red_lim = ZV_NODE_RADIATOR_RED_Q7;
                4'd8:    node_red_lim = ZV_NODE_PANEL_PZ_RED_Q7;
                4'd9:    node_red_lim = ZV_NODE_PANEL_NZ_RED_Q7;
                default: node_red_lim = 16'sd0;
            endcase
        end
    endfunction

    function signed [15:0] node_crit_lim;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:    node_crit_lim = ZV_NODE_STRUCTURE_CRIT_Q7;
                4'd1:    node_crit_lim = ZV_NODE_BATTERY_CRIT_Q7;
                4'd2:    node_crit_lim = ZV_NODE_REGULATOR_CRIT_Q7;
                4'd3:    node_crit_lim = ZV_NODE_MCU_CRIT_Q7;
                4'd4:    node_crit_lim = ZV_NODE_FPGA_CRIT_Q7;
                4'd5:    node_crit_lim = ZV_NODE_RADIO_CRIT_Q7;
                4'd6:    node_crit_lim = ZV_NODE_PAYLOAD_CRIT_Q7;
                4'd7:    node_crit_lim = ZV_NODE_RADIATOR_CRIT_Q7;
                4'd8:    node_crit_lim = ZV_NODE_PANEL_PZ_CRIT_Q7;
                4'd9:    node_crit_lim = ZV_NODE_PANEL_NZ_CRIT_Q7;
                default: node_crit_lim = 16'sd0;
            endcase
        end
    endfunction

    reg [2:0]  next_mode;
    reg        next_heater_latch;
    reg        next_red_latched;
    reg        next_crit_latched;
    reg [3:0]  next_shed_mask;
    reg        next_blind_safe;
    reg        next_blind_heater;
    reg        next_blind_payload;
    reg        next_blind_mfr;
    reg        next_blind_other;
    reg        next_host_lost;
    reg [9:0]  next_blind_node;
    reg [3:0]  next_faulted_groups;
    reg [3:0]  next_pwr_tripped;
    reg [15:0] next_cmd_0;
    reg [15:0] next_cmd_1;
    reg [15:0] next_cmd_2;
    reg [15:0] next_cmd_3;
    reg        next_rec_accepted;
    reg        next_heater_set;
    reg        next_ld_reject;
    reg [7:0]  next_ld_rej_reason;
    reg [15:0] next_ld_lim_val;

    reg        next_ev_valid;
    reg [15:0] next_ev_code;
    reg [7:0]  next_ev_sev;
    reg [7:0]  next_ev_chan;
    reg [31:0] next_ev_val;
    reg [31:0] next_ev_lim;

    reg        next_mc_valid;
    reg [2:0]  next_mc_from;
    reg [2:0]  next_mc_to;
    reg [15:0] next_mc_reason;

    reg        next_ack_valid;
    reg [15:0] next_ack_apid;
    reg [7:0]  next_ack_status;
    reg [7:0]  next_ack_reason;

    reg [15:0] ld_cur_mw;
    reg [15:0] ld_max_mw;
    reg [9:0]  ld_heats;
    reg [9:0]  eff_blind_mask;
    reg        ld_is_inc;
    reg        ld_hot;
    reg        ld_blind;
    reg        ld_mode_cap0;
    reg [15:0] ev_t16;
    reg [15:0] ev_lim16;
    reg [16:0] ev_plim17;

    assign recover_accepted = next_rec_accepted;

    always @(*) begin
        next_mode           = mode_v;
        next_heater_latch   = heater_latch_v;
        next_red_latched    = red_latched_v;
        next_crit_latched   = crit_latched_v;
        next_shed_mask      = shed_mask_v;
        next_blind_safe     = blind_safe_v;
        next_blind_heater   = blind_heater_v;
        next_blind_payload  = blind_payload_v;
        next_blind_mfr      = blind_mfr_v;
        next_blind_other    = blind_other_v;
        next_host_lost      = host_lost_v;
        next_blind_node     = blind_node_q | th_hit_plaus_oh;
        next_faulted_groups = faulted_groups_q;
        next_pwr_tripped    = pwr_tripped_q | pw_trip_mask;
        next_cmd_0          = cmd_mw_0_q;
        next_cmd_1          = cmd_mw_1_q;
        next_cmd_2          = cmd_mw_2_q;
        next_cmd_3          = cmd_mw_3_q;
        next_rec_accepted   = 1'b0;
        next_heater_set     = 1'b0;
        next_ld_reject      = 1'b0;
        next_ld_rej_reason  = ZV_TC_REASON_OK;
        next_ld_lim_val     = 16'd0;

        next_ev_valid       = 1'b0;
        next_ev_code        = ZV_EV_NONE;
        next_ev_sev         = ZV_SEV_INFO;
        next_ev_chan        = 8'd0;
        next_ev_val         = 32'd0;
        next_ev_lim         = 32'd0;

        next_mc_valid       = 1'b0;
        next_mc_from        = mode_v;
        next_mc_to          = mode_v;
        next_mc_reason      = ZV_REASON_NONE;

        next_ack_valid      = 1'b0;
        next_ack_apid       = 16'd0;
        next_ack_status     = ZV_TC_ACK_ACCEPTED;
        next_ack_reason     = ZV_TC_REASON_OK;

        ld_cur_mw           = 16'd0;
        ld_max_mw           = 16'd0;
        ld_heats            = 10'd0;
        eff_blind_mask      = 10'd0;
        ld_is_inc           = 1'b0;
        ld_hot              = 1'b0;
        ld_blind            = 1'b0;
        ld_mode_cap0        = 1'b0;
        ev_t16              = 16'd0;
        ev_lim16            = 16'd0;
        ev_plim17           = 17'd0;

        // 5a. Self-test completion
        if (st_trigger) begin
            next_mc_valid = 1'b1;
            next_mc_from  = M_BOOT;
            next_ev_valid = 1'b1;
            if (!st_ok_eff) begin
                next_mode      = M_SURVIVAL;
                next_shed_mask = next_shed_mask | ZV_MODE_SURVIVAL_CAP_LIMITED_MASK;
                next_cmd_2     = 16'd0;
                next_cmd_3     = 16'd0;
                next_mc_to     = M_SURVIVAL;
                next_mc_reason = ZV_REASON_SELF_TEST_FAIL;
                next_ev_code   = ZV_EV_FDIR_SELF_TEST_FAIL;
                next_ev_sev    = ZV_SEV_RED;
            end else if (crit_latched_v || (|node_crit_active_q)) begin
                next_mode      = M_SURVIVAL;
                next_shed_mask = next_shed_mask | ZV_MODE_SURVIVAL_CAP_LIMITED_MASK;
                next_cmd_2     = 16'd0;
                next_cmd_3     = 16'd0;
                next_mc_to     = M_SURVIVAL;
                next_mc_reason = ZV_REASON_LIMIT_CRITICAL;
                next_ev_code   = ZV_EV_FDIR_SELF_TEST_PASS;
            end else if (host_lost_v || red_latched_v || (|node_red_active_q) || blind_safe_v) begin
                next_mode      = M_SAFE;
                next_shed_mask = next_shed_mask | ZV_MODE_SAFE_CAP_LIMITED_MASK;
                next_cmd_2     = 16'd0;
                next_cmd_3     = 16'd0;
                next_mc_to     = M_SAFE;
                next_mc_reason = blind_safe_v ? ZV_REASON_SAFE_NODE_BLIND :
                                 (host_lost_v ? ZV_REASON_HOST_LOST : ZV_REASON_LIMIT_RED);
                next_ev_code   = ZV_EV_FDIR_SELF_TEST_PASS;
            end else if (blind_heater_v || blind_payload_v || blind_mfr_v || blind_other_v ||
                         (|blind_node_q)) begin
                next_mode      = M_DEGRADED;
                next_mc_to     = M_DEGRADED;
                next_mc_reason = ZV_REASON_SENSOR_ISOLATED;
                next_ev_code   = ZV_EV_FDIR_SELF_TEST_PASS;
            end else begin
                next_mode      = M_NOMINAL;
                next_mc_to     = M_NOMINAL;
                next_mc_reason = ZV_REASON_SELF_TEST_OK;
                next_ev_code   = ZV_EV_FDIR_SELF_TEST_PASS;
            end
        end

        // 5b. Plausibility failure / blind node
        if (th_sample_plaus_fail) begin
            if (|(th_hit_plaus_oh & BLIND_SAFE_MASK))    next_blind_safe    = 1'b1;
            if (|(th_hit_plaus_oh & BLIND_HEATER_MASK))  next_blind_heater  = 1'b1;
            if (|(th_hit_plaus_oh & BLIND_PAYLOAD_MASK)) next_blind_payload = 1'b1;
            if (|(th_hit_plaus_oh & BLIND_MFR_MASK))     next_blind_mfr     = 1'b1;
            if (|(th_hit_plaus_oh & BLIND_OTHER_MASK))   next_blind_other   = 1'b1;

            if (th_blind_is_safe) begin
                if ((next_mode == M_NOMINAL) || (next_mode == M_DEGRADED)) begin
                    next_mc_valid  = 1'b1;
                    next_mc_from   = mode_v;
                    next_mc_to     = M_SAFE;
                    next_mc_reason = ZV_REASON_SAFE_NODE_BLIND;
                    next_mode      = M_SAFE;
                    next_shed_mask = next_shed_mask | ZV_MODE_SAFE_CAP_LIMITED_MASK;
                    next_cmd_2     = 16'd0;
                    next_cmd_3     = 16'd0;
                end
            end else begin
                next_shed_mask = next_shed_mask | th_blind_shed_vec;
                if (th_blind_shed_vec[G_HEATER_1]) next_cmd_2 = 16'd0;
                if (th_blind_shed_vec[G_PAYLOAD])  next_cmd_3 = 16'd0;
                if (next_mode == M_NOMINAL) begin
                    next_mc_valid  = 1'b1;
                    next_mc_from   = mode_v;
                    next_mc_to     = M_DEGRADED;
                    next_mc_reason = ZV_REASON_SENSOR_ISOLATED;
                    next_mode      = M_DEGRADED;
                end
            end
        end

        // 5c. Thermal red & critical trips
        if (red_trip_any) begin
            next_red_latched  = 1'b1;
            next_heater_latch = 1'b1;
            next_shed_mask    = next_shed_mask | ZV_MODE_SAFE_CAP_LIMITED_MASK;
            next_cmd_2        = 16'd0;
            next_cmd_3        = 16'd0;
            if ((next_mode == M_NOMINAL) || (next_mode == M_DEGRADED)) begin
                next_mc_valid  = 1'b1;
                next_mc_from   = mode_v;
                next_mc_to     = M_SAFE;
                next_mc_reason = ZV_REASON_LIMIT_RED;
                next_mode      = M_SAFE;
            end
        end

        if (crit_trip_any) begin
            next_crit_latched = 1'b1;
            next_heater_latch = 1'b1;
            next_shed_mask    = next_shed_mask | ZV_MODE_SURVIVAL_CAP_LIMITED_MASK;
            next_cmd_2        = 16'd0;
            next_cmd_3        = 16'd0;
            if (next_mode != M_SURVIVAL) begin
                next_mc_valid  = 1'b1;
                next_mc_from   = mode_v;
                next_mc_to     = M_SURVIVAL;
                next_mc_reason = ZV_REASON_LIMIT_CRITICAL;
                next_mode      = M_SURVIVAL;
            end
        end

        // 5d. Power overcurrent trips (unprotected groups shed + faulted)
        if (pw_trip_any) begin
            next_faulted_groups = next_faulted_groups | (pw_trip_mask & ~ZV_PROTECTED_GROUP_MASK);
            next_shed_mask      = next_shed_mask | (pw_trip_mask & ~ZV_PROTECTED_GROUP_MASK);
            if (pw_trip_mask[G_HEATER_1] && !ZV_PROTECTED_GROUP_MASK[G_HEATER_1]) next_cmd_2 = 16'd0;
            if (pw_trip_mask[G_PAYLOAD]  && !ZV_PROTECTED_GROUP_MASK[G_PAYLOAD])  next_cmd_3 = 16'd0;
            if ((next_mode == M_NOMINAL) || (next_mode == M_DEGRADED)) begin
                next_mc_valid  = 1'b1;
                next_mc_from   = mode_v;
                next_mc_to     = M_SAFE;
                next_mc_reason = ZV_REASON_OVERCURRENT;
                next_mode      = M_SAFE;
                next_shed_mask = next_shed_mask | ZV_MODE_SAFE_CAP_LIMITED_MASK;
                next_cmd_2     = 16'd0;
                next_cmd_3     = 16'd0;
            end
        end

        // 5e. Heartbeat reset or timeout
        if (hb_valid) begin
            next_host_lost = 1'b0;
        end else if (hb_trip) begin
            next_host_lost = 1'b1;
            if ((next_mode == M_NOMINAL) || (next_mode == M_DEGRADED)) begin
                next_mc_valid  = 1'b1;
                next_mc_from   = mode_v;
                next_mc_to     = M_SAFE;
                next_mc_reason = ZV_REASON_HOST_LOST;
                next_mode      = M_SAFE;
                next_shed_mask = next_shed_mask | ZV_MODE_SAFE_CAP_LIMITED_MASK;
                next_cmd_2     = 16'd0;
                next_cmd_3     = 16'd0;
            end
        end

        // 5f. MODE_RECOVER (0x282)
        if (rec_valid) begin
            next_ack_valid = 1'b1;
            next_ack_apid  = {5'd0, ZV_APID_TC_MODE_RECOVER};
            if (mode_v == M_BOOT) begin
                next_ack_status = ZV_TC_ACK_REJECTED;
                next_ack_reason = ZV_TC_REASON_RECOVER_BOOT;
            end else if (next_mode == M_NOMINAL) begin
                next_ack_status = ZV_TC_ACK_REJECTED;
                next_ack_reason = ZV_TC_REASON_RECOVER_ILLEGAL;
            end else if (recover_blocked) begin
                next_ack_status = ZV_TC_ACK_REJECTED;
                next_ack_reason = ZV_TC_REASON_RECOVER_BREACH;
            end else begin
                next_rec_accepted   = 1'b1;
                next_ack_status     = ZV_TC_ACK_ACCEPTED;
                next_ack_reason     = ZV_TC_REASON_OK;
                next_mc_valid       = 1'b1;
                next_mc_from        = next_mode;
                next_mc_to          = M_NOMINAL;
                next_mc_reason      = ZV_REASON_RECOVER;
                next_mode           = M_NOMINAL;
                next_heater_latch   = 1'b0;
                next_red_latched    = 1'b0;
                next_crit_latched   = 1'b0;
                next_shed_mask      = 4'd0;
                next_blind_node     = 10'd0;
                next_blind_safe     = 1'b0;
                next_blind_heater   = 1'b0;
                next_blind_payload  = 1'b0;
                next_blind_mfr      = 1'b0;
                next_blind_other    = 1'b0;
                next_faulted_groups = 4'd0;
                next_pwr_tripped    = 4'd0;
                next_host_lost      = 1'b0;
            end
        end

        // 5g. SET_LOAD (0x280)
        if (load_valid) begin
            if (!rec_valid) begin
                next_ack_valid = 1'b1;
                next_ack_apid  = {5'd0, ZV_APID_TC_SET_LOAD};
            end
            if (load_group >= 3'd4) begin
                next_ld_reject     = 1'b1;
                next_ld_rej_reason = ZV_TC_REASON_BAD_GROUP;
            end else begin
                case (load_group[1:0])
                    2'd0: begin
                        ld_cur_mw = next_cmd_0;
                        ld_max_mw = ZV_GROUP_MAX_MW_BUS_3V3;
                        ld_heats  = ZV_GROUP_HEATS_NODE_MASK_BUS_3V3;
                    end
                    2'd1: begin
                        ld_cur_mw = next_cmd_1;
                        ld_max_mw = ZV_GROUP_MAX_MW_BUS_5V;
                        ld_heats  = ZV_GROUP_HEATS_NODE_MASK_BUS_5V;
                    end
                    2'd2: begin
                        // Heater command counts as 0 mW unless the voted
                        // heater_en flag is set, so any request after an SEU
                        // on cmd_mw_2_q is checked as an increase.
                        ld_cur_mw = heater_en_v ? next_cmd_2 : 16'd0;
                        ld_max_mw = ZV_GROUP_MAX_MW_HEATER_1;
                        ld_heats  = ZV_GROUP_HEATS_NODE_MASK_HEATER_1;
                    end
                    default: begin
                        ld_cur_mw = next_cmd_3;
                        ld_max_mw = ZV_GROUP_MAX_MW_PAYLOAD;
                        ld_heats  = ZV_GROUP_HEATS_NODE_MASK_PAYLOAD;
                    end
                endcase
                ld_is_inc = (load_power_mw > ld_cur_mw);
                eff_blind_mask = next_blind_node
                                 | (next_blind_safe    ? BLIND_SAFE_MASK    : 10'd0)
                                 | (next_blind_heater  ? BLIND_HEATER_MASK  : 10'd0)
                                 | (next_blind_payload ? BLIND_PAYLOAD_MASK : 10'd0)
                                 | (next_blind_mfr     ? BLIND_MFR_MASK     : 10'd0);
                ld_hot   = |(ld_heats & all_hot_mask);
                ld_blind = |(ld_heats & eff_blind_mask);
                case (next_mode)
                    M_BOOT:     ld_mode_cap0 = ZV_MODE_BOOT_CAP_LIMITED_MASK[load_group[1:0]];
                    M_SAFE:     ld_mode_cap0 = ZV_MODE_SAFE_CAP_LIMITED_MASK[load_group[1:0]];
                    M_SURVIVAL: ld_mode_cap0 = ZV_MODE_SURVIVAL_CAP_LIMITED_MASK[load_group[1:0]];
                    default:    ld_mode_cap0 = 1'b0;
                endcase

                if (!ZV_SWITCHABLE_GROUP_MASK[load_group[1:0]]) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_MODE_FORBIDDEN;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && next_faulted_groups[load_group[1:0]]) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_FAULTED;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && ZV_HEATER_GROUP_MASK[load_group[1:0]] &&
                             (next_heater_latch || (next_mode != M_NOMINAL))) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = next_heater_latch ? ZV_TC_REASON_LOAD_HOT : ZV_TC_REASON_MODE_FORBIDDEN;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && ld_hot) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_HOT;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && ld_blind) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_BLIND;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && (load_power_mw > ZV_PWR_CMD_MAX_MW)) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_MAX;
                    next_ld_lim_val    = ZV_PWR_CMD_MAX_MW;
                end else if (ld_is_inc && !load_auth && ZV_HEATER_GROUP_MASK[load_group[1:0]]) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_HEATER_UNAUTH;
                    next_ld_lim_val    = ld_cur_mw;
                end else if (ld_is_inc && !load_auth && (load_power_mw > ld_max_mw)) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_HAZARD_UNAUTH;
                    next_ld_lim_val    = ld_max_mw;
                end else if (ld_mode_cap0 && (load_power_mw != 16'd0)) begin
                    next_ld_reject     = 1'b1;
                    next_ld_rej_reason = ZV_TC_REASON_LOAD_CAPPED;
                    next_ld_lim_val    = 16'd0;
                end else begin
                    case (load_group[1:0])
                        2'd0:    next_cmd_0 = load_power_mw;
                        2'd1:    next_cmd_1 = load_power_mw;
                        2'd2: begin
                            next_cmd_2      = load_power_mw;
                            next_heater_set = 1'b1;
                        end
                        default: next_cmd_3 = load_power_mw;
                    endcase
                end
            end

            if (!rec_valid) begin
                next_ack_status = next_ld_reject ? ZV_TC_ACK_REJECTED : ZV_TC_ACK_ACCEPTED;
                next_ack_reason = next_ld_reject ? next_ld_rej_reason : ZV_TC_REASON_OK;
            end
        end

        // 5h. Event priority
        if (crit_trip_any) begin
            ev_t16        = (th_sample_valid && th_ge_crit) ? th_temp : last_crit_temp_q;
            ev_lim16      = node_crit_lim(crit_trip_idx);
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_LIMIT_CRITICAL;
            next_ev_sev   = ZV_SEV_RED;
            next_ev_chan  = {4'd0, crit_trip_idx};
            next_ev_val   = {{16{ev_t16[15]}}, ev_t16};
            next_ev_lim   = {{16{ev_lim16[15]}}, ev_lim16};
        end else if (red_trip_any) begin
            ev_t16        = (th_sample_valid && th_ge_red) ? th_temp : last_red_temp_q;
            ev_lim16      = node_red_lim(red_trip_idx);
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_LIMIT_RED;
            next_ev_sev   = ZV_SEV_RED;
            next_ev_chan  = {4'd0, red_trip_idx};
            next_ev_val   = {{16{ev_t16[15]}}, ev_t16};
            next_ev_lim   = {{16{ev_lim16[15]}}, ev_lim16};
        end else if (pw_trip_any) begin
            ev_plim17     = {1'b0, pw_trip_cmd} + {1'b0, ZV_PWR_MARGIN_MW};
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_OVERCURRENT;
            next_ev_sev   = ZV_SEV_RED;
            next_ev_chan  = {6'd0, pw_trip_idx};
            next_ev_val   = {16'd0, (pw_sample_valid && pw_is_over) ? pw_power_mw : last_over_mw_q};
            next_ev_lim   = {15'd0, ev_plim17};
        end else if (hb_trip) begin
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_HOST_LOST;
            next_ev_sev   = ZV_SEV_RED;
            next_ev_val   = EFF_HB_TIMEOUT_I[31:0];
            next_ev_lim   = EFF_HB_TIMEOUT_I[31:0];
        end else if (th_blind_new_ev) begin
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_SENSOR_BLIND;
            next_ev_sev   = th_blind_is_safe ? ZV_SEV_RED : ZV_SEV_YELLOW;
            next_ev_chan  = {4'd0, th_node};
            next_ev_val   = {24'd0, th_flags};
        end else if (th_yellow_new_ev && !st_trigger) begin
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_LIMIT_YELLOW;
            next_ev_sev   = ZV_SEV_YELLOW;
            next_ev_chan  = {4'd0, th_node};
            next_ev_val   = {{16{th_temp[15]}}, th_temp};
            next_ev_lim   = {{16{sel_yellow_q7[15]}}, sel_yellow_q7};
        end else if (next_rec_accepted) begin
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_RECOVER;
            next_ev_sev   = ZV_SEV_INFO;
            next_ev_val   = {29'd0, mode_v};
            next_ev_lim   = {29'd0, M_NOMINAL};
        end else if (load_valid && next_ld_reject && !st_trigger) begin
            next_ev_valid = 1'b1;
            next_ev_code  = ZV_EV_FDIR_CMD_BLOCKED;
            next_ev_sev   = ZV_SEV_INFO;
            next_ev_chan  = {5'd0, load_group};
            next_ev_val   = {16'd0, load_power_mw};
            next_ev_lim   = {16'd0, next_ld_lim_val};
        end
    end

    assign tmr_next = {
        next_host_lost,
        next_blind_other,
        next_blind_mfr,
        next_blind_payload,
        next_blind_heater,
        next_blind_safe,
        next_shed_mask,
        next_crit_latched,
        next_red_latched,
        next_heater_latch,
        next_mode
    };
    assign tmr_en = (tmr_next != tmr_voted);

    // -------------------------------------------------------------------------
    // 5i. Auxiliary TMR register: {hb_rem, heater_en} (review I1)
    // -------------------------------------------------------------------------
    // heater_en: set by an accepted heater_1 SET_LOAD, cleared whenever the
    // heater command becomes 0 (every FDIR path that cuts the heater zeroes
    // next_cmd_2). It is never derived from cmd_mw_2_q alone.
    wire heater_en_next = (next_heater_set || heater_en_v) && (next_cmd_2 != 16'd0);

    reg [HB_CNT_W-1:0] hb_rem_next;
    always @(*) begin
        hb_rem_next = hb_rem_q;
        if (hb_valid || next_rec_accepted)
            hb_rem_next = HB_RELOAD;
        else if (tick_ms && hb_active && !host_lost_v && (hb_rem_q != {HB_CNT_W{1'b0}}))
            hb_rem_next = hb_rem_q - HB_ONE;
    end

    localparam integer AUX_W = HB_CNT_W + 1;
    localparam [AUX_W-1:0] AUX_RESET_VAL = {HB_RELOAD, 1'b0};

    wire [AUX_W-1:0] aux_voted;
    wire             aux_mismatch;
`ifdef FORMAL
    // Formal SEU model for the auxiliary TMR copies: arbitrary flips in at
    // most one copy per cycle (same fault model as u_tmr_state).
    wire [AUX_W-1:0] fi_aux_a = $anyseq;
    wire [AUX_W-1:0] fi_aux_b = $anyseq;
    wire [AUX_W-1:0] fi_aux_c = $anyseq;
`else
    wire [AUX_W-1:0] fi_aux_a = {AUX_W{1'b0}};
    wire [AUX_W-1:0] fi_aux_b = {AUX_W{1'b0}};
    wire [AUX_W-1:0] fi_aux_c = {AUX_W{1'b0}};
`endif
    /* verilator lint_off UNUSEDSIGNAL */
    wire [AUX_W-1:0] aux_reg_a, aux_reg_b, aux_reg_c;
    wire [15:0]      aux_mismatch_count;
    /* verilator lint_on UNUSEDSIGNAL */

    (* keep = "true" *)
    tmr_reg #(
        .WIDTH    (AUX_W),
        .RESET_VAL(AUX_RESET_VAL),
        .SCRUB_EN (1),
        .COUNT_EN (0)
    ) u_tmr_aux (
        .clk           (clk),
        .rst           (rst),
        .en            (1'b1),
        .d             ({hb_rem_next, heater_en_next}),
        .fi_a          (fi_aux_a),
        .fi_b          (fi_aux_b),
        .fi_c          (fi_aux_c),
        .voted         (aux_voted),
        .reg_a         (aux_reg_a),
        .reg_b         (aux_reg_b),
        .reg_c         (aux_reg_c),
        .mismatch      (aux_mismatch),
        .mismatch_count(aux_mismatch_count)
    );

    assign heater_en_v = aux_voted[0];
    assign hb_rem_q    = aux_voted[AUX_W-1:1];

    // Registered heater gate computed from the voted next state.
    reg  heater_gate_q;
    wire heater_gate_next = ((next_mode == M_NOMINAL) || (next_mode == M_DEGRADED)) &&
                            !next_heater_latch &&
                            !next_shed_mask[G_HEATER_1] &&
                            heater_en_next;

    // -------------------------------------------------------------------------
    // 6. Sequential state registers
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            node_yellow_q      <= 10'd0;
            node_red_breach_q  <= 10'd0;
            node_red_active_q  <= 10'd0;
            node_crit_breach_q <= 10'd0;
            node_crit_active_q <= 10'd0;
            blind_node_q       <= 10'd0;
            last_red_temp_q    <= 16'd0;
            last_crit_temp_q   <= 16'd0;
            last_over_mw_q     <= 16'd0;

            cmd_mw_0_q         <= INIT_MW_G0;
            cmd_mw_1_q         <= INIT_MW_G1;
            cmd_mw_2_q         <= INIT_MW_G2;
            cmd_mw_3_q         <= INIT_MW_G3;

            pwr_over_q         <= 4'd0;
            pwr_tripped_q      <= 4'd0;
            faulted_groups_q   <= 4'd0;

            hb_seen_q          <= 1'b0;
            heater_gate_q      <= 1'b0;
            self_test_passed_q <= 1'b0;

            ev_valid           <= 1'b0;
            ev_code            <= ZV_EV_NONE;
            ev_sev             <= ZV_SEV_INFO;
            ev_chan            <= 8'd0;
            ev_val             <= 32'd0;
            ev_lim             <= 32'd0;

            mc_valid           <= 1'b0;
            mc_from            <= M_BOOT;
            mc_to              <= M_BOOT;
            mc_reason          <= ZV_REASON_NONE;

            ack_valid          <= 1'b0;
            ack_apid           <= 16'd0;
            ack_status         <= ZV_TC_ACK_ACCEPTED;
            ack_reason         <= ZV_TC_REASON_OK;
        end else begin
            node_yellow_q      <= next_yellow;
            node_red_breach_q  <= next_red_breach;
            node_red_active_q  <= next_red_active;
            node_crit_breach_q <= next_crit_breach;
            node_crit_active_q <= next_crit_active;
            blind_node_q       <= next_blind_node;
            if (th_sample_valid && th_ge_red)  last_red_temp_q  <= th_temp;
            if (th_sample_valid && th_ge_crit) last_crit_temp_q <= th_temp;
            if (pw_sample_valid && pw_is_over) last_over_mw_q   <= pw_power_mw;

            cmd_mw_0_q         <= next_cmd_0;
            cmd_mw_1_q         <= next_cmd_1;
            cmd_mw_2_q         <= next_cmd_2 ^ f_seu_cmd2;
            cmd_mw_3_q         <= next_cmd_3;

            pwr_over_q         <= next_pwr_over;
            pwr_tripped_q      <= next_pwr_tripped;
            faulted_groups_q   <= next_faulted_groups;

            if (hb_valid)
                hb_seen_q <= 1'b1;
            heater_gate_q <= heater_gate_next;

            if (st_trigger)
                self_test_passed_q <= st_ok_eff;

            ev_valid           <= next_ev_valid;
            ev_code            <= next_ev_code;
            ev_sev             <= next_ev_sev;
            ev_chan            <= next_ev_chan;
            ev_val             <= next_ev_val;
            ev_lim             <= next_ev_lim;

            mc_valid           <= next_mc_valid;
            mc_from            <= next_mc_from;
            mc_to              <= next_mc_to;
            mc_reason          <= next_mc_reason;

            ack_valid          <= next_ack_valid;
            ack_apid           <= next_ack_apid;
            ack_status         <= next_ack_status;
            ack_reason         <= next_ack_reason;
        end
    end

    // -------------------------------------------------------------------------
    // 7. Outputs (strictly safe gating on heater_gate and heater_duty_q10)
    // -------------------------------------------------------------------------
    assign mode             = mode_v;
    assign shed_mask        = shed_mask_v;
    assign faulted_groups   = faulted_groups_q;
    assign host_lost        = host_lost_v;
    assign heater_latched   = heater_latch_v;
    assign sensor_blind     = blind_safe_v || blind_heater_v || blind_payload_v ||
                              blind_mfr_v || blind_other_v || (|blind_node_q);
    assign self_test_passed = self_test_passed_q;
    // SEU observability: either TMR register disagreeing raises tmr_mismatch
    // (tmr_mismatch_count counts u_tmr_state mismatch cycles only).
    assign tmr_mismatch     = tmr_main_mismatch || aux_mismatch;

    assign heater_gate = heater_gate_q && arm_switch && !rst;

    // Shift-add Q0.10 scaling for heater_1 (10 W = 10000 mW -> 1024; 105/1024 ~= 0.10254).
    /* verilator lint_off UNUSEDSIGNAL */
    wire [22:0] heater_mul105 = ({7'd0, cmd_mw_2_q} << 6) +
                                ({7'd0, cmd_mw_2_q} << 5) +
                                ({7'd0, cmd_mw_2_q} << 3) +
                                {7'd0, cmd_mw_2_q};
    /* verilator lint_on UNUSEDSIGNAL */
    wire [12:0] heater_q10_raw = heater_mul105[22:10];
    assign heater_duty_q10 = (!heater_gate) ? 16'd0 :
                             ((cmd_mw_2_q >= ZV_PWR_CMD_MAX_MW) || (heater_q10_raw >= 13'd1024))
                                 ? 16'd1024 : {3'd0, heater_q10_raw};

    assign load_enable[0] = (cmd_mw_0_q != 16'd0);
    assign load_enable[1] = (!ZV_SWITCHABLE_GROUP_MASK[G_BUS_5V]) || (cmd_mw_1_q != 16'd0);
    assign load_enable[2] = heater_gate;
    assign load_enable[3] = (cmd_mw_3_q != 16'd0) && !shed_mask_v[G_PAYLOAD];

    assign group_power_mw = {cmd_mw_3_q, cmd_mw_2_q, cmd_mw_1_q, cmd_mw_0_q};

`ifdef FORMAL
    `include "supervisor_props.vh"
`endif
endmodule
