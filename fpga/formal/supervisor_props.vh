// Formal properties for supervisor.v (CONTRACTS.md F1, F2, F3, ZV-FDIR-003).
// Included inside supervisor.v under `ifdef FORMAL.
// Run via: sby -f fpga/formal/supervisor.sby

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    // Start from synchronous reset in BMC base case.
    initial assume (rst);

    // Single-copy SEU fault model: at most one TMR copy may be perturbed per cycle.
    always @(*) begin
        assume (((fi_tmr_a == 16'd0) && (fi_tmr_b == 16'd0)) ||
                ((fi_tmr_a == 16'd0) && (fi_tmr_c == 16'd0)) ||
                ((fi_tmr_b == 16'd0) && (fi_tmr_c == 16'd0)));
    end

    // Symbolic thermal node checked for F1 across all 10 nodes.
    (* anyconst *) reg [3:0] f_node;
    always @(*) begin
        assume (f_node < 4'd10);
    end

    wire signed [15:0] f_node_red_q7     = node_red_lim(f_node);
    wire signed [15:0] f_node_red_clr_q7 = f_node_red_q7 - ZV_THERM_HYST_Q7;
    wire f_th_hit_valid = th_valid && (th_node == f_node) && th_flags[0] && (th_flags[3:1] == 3'b000);
    wire f_th_hit_plaus = th_valid && (th_node == f_node) && (th_flags[3:1] != 3'b000);

    // Read RTL down-counter for symbolic node f_node via constant generate mux.
    reg [TH_CNT_W-1:0] f_rtl_red_rem;
    always @(*) begin
        case (f_node)
            4'd0:    f_rtl_red_rem = gen_th_tmr[0].red_rem_q;
            4'd1:    f_rtl_red_rem = gen_th_tmr[1].red_rem_q;
            4'd2:    f_rtl_red_rem = gen_th_tmr[2].red_rem_q;
            4'd3:    f_rtl_red_rem = gen_th_tmr[3].red_rem_q;
            4'd4:    f_rtl_red_rem = gen_th_tmr[4].red_rem_q;
            4'd5:    f_rtl_red_rem = gen_th_tmr[5].red_rem_q;
            4'd6:    f_rtl_red_rem = gen_th_tmr[6].red_rem_q;
            4'd7:    f_rtl_red_rem = gen_th_tmr[7].red_rem_q;
            4'd8:    f_rtl_red_rem = gen_th_tmr[8].red_rem_q;
            default: f_rtl_red_rem = gen_th_tmr[9].red_rem_q;
        endcase
    end

    // Reference TMR state updated without fault injection (proves ZV-FDIR-003).
    reg [15:0] f_tmr_ref;
    // Shadow F1 tracker for symbolic node f_node (down-counter matching persistence).
    reg                f_node_breach;
    reg [TH_CNT_W-1:0] f_node_rem;
    reg                f_node_tripped;
    reg                f_node_above_hyst;
    reg                f_had_trip_then_rec;
    // Shadow F2 tracker: heater command accepted in NOMINAL since reset/SAFE/SURVIVAL/RECOVER.
    reg                f_heater_cmd_seen;
    // Shadow F3 tracker: remaining heartbeat ticks before timeout.
    reg [HB_CNT_W-1:0] f_hb_rem;
    reg                f_hb_expired;

    wire f_node_breach_eff = f_th_hit_plaus ? 1'b0 :
                             (f_th_hit_valid ? (th_temp >= f_node_red_q7) : f_node_breach);
    wire f_node_trip_now   = tick_ms && f_node_breach_eff && !f_node_tripped &&
                             (f_node_rem == {TH_CNT_W{1'b0}});
    wire f_node_clr_now    = f_th_hit_valid && (th_temp < f_node_red_clr_q7);

    wire f_rec_accepted   = next_rec_accepted;
    wire f_heater_load_ok = load_valid && (load_group == 3'd2) && load_auth &&
                            (load_power_mw != 16'd0) && !next_ld_reject && (next_mode == M_NOMINAL);

    always @(posedge clk) begin
        if (rst) begin
            f_tmr_ref           <= TMR_RESET_VAL;
            f_node_breach       <= 1'b0;
            f_node_rem          <= TH_RELOAD;
            f_node_tripped      <= 1'b0;
            f_node_above_hyst   <= 1'b0;
            f_had_trip_then_rec <= 1'b0;
            f_heater_cmd_seen   <= 1'b0;
            f_hb_rem            <= HB_RELOAD;
            f_hb_expired        <= 1'b0;
        end else begin
            f_tmr_ref <= tmr_en ? tmr_next : f_tmr_ref;

            // Shadow F1 updates
            f_node_breach <= f_node_breach_eff;
            if (f_rec_accepted) begin
                f_node_tripped    <= 1'b0;
                f_node_rem        <= TH_RELOAD;
                f_node_above_hyst <= 1'b0;
                if (f_node_tripped)
                    f_had_trip_then_rec <= 1'b1;
            end else if (f_node_trip_now) begin
                f_node_tripped    <= 1'b1;
                f_node_above_hyst <= 1'b1;
                f_node_rem        <= TH_RELOAD;
            end else begin
                if (!f_node_breach_eff || f_node_tripped)
                    f_node_rem <= TH_RELOAD;
                else if (tick_ms && (f_node_rem != {TH_CNT_W{1'b0}}))
                    f_node_rem <= f_node_rem - {{(TH_CNT_W-1){1'b0}}, 1'b1};

                if (f_node_clr_now)
                    f_node_above_hyst <= 1'b0;
            end

            // Shadow F2 updates
            if ((next_mode == M_BOOT) || (next_mode == M_SAFE) || (next_mode == M_SURVIVAL) ||
                (next_cmd_2 == 16'd0))
                f_heater_cmd_seen <= 1'b0;
            else if (f_heater_load_ok)
                f_heater_cmd_seen <= 1'b1;

            // Shadow F3 updates
            if (hb_valid || f_rec_accepted) begin
                f_hb_rem     <= HB_RELOAD;
                f_hb_expired <= 1'b0;
            end else if (tick_ms && hb_active && !f_hb_expired) begin
                if (f_hb_rem == {HB_CNT_W{1'b0}})
                    f_hb_expired <= 1'b1;
                else
                    f_hb_rem <= f_hb_rem - {{(HB_CNT_W-1){1'b0}}, 1'b1};
            end
        end
    end

    // Safety invariants and k-induction linkage
    always @(posedge clk) begin
        if (f_past_valid) begin
            // ZV-FDIR-003 (F4): at least two TMR copies always match the golden ref.
            assert (((tmr_state_a == f_tmr_ref) && (tmr_state_b == f_tmr_ref)) ||
                    ((tmr_state_a == f_tmr_ref) && (tmr_state_c == f_tmr_ref)) ||
                    ((tmr_state_b == f_tmr_ref) && (tmr_state_c == f_tmr_ref)));
            assert (tmr_voted == f_tmr_ref);
            assert (mode == f_tmr_ref[2:0]);
            assert (heater_latched == f_tmr_ref[3]);
            assert (shed_mask == f_tmr_ref[9:6]);
            assert (host_lost == f_tmr_ref[15]);

            // Legal mode encoding
            assert (mode <= M_SURVIVAL);

            // BOOT caps invariant
            if (mode == M_BOOT) begin
                assert (cmd_mw_2_q == 16'd0);
                assert (cmd_mw_3_q == 16'd0);
            end

            // F2: heater_gate strictly 0 during reset, BOOT, SAFE, SURVIVAL,
            // when latched, when arm_switch==0, when shed, or without accepted
            // authorised heater SET_LOAD in NOMINAL.
            assert (!rst || (heater_gate == 1'b0));
            assert (!((mode == M_BOOT) || (mode == M_SAFE) || (mode == M_SURVIVAL)) ||
                    (heater_gate == 1'b0));
            assert (arm_switch || (heater_gate == 1'b0));
            assert (!heater_latched || (heater_gate == 1'b0));
            assert (!shed_mask[G_HEATER_1] || (heater_gate == 1'b0));
            assert ((cmd_mw_2_q != 16'd0) || (heater_gate == 1'b0));
            assert ((heater_gate == 1'b1) || (heater_duty_q10 == 16'd0));
            assert (load_enable[G_HEATER_1] == heater_gate);
            assert ((cmd_mw_2_q == 16'd0) || f_heater_cmd_seen);
            assert (!heater_gate || f_heater_cmd_seen);

            // Inductive linkage for F1 (symbolic node f_node)
            assert (f_node_breach == node_red_breach_q[f_node]);
            assert (f_node_rem <= TH_RELOAD);
            assert (f_rtl_red_rem <= TH_RELOAD);
            if (!f_node_tripped) begin
                assert (!f_node_above_hyst);
                assert (!node_red_active_q[f_node]);
                assert (f_node_rem == f_rtl_red_rem);
            end else begin
                assert (heater_latched);
                assert (!heater_gate);
                assert (cmd_mw_2_q == 16'd0);
                assert (red_latched_v);
                assert ((mode == M_BOOT) || (mode == M_SAFE) || (mode == M_SURVIVAL));
                if (f_node_above_hyst) begin
                    assert (node_red_active_q[f_node]);
                    if (!f_node_clr_now)
                        assert (!f_rec_accepted);
                end
            end
            assert (!node_red_active_q[f_node] ||
                    (heater_latched && !heater_gate && f_node_tripped));
            assert (red_latched_v || (node_red_active_q == 10'd0));
            assert (heater_latch_v || (!red_latched_v && !crit_latched_v));
            assert (!heater_latch_v || (cmd_mw_2_q == 16'd0));
            assert (!((mode == M_SAFE) || (mode == M_SURVIVAL)) || (cmd_mw_2_q == 16'd0));
            assert (!((mode == M_SAFE) || (mode == M_SURVIVAL)) || (cmd_mw_3_q == 16'd0));
            assert (!((mode == M_SAFE) || (mode == M_SURVIVAL)) ||
                    ((shed_mask & ZV_MODE_SAFE_CAP_LIMITED_MASK) == ZV_MODE_SAFE_CAP_LIMITED_MASK));
            assert ((cmd_mw_2_q == 16'd0) || ((mode == M_NOMINAL) || (mode == M_DEGRADED)));
            assert ((cmd_mw_2_q == 16'd0) || !shed_mask[G_HEATER_1]);
            assert ((cmd_mw_2_q == 16'd0) || !heater_latched);

            // Inductive linkage for F3 (heartbeat timeout)
            assert (f_hb_rem <= HB_RELOAD);
            assert (hb_rem_q <= HB_RELOAD);
            assert (f_hb_expired == host_lost);
            if (!f_hb_expired)
                assert (hb_rem_q == f_hb_rem);
            assert (!host_lost || ((mode == M_BOOT) || (mode == M_SAFE) || (mode == M_SURVIVAL)));
            if (f_hb_expired && (mode != M_BOOT))
                assert ((mode == M_SAFE) || (mode == M_SURVIVAL));

            // Single-cycle SEU observability: any injected non-zero mask on reset-free
            // previous cycle raises tmr_mismatch immediately.
            if (!$past(rst) && (($past(fi_tmr_a) != 16'd0) ||
                                ($past(fi_tmr_b) != 16'd0) ||
                                ($past(fi_tmr_c) != 16'd0))) begin
                assert (tmr_mismatch == 1'b1);
            end

            // Reachability checks (cover tasks verify non-vacuity).
`ifdef F_COVER_MODES
            cover (mode == M_NOMINAL);
            cover (mode == M_DEGRADED);
            cover (mode == M_SAFE);
            cover (mode == M_SURVIVAL);
            cover (heater_gate == 1'b1);
`elsif F_COVER_F1_TRIP
            cover (f_node_tripped && !heater_gate && (mode == M_SAFE));
`elsif F_COVER_F1_REC
            cover (f_had_trip_then_rec && (mode == M_NOMINAL));
`elsif F_COVER_F3
            cover (f_hb_expired && (mode == M_SAFE));
`elsif F_COVER_TMR
            cover (tmr_mismatch && (tmr_voted == f_tmr_ref));
            cover (tmr_mismatch_count != 16'd0);
`else
            cover (mode == M_NOMINAL);
            cover (mode == M_DEGRADED);
            cover (mode == M_SAFE);
            cover (mode == M_SURVIVAL);
            cover (heater_gate == 1'b1);
            cover (f_node_tripped && !heater_gate && (mode == M_SAFE));
            cover (f_had_trip_then_rec && (mode == M_NOMINAL));
            cover (f_hb_expired && (mode == M_SAFE));
            cover (tmr_mismatch && (tmr_voted == f_tmr_ref));
            cover (tmr_mismatch_count != 16'd0);
`endif
        end
    end
