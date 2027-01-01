// Formal properties for zvezda_avionics.v (review C1: replay-injection heater safety).
// Included inside zvezda_avionics.v under `ifdef FORMAL.
// Run via: sby -f fpga/formal/avionics_safety.sby
//
//   C1a: the physical heater output (heater_gate_o, load_enable_o[2]) is 0
//        whenever replay-injection mode is active, whatever the supervisor
//        decides (its tick, hence its heartbeat watchdog, is frozen then).
//   C1b: with REPLAY_EN == 0, inject mode can never become active and every
//        executed SET_INJECT_MODE TC is answered with TC_ACK status 2
//        (reason DISABLED, or BAD_LEN for a malformed payload).

    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;

    initial assume (rst);

    always @(*) begin
        assert (!inject_mode_q || !heater_gate_o);
        assert (!inject_mode_q || !load_enable_o[2]);
        assert (heater_gate_o == load_enable_o[2]);
        assert (!heater_gate_o || sup_heater_gate);
        if (REPLAY_EN == 0) begin
            assert (!inject_mode_r);
            assert (!inject_mode_q);
            assert (!dbg_inject_mode);
        end
    end

    always @(posedge clk) begin
        if (f_past_valid && (REPLAY_EN == 0) && !$past(rst) &&
            ($past(tc_state) == TC_EXEC) &&
            ($past(tc_apid_q) == ZV_APID_TC_SET_INJECT_MODE)) begin
            assert (pend_ack);
            assert (ack_status_q == ZV_TC_ACK_REJECTED[1:0]);
            assert ((ack_reason_q == ZV_TC_REASON_DISABLED[4:0]) ||
                    (ack_reason_q == ZV_TC_REASON_BAD_LEN[4:0]));
            assert (tc_state == TC_RECV);
        end
    end
