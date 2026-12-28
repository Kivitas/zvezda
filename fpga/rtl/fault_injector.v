// Fault-injection mask generator for TC 0x284 FAULT_INJECT.
// Converts a one-cycle (inj_valid, inj_target, inj_bit) command pulse into
// one-hot XOR masks for TMR copies A/B/C or duplicate lane B. Out-of-range
// targets or bit indices yield zero masks. When FAULT_INJECT_EN == 0 all
// outputs are tied to zero so synthesis removes all fault-injection logic.
module fault_injector #(
    parameter FAULT_INJECT_EN = 1,
    parameter TMR_WIDTH       = 16,
    parameter DUP_WIDTH       = 16
) (
    input  wire                 inj_valid,
    input  wire [7:0]           inj_target,
    input  wire [7:0]           inj_bit,
    output wire [TMR_WIDTH-1:0] fi_tmr_a,
    output wire [TMR_WIDTH-1:0] fi_tmr_b,
    output wire [TMR_WIDTH-1:0] fi_tmr_c,
    output wire [DUP_WIDTH-1:0] fi_dup_b
);
    `include "zv_codes.vh"

    generate
        if (FAULT_INJECT_EN != 0) begin : gen_fi_en
            genvar gi;
            for (gi = 0; gi < TMR_WIDTH; gi = gi + 1) begin : gen_tmr
                wire hit_bit = inj_valid && ({24'd0, inj_bit} == gi[31:0]);
                assign fi_tmr_a[gi] = hit_bit && (inj_target == ZV_FAULT_TARGET_TMR_A);
                assign fi_tmr_b[gi] = hit_bit && (inj_target == ZV_FAULT_TARGET_TMR_B);
                assign fi_tmr_c[gi] = hit_bit && (inj_target == ZV_FAULT_TARGET_TMR_C);
            end
            for (gi = 0; gi < DUP_WIDTH; gi = gi + 1) begin : gen_dup
                assign fi_dup_b[gi] = inj_valid && ({24'd0, inj_bit} == gi[31:0]) &&
                                      (inj_target == ZV_FAULT_TARGET_DUP_B);
            end
        end else begin : gen_fi_dis
            /* verilator lint_off UNUSEDSIGNAL */
            wire unused_fi = inj_valid ^ (|inj_target) ^ (|inj_bit);
            /* verilator lint_on UNUSEDSIGNAL */
            assign fi_tmr_a = {TMR_WIDTH{1'b0}};
            assign fi_tmr_b = {TMR_WIDTH{1'b0}};
            assign fi_tmr_c = {TMR_WIDTH{1'b0}};
            assign fi_dup_b = {DUP_WIDTH{1'b0}};
        end
    endgenerate
endmodule
