// Triplicated register wrapper with tmr_voter, optional single-cycle scrub,
// fault-injection XOR masks, and a 16-bit saturating mismatch counter
// (COUNT_EN=0 removes the counter for small auxiliary registers).
// Triplicated storage registers carry keep/syn_preserve attributes so Yosys
// never merges the three copies even if fault masks are tied low.
module tmr_reg #(
    parameter             WIDTH     = 8,
    parameter [WIDTH-1:0] RESET_VAL = {WIDTH{1'b0}},
    parameter             SCRUB_EN  = 1,
    parameter             COUNT_EN  = 1   // 0: mismatch_count tied to 0 (saves a 16-bit counter)
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             en,
    input  wire [WIDTH-1:0] d,
    input  wire [WIDTH-1:0] fi_a,
    input  wire [WIDTH-1:0] fi_b,
    input  wire [WIDTH-1:0] fi_c,
    output wire [WIDTH-1:0] voted,
    output wire [WIDTH-1:0] reg_a,
    output wire [WIDTH-1:0] reg_b,
    output wire [WIDTH-1:0] reg_c,
    output wire             mismatch,
    output reg       [15:0] mismatch_count
);
    (* keep = "true", syn_preserve = 1 *) reg [WIDTH-1:0] reg_a_q;
    (* keep = "true", syn_preserve = 1 *) reg [WIDTH-1:0] reg_b_q;
    (* keep = "true", syn_preserve = 1 *) reg [WIDTH-1:0] reg_c_q;

    /* verilator lint_off UNUSEDSIGNAL */
    wire [2:0] unused_err_mask;
    /* verilator lint_on UNUSEDSIGNAL */

    (* keep = "true" *)
    tmr_voter #(
        .WIDTH(WIDTH)
    ) u_voter (
        .a       (reg_a_q),
        .b       (reg_b_q),
        .c       (reg_c_q),
        .voted   (voted),
        .mismatch(mismatch),
        .err_mask(unused_err_mask)
    );

    wire [WIDTH-1:0] next_a = en ? d : ((SCRUB_EN != 0) ? voted : reg_a_q);
    wire [WIDTH-1:0] next_b = en ? d : ((SCRUB_EN != 0) ? voted : reg_b_q);
    wire [WIDTH-1:0] next_c = en ? d : ((SCRUB_EN != 0) ? voted : reg_c_q);

    // Separate kept always blocks ensure Yosys 0.33 propagates `keep` onto each
    // inferred FF cell so opt_merge never collapses the three copies even when
    // fi_* are tied to 0, reg_* are left unconnected, and -flatten is used.
    (* keep = "true", syn_preserve = 1 *)
    always @(posedge clk) begin
        if (rst)
            reg_a_q <= RESET_VAL;
        else
            // XOR fault mask on captured next state so an injected flip is
            // observable for 1 cycle and counted before SCRUB_EN heals it.
            reg_a_q <= next_a ^ fi_a;
    end

    (* keep = "true", syn_preserve = 1 *)
    always @(posedge clk) begin
        if (rst)
            reg_b_q <= RESET_VAL;
        else
            reg_b_q <= next_b ^ fi_b;
    end

    (* keep = "true", syn_preserve = 1 *)
    always @(posedge clk) begin
        if (rst)
            reg_c_q <= RESET_VAL;
        else
            reg_c_q <= next_c ^ fi_c;
    end

    always @(posedge clk) begin
        if (rst)
            mismatch_count <= 16'd0;
        else if ((COUNT_EN != 0) && mismatch && (mismatch_count != 16'hFFFF))
            mismatch_count <= mismatch_count + 16'd1;
    end

    assign reg_a = reg_a_q;
    assign reg_b = reg_b_q;
    assign reg_c = reg_c_q;
endmodule
