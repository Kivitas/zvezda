// Synchronous ring-buffer logic probe (PROBE_ARM 0x285 / PROBE 0x270).
// Infers block RAM (SB_RAM40_4K on iCE40UP5K) with synchronous write and 1-cycle synchronous read.
module logic_probe #(
    parameter WIDTH = 32,
    parameter DEPTH = 256   // power of 2
) (
    input  wire              clk,
    input  wire              rst,

    input  wire [WIDTH-1:0]  probe_in,
    input  wire              sample_en,

    input  wire              arm_valid,
    input  wire [15:0]       trigger_mask,
    input  wire [15:0]       pre_samples,

    output reg               armed,
    output reg               triggered,
    output reg               done,
    output reg  [15:0]       sample_count,

    input  wire              rd_req,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0]       rd_index,
    /* verilator lint_on UNUSEDSIGNAL */
    output reg               rd_valid,
    output reg  [WIDTH-1:0]  rd_data
);
    localparam integer AW         = $clog2(DEPTH);
    localparam integer DEPTH_M1_I = DEPTH - 1;
    localparam integer ONE_I      = 1;
    localparam [15:0]   DEPTH_M1_16 = DEPTH_M1_I[15:0];
    localparam [AW-1:0] DEPTH_M1_AW = DEPTH_M1_I[AW-1:0];
    localparam [AW-1:0] AW_ONE      = ONE_I[AW-1:0];

    reg [AW-1:0] wr_ptr;
    reg [AW-1:0] start_ptr;
    reg [AW-1:0] pre_cnt;
    reg [AW-1:0] post_rem;
    reg [AW-1:0] pre_req_reg;
    reg [15:0]   trig_mask_reg;

    (* ram_style = "block" *) reg [WIDTH-1:0] mem [0:DEPTH-1];

    wire mem_we   = !arm_valid && armed && !done && sample_en;
    wire [AW-1:0] rd_addr = start_ptr + rd_index[AW-1:0];

    always @(posedge clk) begin
        if (mem_we)
            mem[wr_ptr] <= probe_in;
    end

    always @(posedge clk) begin
        if (rd_req)
            rd_data <= mem[rd_addr];
    end

    wire trig_hit = (trig_mask_reg == 16'd0) || (|(probe_in[15:0] & trig_mask_reg));
    wire [AW-1:0] clamped_pre_w = (pre_samples > DEPTH_M1_16) ? DEPTH_M1_AW : pre_samples[AW-1:0];
    wire [AW-1:0] post_target   = DEPTH_M1_AW - pre_req_reg;
    wire [AW-1:0] wr_ptr_next   = wr_ptr + AW_ONE;
    wire [15:0]   sc_next       = sample_count + 16'd1;

    always @(posedge clk) begin
        if (rst) begin
            armed         <= 1'b0;
            triggered     <= 1'b0;
            done          <= 1'b0;
            sample_count  <= 16'd0;
            wr_ptr        <= {AW{1'b0}};
            start_ptr     <= {AW{1'b0}};
            pre_cnt       <= {AW{1'b0}};
            post_rem      <= {AW{1'b0}};
            trig_mask_reg <= 16'd0;
            pre_req_reg   <= {AW{1'b0}};
            rd_valid      <= 1'b0;
        end else begin
            rd_valid <= rd_req;

            if (arm_valid) begin
                armed         <= 1'b1;
                triggered     <= 1'b0;
                done          <= 1'b0;
                sample_count  <= 16'd0;
                wr_ptr        <= {AW{1'b0}};
                start_ptr     <= {AW{1'b0}};
                pre_cnt       <= {AW{1'b0}};
                post_rem      <= {AW{1'b0}};
                trig_mask_reg <= trigger_mask;
                pre_req_reg   <= clamped_pre_w;
            end else if (armed && !done && sample_en) begin
                wr_ptr <= wr_ptr_next;
                if (!triggered) begin
                    if (trig_hit) begin
                        triggered    <= 1'b1;
                        sample_count <= sc_next;
                        if (post_target == {AW{1'b0}}) begin
                            done      <= 1'b1;
                            armed     <= 1'b0;
                            start_ptr <= wr_ptr_next - sc_next[AW-1:0];
                        end else begin
                            post_rem <= post_target;
                        end
                    end else if (pre_cnt < pre_req_reg) begin
                        pre_cnt      <= pre_cnt + AW_ONE;
                        sample_count <= sc_next;
                    end
                end else begin
                    sample_count <= sc_next;
                    post_rem     <= post_rem - AW_ONE;
                    if (post_rem == AW_ONE) begin
                        done      <= 1'b1;
                        armed     <= 1'b0;
                        start_ptr <= wr_ptr_next - sc_next[AW-1:0];
                    end
                end
            end
        end
    end
endmodule
