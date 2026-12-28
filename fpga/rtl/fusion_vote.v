// Per-sector range fusion voter for Stage 5 (sonar + LiDAR + radar).
// Standalone-verified pending ULX3S/ECP5 migration per ADR-0005 (not wired into
// iCE40UP5K zvezda_avionics.v because utilization is already 97.0% LCs).
//
// Sector packing (little-endian by sector index):
//   sector s occupies [16*s +: 16] (default N_SECTORS=3: 0=left, 1=front, 2=right).
//
// Bit-exact contract (matched by fpga/golden/fusion_vote.py):
//   - Active, non-isolated sensor qualifiers (*_valid is authoritative):
//       sonar_ok[s] = sonar_valid[s] & ~sonar_isolated[s]
//       lidar_ok[s] = lidar_valid[s]
//       radar_ok[s] = radar_valid[s]
//   - fused_mm[16*s +: 16]: minimum unsigned 16-bit range (mm) across active,
//       non-isolated sensors in sector s; INVALID_MM if none are active.
//   - disagree[s]: high iff sonar_ok[s] && lidar_ok[s] &&
//       |sonar_mm[s] - lidar_mm[s]| > DISAGREE_THRESH_MM.
//       (Crisp sonar-vs-lidar cross-check: isolating a bad sonar channel clears
//       disagree[s] and raises degraded. Radar acts as range/proximity fallback
//       and does not raise disagree.)
//   - prox_warn[s]: high iff any_ok[s] && (fused_s != INVALID_MM) &&
//       (fused_s < PROX_WARN_MM).
//   - degraded: |sonar_isolated (high if at least one sonar channel is isolated).
//   - blind[s]: ~any_ok[s] (no active, non-isolated sensor sees sector s).
//   - Latency: 1 clock cycle registered. On rst=1, out_valid=0,
//       fused_mm={N_SECTORS{INVALID_MM}}, disagree=0, prox_warn=0, degraded=0,
//       blind={N_SECTORS{1'b1}}. When in_valid=0, out_valid clears and data
//       outputs hold their previous registered values so all outputs stay aligned.
module fusion_vote #(
    parameter integer N_SECTORS          = 3,
    parameter [15:0]  DISAGREE_THRESH_MM = 16'd300,
    parameter [15:0]  PROX_WARN_MM       = 16'd500,
    parameter [15:0]  INVALID_MM         = 16'hFFFF
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    in_valid,
    input  wire [N_SECTORS*16-1:0] sonar_mm,
    input  wire [N_SECTORS-1:0]    sonar_valid,
    input  wire [N_SECTORS-1:0]    sonar_isolated,
    input  wire [N_SECTORS*16-1:0] lidar_mm,
    input  wire [N_SECTORS-1:0]    lidar_valid,
    input  wire [N_SECTORS*16-1:0] radar_mm,
    input  wire [N_SECTORS-1:0]    radar_valid,
    output reg  [N_SECTORS*16-1:0] fused_mm,
    output reg  [N_SECTORS-1:0]    disagree,
    output reg  [N_SECTORS-1:0]    prox_warn,
    output reg                     degraded,
    output reg  [N_SECTORS-1:0]    blind,
    output reg                     out_valid
);
    wire [N_SECTORS*16-1:0] fused_next;
    wire [N_SECTORS-1:0]    disagree_next;
    wire [N_SECTORS-1:0]    prox_next;
    wire [N_SECTORS-1:0]    blind_next;
    wire                    degraded_next = |sonar_isolated;

    genvar s;
    generate
        for (s = 0; s < N_SECTORS; s = s + 1) begin : g_sector
            wire [15:0] s_mm = sonar_mm[16*s +: 16];
            wire [15:0] l_mm = lidar_mm[16*s +: 16];
            wire [15:0] r_mm = radar_mm[16*s +: 16];

            wire s_ok   = sonar_valid[s] & ~sonar_isolated[s];
            wire l_ok   = lidar_valid[s];
            wire r_ok   = radar_valid[s];
            wire any_ok = s_ok | l_ok | r_ok;

            wire [15:0] min_sl = (s_ok && l_ok) ? ((s_mm <= l_mm) ? s_mm : l_mm) :
                                 s_ok           ? s_mm :
                                 l_ok           ? l_mm :
                                                  INVALID_MM;

            wire [15:0] fused_s = ((s_ok || l_ok) && r_ok) ? ((min_sl <= r_mm) ? min_sl : r_mm) :
                                  (s_ok || l_ok)           ? min_sl :
                                  r_ok                     ? r_mm :
                                                             INVALID_MM;

            // Unsigned 16-bit absolute difference cannot overflow.
            wire [15:0] diff_sl    = (s_mm >= l_mm) ? (s_mm - l_mm) : (l_mm - s_mm);
            wire        disagree_s = s_ok && l_ok && (diff_sl > DISAGREE_THRESH_MM);
            wire        prox_s     = any_ok && (fused_s != INVALID_MM) && (fused_s < PROX_WARN_MM);

            assign fused_next[16*s +: 16] = fused_s;
            assign disagree_next[s]       = disagree_s;
            assign prox_next[s]           = prox_s;
            assign blind_next[s]          = ~any_ok;
        end
    endgenerate

    always @(posedge clk) begin
        if (rst) begin
            fused_mm  <= {N_SECTORS{INVALID_MM}};
            disagree  <= {N_SECTORS{1'b0}};
            prox_warn <= {N_SECTORS{1'b0}};
            degraded  <= 1'b0;
            blind     <= {N_SECTORS{1'b1}};
            out_valid <= 1'b0;
        end else begin
            out_valid <= in_valid;
            if (in_valid) begin
                fused_mm  <= fused_next;
                disagree  <= disagree_next;
                prox_warn <= prox_next;
                degraded  <= degraded_next;
                blind     <= blind_next;
            end
        end
    end
endmodule
