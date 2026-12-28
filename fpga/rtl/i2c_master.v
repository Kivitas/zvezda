// Lean I2C master with split open-drain outputs (scl_o/scl_oe, sda_i/sda_o/sda_oe).
// Active-high *_oe drives the bus low (*_o = 0); *_oe = 0 releases to pull-up.
// Each command executes:
//   - START (if bus idle) or Repeated START (if held and addr/rw changed), else continues byte
//   - 7-bit address + R/W (when START/Repeated START is issued) + slave ACK check
//   - 1-byte write (+ slave ACK check) or 1-byte read (+ master ACK if cmd_stop=0, NACK if cmd_stop=1)
//   - STOP if cmd_stop=1 or on slave NACK (rsp_ack_err=1); else holds SCL low for next command.
module i2c_master #(
    parameter CLK_HZ = 12_000_000,
    parameter I2C_HZ = 100_000
) (
    input  wire       clk,
    input  wire       rst,

    input  wire       cmd_valid,
    output wire       cmd_ready,
    input  wire [6:0] cmd_addr,
    input  wire       cmd_rw,      // 0 = write, 1 = read
    input  wire [7:0] cmd_wdata,
    input  wire       cmd_stop,    // 1 = STOP after byte, 0 = hold for repeated START / continue

    output reg        rsp_valid,
    output reg  [7:0] rsp_rdata,
    output reg        rsp_ack_err,
    output wire       busy,

    output wire       scl_o,
    output reg        scl_oe,
    input  wire       sda_i,
    output wire       sda_o,
    output reg        sda_oe
);
    localparam integer Q_RAW    = (CLK_HZ + 4 * I2C_HZ - 1) / (4 * I2C_HZ);
    localparam integer Q_DIV    = (Q_RAW < 2) ? 2 : Q_RAW;
    localparam integer QW       = $clog2(Q_DIV + 1);
    localparam integer Q_LAST_I = Q_DIV - 1;
    localparam [QW-1:0] Q_LAST  = Q_LAST_I[QW-1:0];
    localparam [QW-1:0] Q_ONE   = {{(QW-1){1'b0}}, 1'b1};

    localparam [3:0]
        ST_IDLE    = 4'd0,
        ST_START   = 4'd1,
        ST_RESTART = 4'd2,
        ST_TX_BIT  = 4'd3,
        ST_RX_BIT  = 4'd4,
        ST_ACK_RX  = 4'd5,
        ST_ACK_TX  = 4'd6,
        ST_STOP    = 4'd7,
        ST_HOLD    = 4'd8;

    // 2-FF synchroniser for asynchronous sda_i (idle-high)
    reg sda_meta;
    reg sda_sync;
    always @(posedge clk) begin
        if (rst) begin
            sda_meta <= 1'b1;
            sda_sync <= 1'b1;
        end else begin
            sda_meta <= sda_i;
            sda_sync <= sda_meta;
        end
    end

    reg [3:0]    state;
    reg [1:0]    phase;
    reg [QW-1:0] q_cnt;
    reg [2:0]    bit_idx;
    reg [7:0]    shift;
    reg          is_addr;
    reg          ack_nack;
    reg          err_reg;

    reg [6:0]    addr_reg;
    reg          rw_reg;
    reg [7:0]    wdata_reg;
    reg          stop_reg;

    reg [6:0]    prev_addr;
    reg          prev_rw;

    assign scl_o     = 1'b0;
    assign sda_o     = 1'b0;
    assign cmd_ready = (state == ST_IDLE) || (state == ST_HOLD);
    assign busy      = (state != ST_IDLE);

    wire q_tick = (q_cnt == Q_LAST);

    always @(posedge clk) begin
        if (rst) begin
            state       <= ST_IDLE;
            phase       <= 2'd0;
            q_cnt       <= {QW{1'b0}};
            bit_idx     <= 3'd0;
            shift       <= 8'd0;
            is_addr     <= 1'b0;
            ack_nack    <= 1'b0;
            err_reg     <= 1'b0;
            addr_reg    <= 7'd0;
            rw_reg      <= 1'b0;
            wdata_reg   <= 8'd0;
            stop_reg    <= 1'b0;
            prev_addr   <= 7'd0;
            prev_rw     <= 1'b0;
            rsp_valid   <= 1'b0;
            rsp_rdata   <= 8'd0;
            rsp_ack_err <= 1'b0;
            scl_oe      <= 1'b0;
            sda_oe      <= 1'b0;
        end else begin
            rsp_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    scl_oe <= 1'b0;
                    sda_oe <= 1'b0;
                    q_cnt  <= {QW{1'b0}};
                    phase  <= 2'd0;
                    if (cmd_valid) begin
                        addr_reg  <= cmd_addr;
                        rw_reg    <= cmd_rw;
                        wdata_reg <= cmd_wdata;
                        stop_reg  <= cmd_stop;
                        err_reg   <= 1'b0;
                        state     <= ST_START;
                    end
                end

                ST_HOLD: begin
                    scl_oe <= 1'b1;
                    sda_oe <= 1'b0;
                    q_cnt  <= {QW{1'b0}};
                    phase  <= 2'd0;
                    if (cmd_valid) begin
                        addr_reg  <= cmd_addr;
                        rw_reg    <= cmd_rw;
                        wdata_reg <= cmd_wdata;
                        stop_reg  <= cmd_stop;
                        err_reg   <= 1'b0;
                        if ((cmd_addr == prev_addr) && (cmd_rw == prev_rw)) begin
                            is_addr <= 1'b0;
                            bit_idx <= 3'd7;
                            if (!cmd_rw) begin
                                shift  <= cmd_wdata;
                                state  <= ST_TX_BIT;
                                sda_oe <= ~cmd_wdata[7];
                            end else begin
                                shift  <= 8'd0;
                                state  <= ST_RX_BIT;
                                sda_oe <= 1'b0;
                            end
                        end else begin
                            state <= ST_RESTART;
                        end
                    end
                end

                default: begin
                    if (!q_tick) begin
                        q_cnt <= q_cnt + Q_ONE;
                    end else begin
                        q_cnt <= {QW{1'b0}};
                        case (state)
                            ST_START: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0;
                                        sda_oe <= 1'b1; // SDA falls while SCL=1
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                        sda_oe <= 1'b1;
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        scl_oe <= 1'b1; // pull SCL low
                                        sda_oe <= 1'b1;
                                    end
                                    default: begin
                                        phase   <= 2'd0;
                                        state   <= ST_TX_BIT;
                                        is_addr <= 1'b1;
                                        shift   <= {addr_reg, rw_reg};
                                        bit_idx <= 3'd7;
                                        scl_oe  <= 1'b1;
                                        sda_oe  <= ~addr_reg[6];
                                    end
                                endcase
                            end

                            ST_RESTART: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0; // raise SCL while SDA=1
                                        sda_oe <= 1'b0;
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                        sda_oe <= 1'b1; // SDA falls while SCL=1
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        scl_oe <= 1'b1; // pull SCL low
                                        sda_oe <= 1'b1;
                                    end
                                    default: begin
                                        phase   <= 2'd0;
                                        state   <= ST_TX_BIT;
                                        is_addr <= 1'b1;
                                        shift   <= {addr_reg, rw_reg};
                                        bit_idx <= 3'd7;
                                        scl_oe  <= 1'b1;
                                        sda_oe  <= ~addr_reg[6];
                                    end
                                endcase
                            end

                            ST_TX_BIT: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0; // SCL rises
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        scl_oe <= 1'b1; // SCL falls, hold SDA
                                    end
                                    default: begin
                                        phase <= 2'd0;
                                        if (bit_idx != 3'd0) begin
                                            bit_idx <= bit_idx - 3'd1;
                                            shift   <= {shift[6:0], 1'b0};
                                            scl_oe  <= 1'b1;
                                            sda_oe  <= ~shift[6];
                                        end else begin
                                            state    <= ST_ACK_RX;
                                            ack_nack <= 1'b0;
                                            scl_oe   <= 1'b1;
                                            sda_oe   <= 1'b0; // release SDA for slave ACK
                                        end
                                    end
                                endcase
                            end

                            ST_ACK_RX: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd2: begin
                                        phase    <= 2'd3;
                                        ack_nack <= sda_sync;
                                        scl_oe   <= 1'b1;
                                    end
                                    default: begin
                                        phase <= 2'd0;
                                        if (ack_nack) begin
                                            err_reg <= 1'b1;
                                            state   <= ST_STOP;
                                            scl_oe  <= 1'b1;
                                            sda_oe  <= 1'b1;
                                        end else if (is_addr) begin
                                            is_addr <= 1'b0;
                                            bit_idx <= 3'd7;
                                            if (!rw_reg) begin
                                                shift  <= wdata_reg;
                                                state  <= ST_TX_BIT;
                                                scl_oe <= 1'b1;
                                                sda_oe <= ~wdata_reg[7];
                                            end else begin
                                                shift  <= 8'd0;
                                                state  <= ST_RX_BIT;
                                                scl_oe <= 1'b1;
                                                sda_oe <= 1'b0;
                                            end
                                        end else if (stop_reg) begin
                                            err_reg <= 1'b0;
                                            state   <= ST_STOP;
                                            scl_oe  <= 1'b1;
                                            sda_oe  <= 1'b1;
                                        end else begin
                                            rsp_valid   <= 1'b1;
                                            rsp_ack_err <= 1'b0;
                                            rsp_rdata   <= 8'd0;
                                            prev_addr   <= addr_reg;
                                            prev_rw     <= rw_reg;
                                            state       <= ST_HOLD;
                                            scl_oe      <= 1'b1;
                                            sda_oe      <= 1'b0;
                                        end
                                    end
                                endcase
                            end

                            ST_RX_BIT: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        shift  <= {shift[6:0], sda_sync};
                                        scl_oe <= 1'b1;
                                    end
                                    default: begin
                                        phase <= 2'd0;
                                        if (bit_idx != 3'd0) begin
                                            bit_idx <= bit_idx - 3'd1;
                                            scl_oe  <= 1'b1;
                                            sda_oe  <= 1'b0;
                                        end else begin
                                            state  <= ST_ACK_TX;
                                            scl_oe <= 1'b1;
                                            sda_oe <= ~stop_reg; // ACK if !stop, NACK if stop
                                        end
                                    end
                                endcase
                            end

                            ST_ACK_TX: begin
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        scl_oe <= 1'b1;
                                    end
                                    default: begin
                                        phase <= 2'd0;
                                        if (stop_reg) begin
                                            err_reg <= 1'b0;
                                            state   <= ST_STOP;
                                            scl_oe  <= 1'b1;
                                            sda_oe  <= 1'b1;
                                        end else begin
                                            rsp_valid   <= 1'b1;
                                            rsp_ack_err <= 1'b0;
                                            rsp_rdata   <= shift;
                                            prev_addr   <= addr_reg;
                                            prev_rw     <= rw_reg;
                                            state       <= ST_HOLD;
                                            scl_oe      <= 1'b1;
                                            sda_oe      <= 1'b0;
                                        end
                                    end
                                endcase
                            end

                            default: begin // ST_STOP
                                case (phase)
                                    2'd0: begin
                                        phase  <= 2'd1;
                                        scl_oe <= 1'b0; // raise SCL while SDA=0
                                        sda_oe <= 1'b1;
                                    end
                                    2'd1: begin
                                        phase  <= 2'd2;
                                        scl_oe <= 1'b0;
                                        sda_oe <= 1'b0; // release SDA while SCL=1 (STOP)
                                    end
                                    2'd2: begin
                                        phase  <= 2'd3;
                                        scl_oe <= 1'b0;
                                        sda_oe <= 1'b0;
                                    end
                                    default: begin
                                        phase       <= 2'd0;
                                        state       <= ST_IDLE;
                                        scl_oe      <= 1'b0;
                                        sda_oe      <= 1'b0;
                                        rsp_valid   <= 1'b1;
                                        rsp_ack_err <= err_reg;
                                        rsp_rdata   <= (!err_reg && rw_reg) ? shift : 8'd0;
                                    end
                                endcase
                            end
                        endcase
                    end
                end
            endcase
        end
    end
endmodule
