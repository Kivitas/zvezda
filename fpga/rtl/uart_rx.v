// UART receiver, 8N1, mid-bit sampling after a 2-FF synchroniser.
// A start bit must still be low at its middle (glitch rejection). A low stop bit raises
// `framing_error` for one cycle, drops the byte and waits for the line to return high.
// A UART cannot be back-pressured: if a byte completes while the previous one is still waiting
// (m_valid && !m_ready) the new byte is dropped and `overrun` pulses.
module uart_rx #(
    parameter CLK_HZ = 12_000_000,
    parameter BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx,
    output reg  [7:0] m_data,
    output reg        m_valid,
    input  wire       m_ready,
    output reg        framing_error,
    output reg        overrun
);
    localparam integer DIV = (CLK_HZ + BAUD / 2) / BAUD;
    localparam integer CW  = $clog2(DIV + 1);
    localparam integer LAST_I = DIV - 1;
    localparam integer HALF_I = DIV / 2 - 1;
    localparam [CW-1:0] LAST = LAST_I[CW-1:0];
    localparam [CW-1:0] HALF = HALF_I[CW-1:0];

    localparam [1:0] S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;

    wire rxs;
    sync2 #(.W(1), .RST_VAL(1'b1)) u_sync (.clk(clk), .rst(rst), .d(rx), .q(rxs));

    reg [1:0]    state;
    reg [CW-1:0] cnt;
    reg [2:0]    bitn;
    reg [7:0]    shift;
    reg          armed;   // line has been seen high since the last frame

    always @(posedge clk) begin
        if (rst) begin
            state         <= S_IDLE;
            cnt           <= {CW{1'b0}};
            bitn          <= 3'd0;
            shift         <= 8'd0;
            armed         <= 1'b0;
            m_data        <= 8'd0;
            m_valid       <= 1'b0;
            framing_error <= 1'b0;
            overrun       <= 1'b0;
        end else begin
            framing_error <= 1'b0;
            overrun       <= 1'b0;
            if (m_valid && m_ready)
                m_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    cnt <= {CW{1'b0}};
                    if (rxs)
                        armed <= 1'b1;
                    else if (armed)
                        state <= S_START;
                end
                S_START: begin
                    if (cnt == HALF) begin
                        cnt   <= {CW{1'b0}};
                        bitn  <= 3'd0;
                        state <= rxs ? S_IDLE : S_DATA;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end
                S_DATA: begin
                    if (cnt == LAST) begin
                        cnt   <= {CW{1'b0}};
                        shift <= {rxs, shift[7:1]};
                        bitn  <= bitn + 3'd1;
                        if (bitn == 3'd7)
                            state <= S_STOP;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end
                default: begin  // S_STOP
                    if (cnt == LAST) begin
                        cnt   <= {CW{1'b0}};
                        state <= S_IDLE;
                        armed <= rxs;
                        if (!rxs) begin
                            framing_error <= 1'b1;
                        end else if (m_valid && !m_ready) begin
                            overrun <= 1'b1;
                        end else begin
                            m_data  <= shift;
                            m_valid <= 1'b1;
                        end
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end
            endcase
        end
    end
endmodule
