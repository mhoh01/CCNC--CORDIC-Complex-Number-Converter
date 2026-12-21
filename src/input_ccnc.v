`default_nettype none

module input_ccnc (
    input  wire       clk,          // clock
    input  wire       rst_n,        // reset_n - low to reset
    input  wire [7:0] in,           // input pins
    input  wire       active_input, // high for 3 cycles: dummy, x, y
    output reg  [7:0] x_o,          // output x 
    output reg  [7:0] y_o,          // output y 
    output reg        ready         // output ready
);

    // State encoding
    localparam [2:0] S_IDLE  = 3'd0,
                     S_START = 3'd1,
                     S_IN_X  = 3'd2,
                     S_IN_Y  = 3'd3,
                     S_READY = 3'd4;

    reg [2:0] state;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_IDLE;
            ready <= 1'b0;
        end else begin
            // Default: ready pulses low unless set in S_IN_Y
            ready <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (active_input)
                        state <= S_START;
                end

                S_START: begin
                    if (active_input) begin
                        x_o   <= in;
                        state <= S_IN_X;
                    end else begin
                        state <= S_IDLE;
                    end
                end

                S_IN_X: begin
                    if (active_input) begin
                        y_o   <= in;
                        state <= S_IN_Y;
                    end else begin
                        state <= S_IDLE;
                    end
                end

                S_IN_Y: begin
                    if (!active_input) begin
                        ready <= 1'b1;
                        // x_o and y_o automatically hold their values
                        state <= S_READY;
                    end else begin
                        state <= S_IDLE;
                    end
                end

                S_READY: begin
                    state <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end

endmodule