`default_nettype none

// =============================================================================
// Iterativer 4-Bit Fixed-Point CORDIC (Vectoring-Modus, zirkulares System)
//   k_fixed   = 155 (0b10011011 = 2^-1 + 2^-4 + 2^-5 + 2^-7 + 2^-8)
//
// Ein-/Ausgänge:
//   valid_i   : 1-Bit, Start-Puls (wird in Ready übernommen; während der
//                Berechnung werden weitere Eingänge ignoriert)
//   x_i, y_i : 4-Bit Zweierkomplement (signed [-8 .. 7])
//   ready_o      : 1-Bit, High (1), wenn das Modul in Ready ist und ein neues
//                Sample annehmen kann (0 während Cordic / Scale)
//   valid_o  : 1-Bit, 1-Takt-Puls, sobald r_o/angle_o gültig sind
//   r_o     : 4-Bit unsigned [0 .. 11] (gesättigt auf max. 15)
//   angle_o  : 4-Bit unsigned [0 .. 15] (2*pi = 16; für (0,0) fest 0)
//
// Timing:
//   Latenz    : 14 Taktzyklen (9 Iterationen + 5 K-Skalierungsschritte)
//   Durchsatz : 1 Sample / 15 Takte 
//   Reset     : ynchron, active-low (rst_ni)
// =============================================================================
module ccnc_4bit (
  input  logic              clk_ci,     // rising-edge clock
  input  logic              rst_ni,     // sync active-low reset
  input  logic              valid_i,
  input  logic signed [3:0] x_i,
  input  logic signed [3:0] y_i,
  output logic              ready_o,
  output logic              valid_o,
  output logic        [3:0] r_o,
  output logic        [3:0] angle_o
);
    typedef enum logic [3:0] {
        Cordic_0,
        Cordic_1,
        Cordic_2,
        Cordic_3,
        Cordic_4,
        Cordic_5,
        Cordic_6,
        Cordic_7,
        Cordic_8,
        Ready,
        Scale_0,
        Scale_1,
        Scale_2,
        Scale_3,
        Scale_4,
        Output
    } state_t;


    state_t state_q, state_d; //state
    logic signed [14:0] x_q, y_q, z_q, x_d, y_d, z_d; //Registers
    logic signed ready_q, valid_q, ready_d, valid_d; //Registers
    logic [3:0] r_q, angle_q, r_d, angle_d;
    logic signed [14:0] a;
    //combinatorical logic
    always_comb begin
        state_d = state_q;
        x_d = x_q;
        y_d = y_q;
        z_d = z_q;
        r_d = r_q;
        angle_d = angle_q;
        ready_d = 1'b0;
        valid_d = 1'b0;
        a = 15'sd0;
        case (state_q)
            Ready, Output: begin
                if(valid_i == 1'b1) begin
                    state_d = Cordic_0;
                    if(x_i<0) begin
                        x_d = -$signed({{2{x_i[3]}}, x_i, 9'b0});
                        y_d = -$signed({{2{y_i[3]}}, y_i, 9'b0});
                        z_d = 15'sd4096;
                    end else begin
                        x_d = $signed({{2{x_i[3]}}, x_i, 9'b0});
                        y_d = $signed({{2{y_i[3]}}, y_i, 9'b0});
                        z_d = 15'sd0;
                    end
                end else begin
                    state_d = Ready;
                    ready_d = 1'b1;
                end
            end
            Cordic_0: begin
                state_d = Cordic_1;
                a = 15'sd1024;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_1: begin
                state_d = Cordic_2;
                a = 15'sd605;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_2: begin
                state_d = Cordic_3;
                a = 15'sd319;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_3: begin
                state_d = Cordic_4;
                a = 15'sd162;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_4: begin
                state_d = Cordic_5;
                a = 15'sd81;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_5: begin
                state_d = Cordic_6;
                a = 15'sd41;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_6: begin
                state_d = Cordic_7;
                a = 15'sd20;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_7: begin
                state_d = Cordic_8;
                a = 15'sd10;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = y_q + (x_q >>> state_q);
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = y_q - (x_q >>> state_q);
                    z_d = z_q + a;
                end
            end
            Cordic_8: begin
                state_d = Scale_0;
                a = 15'sd5;
                if (y_q < 0) begin
                    x_d = x_q - (y_q >>> state_q);
                    y_d = 15'sd256;
                    z_d = z_q - a;
                end else begin
                    x_d = x_q + (y_q >>> state_q);
                    y_d = 15'sd256;
                    z_d = z_q + a;
                end
            end
            Scale_0: begin
                state_d = Scale_1;
                x_d = x_q;
                y_d = y_q + (x_q >>> 1);
                z_d = z_q + 15'sd256;
            end
            Scale_1: begin
                state_d = Scale_2;
                x_d = x_q;
                y_d = y_q + (x_q >>> 4);
                z_d = z_q;
            end
            Scale_2: begin
                state_d = Scale_3;
                x_d = x_q;
                y_d = y_q + (x_q >>> 5);
                z_d = z_q;
            end
            Scale_3: begin
                state_d = Scale_4;
                x_d = x_q;
                y_d = y_q + (x_q >>> 7);
                z_d = z_q;
            end
            Scale_4: begin
                state_d = Output;
                x_d = x_q;
                y_d = y_q + (x_q >>> 8);
                z_d = z_q;
                ready_d = 1'b1;
                valid_d = 1'b1;
                if (y_d > 15'sd7680) begin
                    r_d = 4'd15;
                end else if (y_d < 15'sd0) begin
                    r_d = 4'd0;
                end else begin
                    r_d = y_d[12:9];
                end

                if (x_q == 15'sd0) begin
                    angle_d = 4'd0;
                end else begin
                    angle_d = z_q[12:9];
                end
            end
            default: begin
                state_d = Ready; // handles parasitic/illegal states
            end
        endcase
    end // always_comb

    //state transition
    always_ff @(posedge clk_ci) begin
        if (rst_ni == 1'b0) begin
            state_q <= Ready;
            x_q <=15'sd0;
            y_q <=15'sd0;
            z_q <=15'sd0;
            r_q <=4'sd0;
            angle_q <=4'sd0;
            ready_q <= 1'b1;
            valid_q <= 1'b0;
        end else begin
            state_q <= state_d;
            x_q <= x_d;
            y_q <= y_d;
            z_q <= z_d;
            r_q <= r_d;
            angle_q <= angle_d;
            ready_q <= ready_d;
            valid_q <= valid_d;
        end
    end // always_ff

    //Output
    always_comb begin
        r_o = r_q; 
        angle_o = angle_q;
        ready_o = ready_q;
        valid_o = valid_q;
    end

endmodule