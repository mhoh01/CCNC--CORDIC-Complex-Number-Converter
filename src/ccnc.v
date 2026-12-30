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
//   Reset     : asynchron, active-low (rst_ni)
// =============================================================================
module ccnc_4bit (
  input  logic              clk_ci,     // rising-edge clock
  input  logic              rst_ni,     // async active-low reset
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
    logic [3:0] r_q, angle_q, r_d, angle_d;
    logic signed [14:0] addxa, addya, addza, addxb, addyb, addzb;
    assign    x_d = addxa+addxb;
    assign    y_d = addya+addyb;
    assign    z_d = addza+addzb;
    //combinatorical logic
    always_comb begin
        state_d = state_q;
        r_d = r_q;
        angle_d = angle_q;
        case (state_q)
            Ready, Output: begin
                if(valid_i == 1'b1) begin
                    state_d = Cordic_0;
                    if(x_i<0) begin
                        addxa = -$signed({{2{x_i[3]}}, x_i, 9'b0});
                        addya = -$signed({{2{y_i[3]}}, y_i, 9'b0});
                        addza = 15'sd4096;
                        addxb = 15'sd0;
                        addyb = 15'sd0;
                        addzb = 15'sd0;
                    end else begin
                        addxa = $signed({{2{x_i[3]}}, x_i, 9'b0});
                        addya = $signed({{2{y_i[3]}}, y_i, 9'b0});
                        addza = 15'sd0;
                        addxb = 15'sd0;
                        addyb = 15'sd0;
                        addzb = 15'sd0;
                    end
                end else begin
                    state_d = Ready;
                end
            end
            Cordic_0: begin
                state_d = Cordic_1;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd1024;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd1024;
                    addzb = z_q;
                end
            end
            Cordic_1: begin
                state_d = Cordic_2;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd605;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd605;
                    addzb = z_q;
                end
            end
            Cordic_2: begin
                state_d = Cordic_3;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd319;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd319;
                    addzb = z_q;
                end
            end
            Cordic_3: begin
                state_d = Cordic_4;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd162;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd162;
                    addzb = z_q;
                end
            end
            Cordic_4: begin
                state_d = Cordic_5;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd81;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd81;
                    addzb = z_q;
                end
            end
            Cordic_5: begin
                state_d = Cordic_6;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd41;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd41;
                    addzb = z_q;
                end
            end
            Cordic_6: begin
                state_d = Cordic_7;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd20;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd20;
                    addzb = z_q;
                end
            end
            Cordic_7: begin
                state_d = Cordic_8;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = (x_q >>> state_q);
                    addyb = y_q;
                    addza = - 15'sd10;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = -(x_q >>> state_q);
                    addyb = y_q;
                    addza = 15'sd10;
                    addzb = z_q;
                end
            end
            Cordic_8: begin
                state_d = Scale_0;
                if (y_q < 0) begin
                    addxa = -(y_q >>> state_q);
                    addxb = x_q;
                    addya = 15'sd256;
                    addyb = 15'sd0;
                    addza = - 15'sd5;
                    addzb = z_q;
                end else begin
                    addxa = (y_q >>> state_q);
                    addxb = x_q;
                    addya = 15'sd256;
                    addyb = 15'sd0;
                    addza = 15'sd5;
                    addzb = z_q;
                end
            end
            Scale_0: begin
                state_d = Scale_1;
                addxa = 15'sd0;
                addxb = x_q;
                addya = (x_q >>> 1);
                addyb = y_q;
                addza = 15'sd256;
                addzb = z_q;
            end
            Scale_1: begin
                state_d = Scale_2;
                addxa = 15'sd0;
                addxb = x_q;
                addya = (x_q >>> 4);
                addyb = y_q;
                addza = 15'sd0;
                addzb = z_q;
            end
            Scale_2: begin
                state_d = Scale_3;
                addxa = 15'sd0;
                addxb = x_q;
                addya = (x_q >>> 5);
                addyb = y_q;
                addza = 15'sd0;
                addzb = z_q;
            end
            Scale_3: begin
                state_d = Scale_4;
                addxa = 15'sd0;
                addxb = x_q;
                addya = (x_q >>> 7);
                addyb = y_q;
                addza = 15'sd0;
                addzb = z_q;
            end
            Scale_4: begin
                state_d = Output;
                addxa = 15'sd0;
                addxb = x_q;
                addya = (x_q >>> 8);
                addyb = y_q;
                addza = 15'sd0;
                addzb = z_q;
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
                x_d = x_q;
                y_d = y_q;
                z_d = z_q;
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
            r_q <=4'd0;
            angle_q <=4'd0;
        end else begin
            state_q <= state_d;
            x_q <= x_d;
            y_q <= y_d;
            z_q <= z_d;
            r_q <= r_d;
            angle_q <= angle_d;
        end
    end // always_ff

    //Output
    always_comb begin
        r_o = r_q; 
        angle_o = angle_q;
        ready_o = ((state_q == Ready) || (state_q == Output)) ? 1'b1 : 1'b0;
        valid_o = (state_q == Output);
    end

endmodule