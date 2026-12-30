`default_nettype none

// =============================================================================
// Iterativer 4-Bit Fixed-Point CORDIC (Vectoring-Modus, zirkulares System)
//   k_fixed   = 155 (0b10011011 = 2^-1 + 2^-4 + 2^-5 + 2^-7 + 2^-8)
//
// Ein-/Ausgänge:
//   valid_in   : 1-Bit, Start-Puls (wird in ST_IDLE übernommen; während der
//                Berechnung werden weitere Eingänge ignoriert)
//   x_in, y_in : 4-Bit Zweierkomplement (signed [-8 .. 7])
//   ready      : 1-Bit, High (1), wenn das Modul in ST_IDLE ist und ein neues
//                Sample annehmen kann (0 während ST_ITER / ST_SCALE)
//   valid_out  : 1-Bit, 1-Takt-Puls, sobald r_out/angle_out gültig sind
//   r_out      : 4-Bit unsigned [0 .. 11] (gesättigt auf max. 15)
//   angle_out  : 4-Bit unsigned [0 .. 15] (2*pi = 16; für (0,0) fest 0)
//
// Timing:
//   Latenz    : 15 Taktzyklen (1 Laden + 9 Iterationen + 5 K-Skalierungsschritte)
//   Durchsatz : 1 Sample / 15 Takte
//   Reset     : synchron, active-low (rst_n)
// =============================================================================
module ccnc_4bit (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              valid_in,
    input  wire signed [3:0] x_in,
    input  wire signed [3:0] y_in,
    output wire              ready,
    output reg               valid_out,
    output reg         [3:0] r_out,
    output reg         [3:0] angle_out
);

    // -------------------------------------------------------------------------
    // Zustandsdefinitionen und interne Register (gesamt: 61 Flip-Flops)
    // -------------------------------------------------------------------------
    localparam [1:0] ST_IDLE  = 2'd0,
                     ST_ITER  = 2'd1,
                     ST_SCALE = 2'd2;

    reg [1:0]         state;
    reg [3:0]         step;
    reg signed [14:0] x, y, z;
    reg               is_zero;

    // ready ist High, sobald das Modul im Leerlauf ist (0 zusätzliche FFs)
    assign ready = (state == ST_IDLE);

    // Input-Skalierung (Sign-Extension vor Negierung von -8!)
    wire signed [14:0] x_q9 = $signed({{2{x_in[3]}}, x_in, 9'b0});
    wire signed [14:0] y_q9 = $signed({{2{y_in[3]}}, y_in, 9'b0});

    // -------------------------------------------------------------------------
    // Gemeinsame Lookup-Tabelle für Shift-Weite und Drehwinkel
    // -------------------------------------------------------------------------
    reg [3:0]         shift_amt;
    reg signed [14:0] alpha;

    always @(*) begin
        shift_amt = 4'd0;
        alpha     = 15'sd0;

        if (state == ST_SCALE) begin
            // Aktive Bits von k_fixed = 155 (0b10011011)
            case (step)
                4'd0:    shift_amt = 4'd1;  // 2^-1
                4'd1:    shift_amt = 4'd4;  // 2^-4
                4'd2:    shift_amt = 4'd5;  // 2^-5
                4'd3:    shift_amt = 4'd7;  // 2^-7
                4'd4:    shift_amt = 4'd8;  // 2^-8
                default: shift_amt = 4'd0;
            endcase
        end else begin
            // CORDIC-Iterationen i = 0 .. 8
            case (step)
                4'd0:    begin shift_amt = 4'd0; alpha = 15'sd1024; end
                4'd1:    begin shift_amt = 4'd1; alpha = 15'sd605;  end
                4'd2:    begin shift_amt = 4'd2; alpha = 15'sd319;  end
                4'd3:    begin shift_amt = 4'd3; alpha = 15'sd162;  end
                4'd4:    begin shift_amt = 4'd4; alpha = 15'sd81;   end
                4'd5:    begin shift_amt = 4'd5; alpha = 15'sd41;   end
                4'd6:    begin shift_amt = 4'd6; alpha = 15'sd20;   end
                4'd7:    begin shift_amt = 4'd7; alpha = 15'sd10;   end
                4'd8:    begin shift_amt = 4'd8; alpha = 15'sd5;    end
                default: begin shift_amt = 4'd0; alpha = 15'sd0;    end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Geteilte Barrel-Shifter und Addier-/Subtrahier-Stufe
    // -------------------------------------------------------------------------
    wire signed [14:0] x_shift = x >>> shift_amt;   // [SHIFT] arithmetisch
    wire signed [14:0] y_shift = y >>> shift_amt;   // [SHIFT] arithmetisch

    // In ST_ITER:  y >= 0 -> x+y_shift, y-x_shift, z+alpha
    //              y <  0 -> x-y_shift, y+x_shift, z-alpha
    // In ST_SCALE: y akkumuliert nur + x_shift (K-Skalierung)
    wire               y_neg   = y[14];
    wire               y_add   = (state == ST_SCALE) || y_neg;

    wire signed [14:0] x_next  = y_neg ? (x - y_shift) : (x + y_shift);
    wire signed [14:0] y_next  = y_add ? (y + x_shift) : (y - x_shift);
    wire signed [14:0] z_next  = y_neg ? (z - alpha)   : (z + alpha);

    // Kombinatorisches Runden und Rückskalieren (am Ende von ST_SCALE übernommen)
    wire signed [14:0] r_rounded = y_next + 15'sd256;  // [ADD]   + 0.5 in Q9
    wire signed [14:0] r_scaled  = r_rounded >>> 9;    // [SHIFT] / 512
    wire signed [14:0] z_rounded = z      + 15'sd256;  // [ADD]   + 0.5 in Q9
    wire signed [14:0] z_scaled  = z_rounded >>> 9;    // [SHIFT] / 512

    // Bewusst ungenutzte obere Winkel-Bits abfangen (Modulo 16)
    wire _unused = &{z_scaled[14:4], 1'b0};

    // -------------------------------------------------------------------------
    // Getaktete Zustandsmaschine (1 + 9 + 5 = 15 Taktzyklen pro Sample)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            step      <= 4'd0;
            x         <= 15'sd0;
            y         <= 15'sd0;
            z         <= 15'sd0;
            is_zero   <= 1'b0;
            r_out     <= 4'd0;
            angle_out <= 4'd0;
            valid_out <= 1'b0;
        end else begin
            // valid_out ist ein sauberer 1-Takt-Puls
            valid_out <= 1'b0;

            case (state)
                // ST_IDLE: Warten auf valid_in, Input laden + Quadranten-Korrektur
                ST_IDLE: begin
                    if (valid_in) begin
                        is_zero <= (x_in == 4'sd0) && (y_in == 4'sd0);
                        if (x_q9 < 15'sd0) begin
                            x <= -x_q9;         // [NEG] Zweierkomplement-Negierung
                            y <= -y_q9;         // [NEG] Zweierkomplement-Negierung
                            z <= 15'sd4096;     // [CONST] pi = 8 << 9 = 4096
                        end else begin
                            x <= x_q9;
                            y <= y_q9;
                            z <= 15'sd0;
                        end
                        step  <= 4'd0;
                        state <= ST_ITER;
                    end
                end

                // ST_ITER: 9 CORDIC-Iterationen (step = 0 .. 8)
                ST_ITER: begin
                    x <= x_next;
                    z <= z_next;
                    if (step == 4'd8) begin
                        y     <= 15'sd0;        // y für K-Akkumulator zurücksetzen
                        step  <= 4'd0;
                        state <= ST_SCALE;
                    end else begin
                        y    <= y_next;
                        step <= step + 4'd1;
                    end
                end

                // ST_SCALE: K-Skalierung (step = 0 .. 4), dann Runden & Ausgabe
                ST_SCALE: begin
                    if (step == 4'd4) begin
                        if (r_scaled > 15'sd15)
                            r_out <= 4'd15;          // [SAT] uint4-Max
                        else if (r_scaled < 15'sd0)
                            r_out <= 4'd0;           // [SAT] Sicherheitsgrenze
                        else
                            r_out <= r_scaled[3:0];

                        // Bei (0, 0) Winkel fest auf 0 setzen (wie math.atan2(0, 0))
                        angle_out <= is_zero ? 4'd0 : z_scaled[3:0];
                        valid_out <= 1'b1;
                        step      <= 4'd0;
                        state     <= ST_IDLE;
                    end else begin
                        y    <= y_next;              // [ADD] akkumuliert x >>> shift_amt
                        step <= step + 4'd1;
                    end
                end

                default: begin
                    state <= ST_IDLE;
                    step  <= 4'd0;
                end
            endcase
        end
    end

endmodule