`default_nettype none
// =============================================================================
// Pipelined 4-Bit Fixed-Point CORDIC (Vectoring-Modus, zirkulares System)
// Exakte Hardware-Umsetzung der Python-Referenz:
//   frac_bits = 9 (scale = 512), iterations = 9, k_bits = 8
//   k_fixed   = 155 (0b10011011 = 2^-1 + 2^-4 + 2^-5 + 2^-7 + 2^-8)
//
// Ein-/Ausgänge:
//   valid_in   : 1-Bit, High (1), wenn x_in/y_in gültige Eingangsdaten führen
//   x_in, y_in : 4-Bit Zweierkomplement (signed [-8 .. 7])
//   valid_out  : 1-Bit, High (1), wenn r_out/angle_out gültige Ergebnisse liefern
//                (entspricht valid_in, um 12 Taktzyklen verzögert)
//   r_out      : 4-Bit unsigned [0 .. 11] (gesättigt auf max. 15)
//   angle_out  : 4-Bit unsigned [0 .. 15] (2*pi = 16)
//
// Pipeline-Daten:
//   Latenz    : 12 Taktzyklen
//   Durchsatz : 1 Sample / Takt
//   Reset     : synchron, active-low (rst_n)
// =============================================================================
module ccnc_4bit (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              valid_in,
    input  wire signed [3:0] x_in,
    input  wire signed [3:0] y_in,
    output reg               valid_out,
    output reg         [3:0] r_out,
    output reg         [3:0] angle_out
);

    // -------------------------------------------------------------------------
    // Kombinatorische Vorstufen (Vorzeichenerweiterung, Skalierung & Rundung)
    // -------------------------------------------------------------------------
    // Vor Negierung (-8!) unbedingt auf 15 Bit sign-extenden
    wire signed [14:0] x_ext = $signed({{11{x_in[3]}}, x_in});
    wire signed [14:0] y_ext = $signed({{11{y_in[3]}}, y_in});

    wire signed [14:0] x_q9  = x_ext <<< 9;          // [SHIFT] * 512 (Q9)
    wire signed [14:0] y_q9  = y_ext <<< 9;          // [SHIFT] * 512 (Q9)

    // -------------------------------------------------------------------------
    // Pipeline-Register (benannt für direkte Sichtbarkeit in der Waveform)
    // -------------------------------------------------------------------------
    // Stufe 0: Input-Skalierung + Quadranten-Korrektur
    reg signed [14:0] x_0, y_0, z_0;
    reg               v_0;

    // Stufen 1 .. 9: CORDIC-Iterationen i = 0 .. 8
    reg signed [14:0] x_1, y_1, z_1; reg v_1;
    reg signed [14:0] x_2, y_2, z_2; reg v_2;
    reg signed [14:0] x_3, y_3, z_3; reg v_3;
    reg signed [14:0] x_4, y_4, z_4; reg v_4;
    reg signed [14:0] x_5, y_5, z_5; reg v_5;
    reg signed [14:0] x_6, y_6, z_6; reg v_6;
    reg signed [14:0] x_7, y_7, z_7; reg v_7;
    reg signed [14:0] x_8, y_8, z_8; reg v_8;
    reg signed [14:0] x_9, y_9, z_9; reg v_9;

    // Stufe 10: Verstärkungskorrektur (K ≈ 155 / 256)
    reg signed [14:0] r_int_10, z_10;
    reg               v_10;

    // Kombinatorisches Runden und Rückskalieren vor Stufe 11
    wire signed [14:0] r_rounded = r_int_10 + 15'sd256; // [ADD]   + 0.5 in Q9
    wire signed [14:0] r_scaled  = r_rounded >>> 9;     // [SHIFT] / 512
    wire signed [14:0] z_rounded = z_10     + 15'sd256; // [ADD]   + 0.5 in Q9
    wire signed [14:0] z_scaled  = z_rounded >>> 9;     // [SHIFT] / 512

    // -------------------------------------------------------------------------
    // Getaktete Pipeline-Logik (Stufe 0 bis Stufe 11)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            x_0 <= 15'sd0; y_0 <= 15'sd0; z_0 <= 15'sd0; v_0 <= 1'b0;
            x_1 <= 15'sd0; y_1 <= 15'sd0; z_1 <= 15'sd0; v_1 <= 1'b0;
            x_2 <= 15'sd0; y_2 <= 15'sd0; z_2 <= 15'sd0; v_2 <= 1'b0;
            x_3 <= 15'sd0; y_3 <= 15'sd0; z_3 <= 15'sd0; v_3 <= 1'b0;
            x_4 <= 15'sd0; y_4 <= 15'sd0; z_4 <= 15'sd0; v_4 <= 1'b0;
            x_5 <= 15'sd0; y_5 <= 15'sd0; z_5 <= 15'sd0; v_5 <= 1'b0;
            x_6 <= 15'sd0; y_6 <= 15'sd0; z_6 <= 15'sd0; v_6 <= 1'b0;
            x_7 <= 15'sd0; y_7 <= 15'sd0; z_7 <= 15'sd0; v_7 <= 1'b0;
            x_8 <= 15'sd0; y_8 <= 15'sd0; z_8 <= 15'sd0; v_8 <= 1'b0;
            x_9 <= 15'sd0; y_9 <= 15'sd0; z_9 <= 15'sd0; v_9 <= 1'b0;

            r_int_10  <= 15'sd0;
            z_10      <= 15'sd0;
            v_10      <= 1'b0;

            r_out     <= 4'd0;
            angle_out <= 4'd0;
            valid_out <= 1'b0;
        end else begin
            // =================================================================
            // Stufe 0: Quadranten-Korrektur (Bereichsreduktion auf ±90°)
            // =================================================================
            if (x_q9 < 15'sd0) begin
                x_0 <= -x_q9;           // [NEG] Zweierkomplement-Negierung
                y_0 <= -y_q9;           // [NEG] Zweierkomplement-Negierung
                z_0 <= 15'sd4096;       // [CONST] pi = 8 << 9 = 4096
            end else begin
                x_0 <= x_q9;
                y_0 <= y_q9;
                z_0 <= 15'sd0;
            end
            v_0 <= valid_in;

            // =================================================================
            // Stufe 1: Iteration i = 0 (alpha_0 = 1024, Shift = 0)
            // =================================================================
            if (y_0 >= 15'sd0) begin
                x_1 <= x_0 + (y_0 >>> 0);   // [ADD] [SHIFT]
                y_1 <= y_0 - (x_0 >>> 0);   // [SUB] [SHIFT]
                z_1 <= z_0 + 15'sd1024;     // [ADD] alpha_0
            end else begin
                x_1 <= x_0 - (y_0 >>> 0);   // [SUB] [SHIFT]
                y_1 <= y_0 + (x_0 >>> 0);   // [ADD] [SHIFT]
                z_1 <= z_0 - 15'sd1024;     // [SUB] alpha_0
            end
            v_1 <= v_0;

            // =================================================================
            // Stufe 2: Iteration i = 1 (alpha_1 = 605, Shift = 1)
            // =================================================================
            if (y_1 >= 15'sd0) begin
                x_2 <= x_1 + (y_1 >>> 1);   // [ADD] [SHIFT]
                y_2 <= y_1 - (x_1 >>> 1);   // [SUB] [SHIFT]
                z_2 <= z_1 + 15'sd605;      // [ADD] alpha_1
            end else begin
                x_2 <= x_1 - (y_1 >>> 1);   // [SUB] [SHIFT]
                y_2 <= y_1 + (x_1 >>> 1);   // [ADD] [SHIFT]
                z_2 <= z_1 - 15'sd605;      // [SUB] alpha_1
            end
            v_2 <= v_1;

            // =================================================================
            // Stufe 3: Iteration i = 2 (alpha_2 = 319, Shift = 2)
            // =================================================================
            if (y_2 >= 15'sd0) begin
                x_3 <= x_2 + (y_2 >>> 2);   // [ADD] [SHIFT]
                y_3 <= y_2 - (x_2 >>> 2);   // [SUB] [SHIFT]
                z_3 <= z_2 + 15'sd319;      // [ADD] alpha_2
            end else begin
                x_3 <= x_2 - (y_2 >>> 2);   // [SUB] [SHIFT]
                y_3 <= y_2 + (x_2 >>> 2);   // [ADD] [SHIFT]
                z_3 <= z_2 - 15'sd319;      // [SUB] alpha_2
            end
            v_3 <= v_2;

            // =================================================================
            // Stufe 4: Iteration i = 3 (alpha_3 = 162, Shift = 3)
            // =================================================================
            if (y_3 >= 15'sd0) begin
                x_4 <= x_3 + (y_3 >>> 3);   // [ADD] [SHIFT]
                y_4 <= y_3 - (x_3 >>> 3);   // [SUB] [SHIFT]
                z_4 <= z_3 + 15'sd162;      // [ADD] alpha_3
            end else begin
                x_4 <= x_3 - (y_3 >>> 3);   // [SUB] [SHIFT]
                y_4 <= y_3 + (x_3 >>> 3);   // [ADD] [SHIFT]
                z_4 <= z_3 - 15'sd162;      // [SUB] alpha_3
            end
            v_4 <= v_3;

            // =================================================================
            // Stufe 5: Iteration i = 4 (alpha_4 = 81, Shift = 4)
            // =================================================================
            if (y_4 >= 15'sd0) begin
                x_5 <= x_4 + (y_4 >>> 4);   // [ADD] [SHIFT]
                y_5 <= y_4 - (x_4 >>> 4);   // [SUB] [SHIFT]
                z_5 <= z_4 + 15'sd81;       // [ADD] alpha_4
            end else begin
                x_5 <= x_4 - (y_4 >>> 4);   // [SUB] [SHIFT]
                y_5 <= y_4 + (x_4 >>> 4);   // [ADD] [SHIFT]
                z_5 <= z_4 - 15'sd81;       // [SUB] alpha_4
            end
            v_5 <= v_4;

            // =================================================================
            // Stufe 6: Iteration i = 5 (alpha_5 = 41, Shift = 5)
            // =================================================================
            if (y_5 >= 15'sd0) begin
                x_6 <= x_5 + (y_5 >>> 5);   // [ADD] [SHIFT]
                y_6 <= y_5 - (x_5 >>> 5);   // [SUB] [SHIFT]
                z_6 <= z_5 + 15'sd41;       // [ADD] alpha_5
            end else begin
                x_6 <= x_5 - (y_5 >>> 5);   // [SUB] [SHIFT]
                y_6 <= y_5 + (x_5 >>> 5);   // [ADD] [SHIFT]
                z_6 <= z_5 - 15'sd41;       // [SUB] alpha_5
            end
            v_6 <= v_5;

            // =================================================================
            // Stufe 7: Iteration i = 6 (alpha_6 = 20, Shift = 6)
            // =================================================================
            if (y_6 >= 15'sd0) begin
                x_7 <= x_6 + (y_6 >>> 6);   // [ADD] [SHIFT]
                y_7 <= y_6 - (x_6 >>> 6);   // [SUB] [SHIFT]
                z_7 <= z_6 + 15'sd20;       // [ADD] alpha_6
            end else begin
                x_7 <= x_6 - (y_6 >>> 6);   // [SUB] [SHIFT]
                y_7 <= y_6 + (x_6 >>> 6);   // [ADD] [SHIFT]
                z_7 <= z_6 - 15'sd20;       // [SUB] alpha_6
            end
            v_7 <= v_6;

            // =================================================================
            // Stufe 8: Iteration i = 7 (alpha_7 = 10, Shift = 7)
            // =================================================================
            if (y_7 >= 15'sd0) begin
                x_8 <= x_7 + (y_7 >>> 7);   // [ADD] [SHIFT]
                y_8 <= y_7 - (x_7 >>> 7);   // [SUB] [SHIFT]
                z_8 <= z_7 + 15'sd10;       // [ADD] alpha_7
            end else begin
                x_8 <= x_7 - (y_7 >>> 7);   // [SUB] [SHIFT]
                y_8 <= y_7 + (x_7 >>> 7);   // [ADD] [SHIFT]
                z_8 <= z_7 - 15'sd10;       // [SUB] alpha_7
            end
            v_8 <= v_7;

            // =================================================================
            // Stufe 9: Iteration i = 8 (alpha_8 = 5, Shift = 8)
            // =================================================================
            if (y_8 >= 15'sd0) begin
                x_9 <= x_8 + (y_8 >>> 8);   // [ADD] [SHIFT]
                y_9 <= y_8 - (x_8 >>> 8);   // [SUB] [SHIFT]
                z_9 <= z_8 + 15'sd5;        // [ADD] alpha_8
            end else begin
                x_9 <= x_8 - (y_8 >>> 8);   // [SUB] [SHIFT]
                y_9 <= y_8 + (x_8 >>> 8);   // [ADD] [SHIFT]
                z_9 <= z_8 - 15'sd5;        // [SUB] alpha_8
            end
            v_9 <= v_8;

            // =================================================================
            // Stufe 10: Skalierungskorrektur mit K ≈ 155 / 256 (0b10011011)
            // =================================================================
            r_int_10 <= (x_9 >>> 1)         // [SHIFT] 2^-1
                      + (x_9 >>> 4)         // [ADD] [SHIFT] 2^-4
                      + (x_9 >>> 5)         // [ADD] [SHIFT] 2^-5
                      + (x_9 >>> 7)         // [ADD] [SHIFT] 2^-7
                      + (x_9 >>> 8);        // [ADD] [SHIFT] 2^-8
            z_10     <= z_9;
            v_10     <= v_9;

            // =================================================================
            // Stufe 11: Runden, Sättigung & Modulo 16 (Ausgangsregister)
            // =================================================================
            if (r_scaled > 15'sd15)
                r_out <= 4'd15;             // [SAT] Begrenzung auf uint4-Max
            else if (r_scaled < 15'sd0)
                r_out <= 4'd0;              // [SAT] Sicherheitsgrenze
            else
                r_out <= r_scaled[3:0];

            angle_out <= z_scaled[3:0];     // [MASK] Modulo 16 (& 0xF)
            valid_out <= v_10;
        end
    end

endmodule