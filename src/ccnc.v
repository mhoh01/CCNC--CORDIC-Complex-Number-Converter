`default_nettype none

// =============================================================================
// Einzelne gepipelinete CORDIC-Iterationsstufe (Vectoring-Modus)
// Führt genau eine Drehung um alpha_i = arctan(2^-SHIFT) aus.
// =============================================================================
module cordic_stage #(
    parameter integer       SHIFT = 0,
    parameter signed [14:0] ALPHA = 15'sd0
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               valid_in,
    input  wire signed [14:0] x_in,
    input  wire signed [14:0] y_in,
    input  wire signed [14:0] z_in,
    output reg                valid_out,
    output reg  signed [14:0] x_out,
    output reg  signed [14:0] y_out,
    output reg  signed [14:0] z_out
);

    wire signed [14:0] x_shift = x_in >>> SHIFT;  // [SHIFT] arithmetischer Rechts-Shift
    wire signed [14:0] y_shift = y_in >>> SHIFT;  // [SHIFT] arithmetischer Rechts-Shift

    always @(posedge clk) begin
        if (!rst_n) begin
            x_out     <= 15'sd0;
            y_out     <= 15'sd0;
            z_out     <= 15'sd0;
            valid_out <= 1'b0;
        end else begin
            if (y_in >= 15'sd0) begin
                x_out <= x_in + y_shift;          // [ADD]
                y_out <= y_in - x_shift;          // [SUB]
                z_out <= z_in + ALPHA;            // [ADD] alpha_i
            end else begin
                x_out <= x_in - y_shift;          // [SUB]
                y_out <= y_in + x_shift;          // [ADD]
                z_out <= z_in - ALPHA;            // [SUB] alpha_i
            end
            valid_out <= valid_in;
        end
    end

endmodule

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
    // Kombinatorische Vorstufen (Vorzeichenerweiterung & Skalierung auf Q9)
    // -------------------------------------------------------------------------
    // Vor Negierung (-8!) unbedingt auf 15 Bit sign-extenden
    wire signed [14:0] x_ext = $signed({{11{x_in[3]}}, x_in});
    wire signed [14:0] y_ext = $signed({{11{y_in[3]}}, y_in});

    wire signed [14:0] x_q9  = x_ext <<< 9;          // [SHIFT] * 512 (Q9)
    wire signed [14:0] y_q9  = y_ext <<< 9;          // [SHIFT] * 512 (Q9)

    // -------------------------------------------------------------------------
    // Pipeline-Signale (benannt für direkte Sichtbarkeit in der Waveform)
    // -------------------------------------------------------------------------
    // Stufe 0: Input-Skalierung + Quadranten-Korrektur
    reg signed [14:0] x_0, y_0, z_0;
    reg               v_0;

    // Stufen 1 .. 9: Ausgänge der CORDIC-Iterationsmodule (i = 0 .. 8)
    wire signed [14:0] x_1, y_1, z_1; wire v_1;
    wire signed [14:0] x_2, y_2, z_2; wire v_2;
    wire signed [14:0] x_3, y_3, z_3; wire v_3;
    wire signed [14:0] x_4, y_4, z_4; wire v_4;
    wire signed [14:0] x_5, y_5, z_5; wire v_5;
    wire signed [14:0] x_6, y_6, z_6; wire v_6;
    wire signed [14:0] x_7, y_7, z_7; wire v_7;
    wire signed [14:0] x_8, y_8, z_8; wire v_8;
    wire signed [14:0] x_9, y_9, z_9; wire v_9;

    // Stufe 10: Verstärkungskorrektur (K ≈ 155 / 256)
    reg signed [14:0] r_int_10, z_10;
    reg               v_10;

    // Kombinatorisches Runden und Rückskalieren vor Stufe 11
    wire signed [14:0] r_rounded = r_int_10 + 15'sd256; // [ADD]   + 0.5 in Q9
    wire signed [14:0] r_scaled  = r_rounded >>> 9;     // [SHIFT] / 512
    wire signed [14:0] z_rounded = z_10     + 15'sd256; // [ADD]   + 0.5 in Q9
    wire signed [14:0] z_scaled  = z_rounded >>> 9;     // [SHIFT] / 512

    // Bewusst ungenutzte Signale abfangen (verhindert Verilator UNUSEDSIGNAL)
    wire _unused = &{y_9, z_scaled[14:4], 1'b0};

    // -------------------------------------------------------------------------
    // Stufen 1 .. 9: CORDIC-Iterationen (i = 0 .. 8)
    // -------------------------------------------------------------------------
    cordic_stage #(.SHIFT(0), .ALPHA(15'sd1024)) stage_1 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_0), .x_in(x_0), .y_in(y_0), .z_in(z_0),
        .valid_out(v_1), .x_out(x_1), .y_out(y_1), .z_out(z_1)
    );
    cordic_stage #(.SHIFT(1), .ALPHA(15'sd605)) stage_2 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_1), .x_in(x_1), .y_in(y_1), .z_in(z_1),
        .valid_out(v_2), .x_out(x_2), .y_out(y_2), .z_out(z_2)
    );
    cordic_stage #(.SHIFT(2), .ALPHA(15'sd319)) stage_3 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_2), .x_in(x_2), .y_in(y_2), .z_in(z_2),
        .valid_out(v_3), .x_out(x_3), .y_out(y_3), .z_out(z_3)
    );
    cordic_stage #(.SHIFT(3), .ALPHA(15'sd162)) stage_4 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_3), .x_in(x_3), .y_in(y_3), .z_in(z_3),
        .valid_out(v_4), .x_out(x_4), .y_out(y_4), .z_out(z_4)
    );
    cordic_stage #(.SHIFT(4), .ALPHA(15'sd81)) stage_5 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_4), .x_in(x_4), .y_in(y_4), .z_in(z_4),
        .valid_out(v_5), .x_out(x_5), .y_out(y_5), .z_out(z_5)
    );
    cordic_stage #(.SHIFT(5), .ALPHA(15'sd41)) stage_6 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_5), .x_in(x_5), .y_in(y_5), .z_in(z_5),
        .valid_out(v_6), .x_out(x_6), .y_out(y_6), .z_out(z_6)
    );
    cordic_stage #(.SHIFT(6), .ALPHA(15'sd20)) stage_7 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_6), .x_in(x_6), .y_in(y_6), .z_in(z_6),
        .valid_out(v_7), .x_out(x_7), .y_out(y_7), .z_out(z_7)
    );
    cordic_stage #(.SHIFT(7), .ALPHA(15'sd10)) stage_8 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_7), .x_in(x_7), .y_in(y_7), .z_in(z_7),
        .valid_out(v_8), .x_out(x_8), .y_out(y_8), .z_out(z_8)
    );
    cordic_stage #(.SHIFT(8), .ALPHA(15'sd5)) stage_9 (
        .clk(clk), .rst_n(rst_n), .valid_in(v_8), .x_in(x_8), .y_in(y_8), .z_in(z_8),
        .valid_out(v_9), .x_out(x_9), .y_out(y_9), .z_out(z_9)
    );

    // -------------------------------------------------------------------------
    // Getaktete Pipeline-Logik (Stufen 0, 10 und 11)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            x_0       <= 15'sd0;
            y_0       <= 15'sd0;
            z_0       <= 15'sd0;
            v_0       <= 1'b0;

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