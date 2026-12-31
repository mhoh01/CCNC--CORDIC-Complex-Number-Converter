`default_nettype none

// =============================================================================
// LUT-basierte 4-Bit Polar-Konvertierung (Drop-in Ersatz für ccnc_4bit)
//   Ersetzt den iterativen CORDIC + Skalierung durch eine Oktanten-gefaltete
//   45-Einträge-LUT (maj = max(|x|,|y|), min = min(|x|,|y|)) mit exakt
//   gleichen Ausgaben und gleichem Timing wie die CORDIC-Referenz.
//
// Ein-/Ausgänge:
//   valid_i  : 1-Bit, Start-Puls (wird bei ready_o == 1 übernommen; während der
//              Berechnung werden weitere Eingänge ignoriert)
//   x_i, y_i : 4-Bit Zweierkomplement (signed [-8 .. 7])
//   ready_o  : 1-Bit, High (1), wenn das Modul ein neues Sample annehmen kann
//   valid_o  : 1-Bit, 1-Takt-Puls, sobald r_o/angle_o gültig sind
//   r_o      : 4-Bit unsigned [0 .. 11]
//   angle_o  : 4-Bit unsigned [0 .. 15] (2*pi = 16; für (0,0) fest 0)
//
// Timing:
//   Latenz    : 14 Taktzyklen (cnt_q = 0 .. 13)
//   Durchsatz : 1 Sample / 15 Takte
//   Reset     : synchron, active-low (rst_ni)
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
    localparam logic [3:0] LAST_CNT = 4'd13; // 14 Takte busy (0 .. 13)

    // Register
    logic       busy_q,      busy_d;
    logic [3:0] cnt_q,       cnt_d;
    logic       ready_q,     ready_d;
    logic       valid_q,     valid_d;
    logic [3:0] r_q,         r_d;
    logic [3:0] angle_q,     angle_d;
    logic [3:0] r_buf_q,     r_buf_d;
    logic [3:0] angle_buf_q, angle_buf_d;

    // Kombinatorische LUT-Signale
    logic [3:0] abs_x, abs_y;
    logic [3:0] maj, min;
    logic [3:0] r_lut;
    logic [2:0] ang_oct;     // Oktanten-Winkel [0 .. 2]
    logic [3:0] ang_q1;      // 1.-Quadranten-Winkel [0 .. 4]
    logic [3:0] ang_lut;     // Vollkreis-Winkel [0 .. 15]

    // Betrag (unsigned 0..8; funktioniert auch für -8 = 4'b1000) & Oktanten-Faltung
    always_comb begin
        abs_x = x_i[3] ? (4'd0 - {x_i}) : {x_i};
        abs_y = y_i[3] ? (4'd0 - {y_i}) : {y_i};

        if (abs_x >= abs_y) begin
            maj = abs_x;
            min = abs_y;
        end else begin
            maj = abs_y;
            min = abs_x;
        end
    end

    // Oktanten-Lookup-Tabelle (45 Einträge für 0 <= min <= maj <= 8)
    always_comb begin
        r_lut   = 4'd0;
        ang_oct = 3'd0;

        case ({maj, min})
            // maj = 0
            {4'd0, 4'd0}: begin r_lut = 4'd0;  ang_oct = 3'd0; end

            // maj = 1
            {4'd1, 4'd0}: begin r_lut = 4'd1;  ang_oct = 3'd0; end
            {4'd1, 4'd1}: begin r_lut = 4'd1;  ang_oct = 3'd2; end

            // maj = 2
            {4'd2, 4'd0}: begin r_lut = 4'd2;  ang_oct = 3'd0; end
            {4'd2, 4'd1}: begin r_lut = 4'd2;  ang_oct = 3'd1; end
            {4'd2, 4'd2}: begin r_lut = 4'd3;  ang_oct = 3'd2; end

            // maj = 3
            {4'd3, 4'd0}: begin r_lut = 4'd3;  ang_oct = 3'd0; end
            {4'd3, 4'd1}: begin r_lut = 4'd3;  ang_oct = 3'd1; end
            {4'd3, 4'd2}: begin r_lut = 4'd4;  ang_oct = 3'd1; end
            {4'd3, 4'd3}: begin r_lut = 4'd4;  ang_oct = 3'd2; end

            // maj = 4
            {4'd4, 4'd0}: begin r_lut = 4'd4;  ang_oct = 3'd0; end
            {4'd4, 4'd1}: begin r_lut = 4'd4;  ang_oct = 3'd1; end
            {4'd4, 4'd2}: begin r_lut = 4'd4;  ang_oct = 3'd1; end
            {4'd4, 4'd3}: begin r_lut = 4'd5;  ang_oct = 3'd2; end
            {4'd4, 4'd4}: begin r_lut = 4'd6;  ang_oct = 3'd2; end

            // maj = 5
            {4'd5, 4'd0}: begin r_lut = 4'd5;  ang_oct = 3'd0; end
            {4'd5, 4'd1}: begin r_lut = 4'd5;  ang_oct = 3'd1; end
            {4'd5, 4'd2}: begin r_lut = 4'd5;  ang_oct = 3'd1; end
            {4'd5, 4'd3}: begin r_lut = 4'd6;  ang_oct = 3'd1; end
            {4'd5, 4'd4}: begin r_lut = 4'd6;  ang_oct = 3'd2; end
            {4'd5, 4'd5}: begin r_lut = 4'd7;  ang_oct = 3'd2; end

            // maj = 6
            {4'd6, 4'd0}: begin r_lut = 4'd6;  ang_oct = 3'd0; end
            {4'd6, 4'd1}: begin r_lut = 4'd6;  ang_oct = 3'd0; end
            {4'd6, 4'd2}: begin r_lut = 4'd6;  ang_oct = 3'd1; end
            {4'd6, 4'd3}: begin r_lut = 4'd7;  ang_oct = 3'd1; end
            {4'd6, 4'd4}: begin r_lut = 4'd7;  ang_oct = 3'd1; end
            {4'd6, 4'd5}: begin r_lut = 4'd8;  ang_oct = 3'd2; end
            {4'd6, 4'd6}: begin r_lut = 4'd8;  ang_oct = 3'd2; end

            // maj = 7
            {4'd7, 4'd0}: begin r_lut = 4'd7;  ang_oct = 3'd0; end
            {4'd7, 4'd1}: begin r_lut = 4'd7;  ang_oct = 3'd0; end
            {4'd7, 4'd2}: begin r_lut = 4'd7;  ang_oct = 3'd1; end
            {4'd7, 4'd3}: begin r_lut = 4'd8;  ang_oct = 3'd1; end
            {4'd7, 4'd4}: begin r_lut = 4'd8;  ang_oct = 3'd1; end
            {4'd7, 4'd5}: begin r_lut = 4'd9;  ang_oct = 3'd2; end
            {4'd7, 4'd6}: begin r_lut = 4'd9;  ang_oct = 3'd2; end
            {4'd7, 4'd7}: begin r_lut = 4'd10; ang_oct = 3'd2; end

            // maj = 8
            {4'd8, 4'd0}: begin r_lut = 4'd8;  ang_oct = 3'd0; end
            {4'd8, 4'd1}: begin r_lut = 4'd8;  ang_oct = 3'd0; end
            {4'd8, 4'd2}: begin r_lut = 4'd8;  ang_oct = 3'd1; end
            {4'd8, 4'd3}: begin r_lut = 4'd9;  ang_oct = 3'd1; end
            {4'd8, 4'd4}: begin r_lut = 4'd9;  ang_oct = 3'd1; end
            {4'd8, 4'd5}: begin r_lut = 4'd9;  ang_oct = 3'd1; end
            {4'd8, 4'd6}: begin r_lut = 4'd10; ang_oct = 3'd2; end
            {4'd8, 4'd7}: begin r_lut = 4'd11; ang_oct = 3'd2; end
            {4'd8, 4'd8}: begin r_lut = 4'd11; ang_oct = 3'd2; end

            default:      begin r_lut = 4'd0;  ang_oct = 3'd0; end
        endcase
    end

    // Winkel zurück auf den Vollkreis abbilden (Q1..Q4, mod 16)
    always_comb begin
        if (abs_x >= abs_y) begin
            ang_q1 = {1'b0, ang_oct};
        end else begin
            ang_q1 = 4'd4 - {1'b0, ang_oct};
        end

        case ({x_i[3], y_i[3]})
            2'b00:   ang_lut = ang_q1;           // Q1 (+x, +y), inkl. (0,0) -> 0
            2'b10:   ang_lut = 4'd8 - ang_q1;    // Q2 (-x, +y), inkl. -x-Achse -> 8
            2'b11:   ang_lut = 4'd8 + ang_q1;    // Q3 (-x, -y)
            2'b01:   ang_lut = 4'd0 - ang_q1;    // Q4 (+x, -y), mod 16 (0 bleibt 0)
            default: ang_lut = 4'd0;
        endcase
    end

    // Timing- & Handshake-Logik (14 Takte Latenz, 1 Sample / 15 Takte)
    always_comb begin
        busy_d      = busy_q;
        cnt_d       = cnt_q;
        r_buf_d     = r_buf_q;
        angle_buf_d = angle_buf_q;
        r_d         = r_q;
        angle_d     = angle_q;
        ready_d     = 1'b0;
        valid_d     = 1'b0;

        if (!busy_q) begin
            // Entspricht Ready und Output des Originals
            if (valid_i == 1'b1) begin
                busy_d      = 1'b1;
                cnt_d       = 4'd0;
                r_buf_d     = r_lut;
                angle_buf_d = ang_lut;
            end else begin
                ready_d     = 1'b1;
            end
        end else begin
            if (cnt_q == LAST_CNT) begin
                busy_d  = 1'b0;
                cnt_d   = 4'd0;
                r_d     = r_buf_q;
                angle_d = angle_buf_q;
                ready_d = 1'b1;
                valid_d = 1'b1;
            end else begin
                cnt_d   = cnt_q + 4'd1;
            end
        end
    end

    // Zustands- und Ausgangsregister
    always_ff @(posedge clk_ci) begin
        if (rst_ni == 1'b0) begin
            busy_q      <= 1'b0;
            cnt_q       <= 4'd0;
            r_buf_q     <= 4'd0;
            angle_buf_q <= 4'd0;
            r_q         <= 4'd0;
            angle_q     <= 4'd0;
            ready_q     <= 1'b1;
            valid_q     <= 1'b0;
        end else begin
            busy_q      <= busy_d;
            cnt_q       <= cnt_d;
            r_buf_q     <= r_buf_d;
            angle_buf_q <= angle_buf_d;
            r_q         <= r_d;
            angle_q     <= angle_d;
            ready_q     <= ready_d;
            valid_q     <= valid_d;
        end
    end

    assign r_o     = r_q;
    assign angle_o = angle_q;
    assign ready_o = ready_q;
    assign valid_o = valid_q;

endmodule