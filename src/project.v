/*
- Copyright (c) 2024 Your Name
- SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_ccnc (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // Interconnect wires for submodule outputs (must be wire, not reg)
  wire [3:0] r_out;
  wire [3:0] angle_out;
  wire       valid_out;
  wire       ready;

  // Iterative 4-bit CORDIC (15-cycle latency, 1 sample / 15 clocks)
  ccnc_4bit ccnc_4bit_inst (
      .clk       (clk),
      .rst_n     (rst_n),
      .valid_in  (uio_in[0]),            // uio[0]: valid_in (input)
      .x_in      ($signed(ui_in[3:0])),  // ui[3:0]: x_in (signed int4)
      .y_in      ($signed(ui_in[7:4])),  // ui[7:4]: y_in (signed int4)
      .ready     (ready),                // uio[2]: ready (output)
      .valid_out (valid_out),            // uio[1]: valid_out (output)
      .r_out     (r_out),
      .angle_out (angle_out)
  );

  // Dedicated outputs: [3:0] = r, [7:4] = angle
  assign uo_out  = {angle_out, r_out};

  // Bidirectional IOs: uio[2] = ready (out), uio[1] = valid_out (out), uio[0] = valid_in (in)
  assign uio_oe  = 8'b0000_0110;
  assign uio_out = {5'b00000, ready, valid_out, 1'b0};

  // List all unused inputs to prevent linter/synthesis warnings
  wire _unused = &{ena, uio_in[7:1], 1'b0};

endmodule