/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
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
  reg [7:0] x_o;
  reg [7:0] y_o;
  reg ready;
  assign uio_oe = 8'b0100000;
  assign uio_out[1] = ready ? 1'b1 : 1'b0; 
  input_ccnc input_ccnc_inst (
      .clk          (clk),
      .rst_n        (rst_n),
      .in           (ui_in),
      .active_input (uio_in[0]), // Use the first bit of uio_in as active_input for simplicity
      .x_o          (x_o),
      .y_o          (y_o),
      .ready        (ready) // Not used in this top-level module
  );
  // All output pins must be assigned. If not used, assign to 0.
  assign uo_out  = x_o ^ y_o;  // Example: ou_out is the sum of ui_in and uio_in

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, 1'b0};

endmodule
