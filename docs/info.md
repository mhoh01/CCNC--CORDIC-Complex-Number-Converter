<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Uses Cordic algorithm to convert complex number in 4 bit format (cartesic: int4, polar: uint4 for radius, uint4 for angle (value times 2 pi divided by 16)). A new input can be given all 15 cycles via setting valid_in 1 for one cycle. Output is ready if valid_out is high.

## How to test

Function will be tested against gold standard python model and a python implementation of the cordic algorithm. 
## External hardware

List external hardware used in your project (e.g. PMOD, LED display, etc), if any
