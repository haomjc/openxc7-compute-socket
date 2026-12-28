`timescale 1ps/1ps

module clk_wiz
 (
  input wire         clk_in1,
  output wire        clk_out1,
  output wire        clk_out2,
  output wire        clk_out3,
  output wire        clk_out4,
  input wire         reset,
  output wire        locked
 );
  wire        clk_out1_clk_wiz_0;
  wire        clk_out2_clk_wiz_0;
  wire        clk_out3_clk_wiz_0;
  wire        clk_out4_clk_wiz_0;
  wire        clkfbout;

  PLLE2_ADV
  #(.BANDWIDTH            ("OPTIMIZED"),
    .COMPENSATION         ("INTERNAL"),
    .STARTUP_WAIT         ("FALSE"),
    .DIVCLK_DIVIDE        (1),
    .CLKFBOUT_MULT        (32),     // 50 MHz * 32 = 1600 MHz VCO (XC7K480T-2 FVCO_MAX)
    .CLKFBOUT_PHASE       (0.000),
    .CLKOUT0_DIVIDE       (12),     // 1600 / 12 = 133.333 MHz controller_clk
    .CLKOUT0_PHASE        (33.750), // +703.1 ps (9 VCO taps): +135 deg of ddr3_clk, exact midpoint of CMD(0..45) & DQ(22.5..67.5) windows
    .CLKOUT0_DUTY_CYCLE   (0.500),
    .CLKOUT1_DIVIDE       (3),      // 1600 / 3 = 533.333 MHz (DDR3-1066, DS182 HR-Bank Max), 0 deg
    .CLKOUT1_PHASE        (0.000),
    .CLKOUT1_DUTY_CYCLE   (0.500),
    .CLKOUT2_DIVIDE       (8),      // 1600 / 8 = 200.000 MHz IDELAYCTRL ref_clk
    .CLKOUT2_PHASE        (0.000),
    .CLKOUT2_DUTY_CYCLE   (0.500),
    .CLKOUT3_DIVIDE       (3),      // 1600 / 3 = 533.333 MHz (DDR3-1066), 90 deg (+468.8 ps)
    .CLKOUT3_PHASE        (90.000),
    .CLKOUT3_DUTY_CYCLE   (0.500),
    .CLKIN1_PERIOD        (20.000)
  )
  plle2_adv_inst
   (
    .CLKFBOUT            (clkfbout),
    .CLKOUT0             (clk_out1_clk_wiz_0),
    .CLKOUT1             (clk_out2_clk_wiz_0),
    .CLKOUT2             (clk_out3_clk_wiz_0),
    .CLKOUT3             (clk_out4_clk_wiz_0),
    .CLKFBIN             (clkfbout),
    .CLKIN1              (clk_in1),
    .LOCKED              (locked),
    .RST                 (reset)
  );
  BUFG clkout1_buf (.O (clk_out1), .I (clk_out1_clk_wiz_0));
  BUFG clkout2_buf (.O (clk_out2), .I (clk_out2_clk_wiz_0));
  BUFG clkout3_buf (.O (clk_out3), .I (clk_out3_clk_wiz_0));
  BUFG clkout4_buf (.O (clk_out4), .I (clk_out4_clk_wiz_0));
endmodule
