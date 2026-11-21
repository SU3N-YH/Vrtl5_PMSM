`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date:    10:27:09 11/21/2026 
// Design Name: 
// Module Name:    clk_Init 
// Project Name: 
// Target Devices: 
// Tool versions: 
// Description: 
//
// Dependencies: 
//
// Revision: 
// Revision 0.01 - File Created
// Additional Comments: 
//
//////////////////////////////////////////////////////////////////////////////////
module clk_Init(
    input clkin,
    //input rst_n,
    output clk10MHz,
	 output clk50MHz,
	 output clk180MHz
    );


  InitCLK CLOCK
   (// Clock in ports
    .CLK_IN(clkin),      // IN
    // Clock out ports
    .CLK_OUT1(clk10MHz), 
    .CLK_OUT2(clk50MHz),  
	 .CLK_OUT3(clk180MHz)
	 );

endmodule