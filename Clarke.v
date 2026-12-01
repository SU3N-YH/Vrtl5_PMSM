`timescale 1ns / 1ps

// Amplitude-invariant five-phase Clarke transform for the fundamental plane.
// Phase order A, B, C, D, E corresponds to 0, 72, 144, 216, 288 degrees.
// Capture all five currents on cycle 1 and publish both axes on cycle 18.
module Clarke (
    input  wire               clk_180MHz,
    input  wire               rst_n,

    input  wire signed [34:0]  I_A_S35_Q25,
    input  wire signed [34:0]  I_B_S35_Q25,
    input  wire signed [34:0]  I_C_S35_Q25,
    input  wire signed [34:0]  I_D_S35_Q25,
    input  wire signed [34:0]  I_E_S35_Q25,

    output reg  signed [17:0]  I_alpha_S18_Q9,
    output reg  signed [17:0]  I_beta_S18_Q9
);
    // Q17 coefficients for (2/5)*cos(phi) and (2/5)*sin(phi).
    // Alpha's A coefficient is adjusted by one LSB so the row sums to zero.
    localparam signed [17:0] ALPHA_A_Q17  =  18'sd52430;
    localparam signed [17:0] ALPHA_BE_Q17 =  18'sd16201;
    localparam signed [17:0] ALPHA_CD_Q17 = -18'sd42416;
    localparam signed [17:0] BETA_B_Q17   =  18'sd49863;
    localparam signed [17:0] BETA_C_Q17   =  18'sd30817;

    // The upper 18 bits of each S35Q25 input are its signed S18Q8 value.
    reg signed [17:0] frame_A_S18_Q8;
    reg signed [17:0] frame_B_S18_Q8;
    reg signed [17:0] frame_C_S18_Q8;
    reg signed [17:0] frame_D_S18_Q8;
    reg signed [17:0] frame_E_S18_Q8;

    reg [4:0] cycle;
    reg signed [17:0] mul_current;
    reg signed [17:0] mul_coeff;
    wire signed [35:0] product_S36_Q25;
    wire signed [37:0] extended_product_S38_Q25 =
        {{2{product_S36_Q25[35]}}, product_S36_Q25};
    reg signed [37:0] alpha_sum_S38_Q25;
    reg signed [37:0] beta_sum_S38_Q25;

    MTPL_18x18 u_clarke_mul (
        .clk(clk_180MHz),
        .a(mul_current),
        .b(mul_coeff),
        .p(product_S36_Q25)
    );

    // An operand pair is launched on cycle N, passes through the two
    // IP stages on N+1 and N+2, and is accumulated on N+3.
    always @(posedge clk_180MHz or negedge rst_n) begin
        if (!rst_n) begin
            frame_A_S18_Q8 <= 18'sd0;
            frame_B_S18_Q8 <= 18'sd0;
            frame_C_S18_Q8 <= 18'sd0;
            frame_D_S18_Q8 <= 18'sd0;
            frame_E_S18_Q8 <= 18'sd0;
            mul_current <= 18'sd0;
            mul_coeff <= 18'sd0;
        end else begin
            case (cycle)
                5'd1: begin
                    frame_A_S18_Q8 <= I_A_S35_Q25[34:17];
                    frame_B_S18_Q8 <= I_B_S35_Q25[34:17];
                    frame_C_S18_Q8 <= I_C_S35_Q25[34:17];
                    frame_D_S18_Q8 <= I_D_S35_Q25[34:17];
                    frame_E_S18_Q8 <= I_E_S35_Q25[34:17];
                end
                5'd2: begin
                    mul_current <= frame_A_S18_Q8;
                    mul_coeff   <= ALPHA_A_Q17;
                end
                5'd3: begin
                    mul_current <= frame_B_S18_Q8;
                    mul_coeff   <= ALPHA_BE_Q17;
                end
                5'd4: begin
                    mul_current <= frame_C_S18_Q8;
                    mul_coeff   <= ALPHA_CD_Q17;
                end
                5'd5: begin
                    mul_current <= frame_D_S18_Q8;
                    mul_coeff   <= ALPHA_CD_Q17;
                end
                5'd6: begin
                    mul_current <= frame_E_S18_Q8;
                    mul_coeff   <= ALPHA_BE_Q17;
                end
                5'd7: begin
                    mul_current <= frame_B_S18_Q8;
                    mul_coeff   <= BETA_B_Q17;
                end
                5'd8: begin
                    mul_current <= frame_C_S18_Q8;
                    mul_coeff   <= BETA_C_Q17;
                end
                5'd9: begin
                    mul_current <= frame_D_S18_Q8;
                    mul_coeff   <= -BETA_C_Q17;
                end
                5'd10: begin
                    mul_current <= frame_E_S18_Q8;
                    mul_coeff   <= -BETA_B_Q17;
                end
                default: begin end
            endcase
        end
    end

    function automatic signed [17:0] sat_acc_q9;
        input signed [37:0] value;
        reg signed [37:0] shifted;
        begin
            shifted = value >>> 16;
            if (shifted > 38'sd131071)
                sat_acc_q9 = 18'sh1ffff;
            else if (shifted < -38'sd131072)
                sat_acc_q9 = 18'sh20000;
            else
                sat_acc_q9 = shifted[17:0];
        end
    endfunction

    always @(posedge clk_180MHz or negedge rst_n) begin
        if (!rst_n) begin
            cycle <= 5'd1;
            alpha_sum_S38_Q25 <= 38'sd0;
            beta_sum_S38_Q25  <= 38'sd0;
            I_alpha_S18_Q9 <= 18'sd0;
            I_beta_S18_Q9  <= 18'sd0;
        end else begin
            cycle <= (cycle == 5'd18) ? 5'd1 : cycle + 5'd1;

            case (cycle)
                5'd1: begin
                    alpha_sum_S38_Q25 <= 38'sd0;
                    beta_sum_S38_Q25  <= 38'sd0;
                end
                5'd5, 5'd6, 5'd7, 5'd8, 5'd9:
                    alpha_sum_S38_Q25 <= alpha_sum_S38_Q25 + extended_product_S38_Q25;
                5'd10, 5'd11, 5'd12, 5'd13:
                    beta_sum_S38_Q25 <= beta_sum_S38_Q25 + extended_product_S38_Q25;
                5'd18: begin
                    I_alpha_S18_Q9 <= sat_acc_q9(alpha_sum_S38_Q25);
                    I_beta_S18_Q9  <= sat_acc_q9(beta_sum_S38_Q25);
                end
                default: begin end
            endcase
        end
    end
endmodule
