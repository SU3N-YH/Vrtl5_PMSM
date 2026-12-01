`timescale 1ns / 1ps

// Fundamental torque for an amplitude-invariant five-phase Clarke transform:
// T = (5/2) * p * iq * (flux + (Ld - Lq) * id).
module Torque (
    input  wire                clk_180MHz,
    input  wire                rst_n,
    input  wire                dq_valid,
    input  wire signed [17:0]  I_d_S18_Q9,
    input  wire signed [17:0]  I_q_S18_Q9,
    input  wire signed [15:0]  Ld_dash_Lq_S16_Q12, // mH
    input  wire signed [15:0]  flux_S16_Q15,      // Full PM flux linkage in Wb
    input  wire signed [15:0]  p_n_S16_Q0,        // Pole pairs
    output reg  signed [34:0]  Torque_Out_S35_Q17 // N*m
);
    reg [3:0] step;
    reg signed [17:0] iq_q9, pm_flux_q15, pole_pairs;
    reg signed [17:0] reluctance_flux_q15;
    reg signed [34:0] iq_flux_q24;
    reg signed [35:0] low_product;
    reg signed [42:0] torque_base_q24;

    reg signed [17:0] mul_a, mul_b;
    wire signed [35:0] mul_product;

    // Retain the 43 bits needed for the 35-bit output after the final shift.
    wire signed [42:0] high_product = {mul_product[25:0], 17'd0};
    wire signed [42:0] torque_times_five_q24 =
        (torque_base_q24 <<< 2) + torque_base_q24;

    MTPL_18x18 u_mul_torque (
        .clk(clk_180MHz),
        .a(mul_a),
        .b(mul_b),
        .p(mul_product)
    );

    // Launch on N and capture on N+3 with the two-stage multiplier IP.
    // Each Park pulse starts a new frame. Publish 13 clocks after capture.
    always @(posedge clk_180MHz or negedge rst_n) begin
        if (!rst_n) begin
            step <= 4'd0;
            iq_q9 <= 18'sd0;
            pm_flux_q15 <= 18'sd0;
            pole_pairs <= 18'sd0;
            reluctance_flux_q15 <= 18'sd0;
            iq_flux_q24 <= 35'sd0;
            low_product <= 36'sd0;
            torque_base_q24 <= 43'sd0;
            mul_a <= 18'sd0;
            mul_b <= 18'sd0;
            Torque_Out_S35_Q17 <= 35'sd0;
        end else begin
            if (step != 4'd0)
                step <= step + 1'b1;

            case (step)
                4'd0: if (dq_valid) begin
                    iq_q9 <= I_q_S18_Q9;
                    pm_flux_q15 <= {{2{flux_S16_Q15[15]}}, flux_S16_Q15};
                    pole_pairs <= {{2{p_n_S16_Q0[15]}}, p_n_S16_Q0};
                    mul_a <= I_d_S18_Q9;
                    mul_b <= {{2{Ld_dash_Lq_S16_Q12[15]}}, Ld_dash_Lq_S16_Q12};
                    step <= 4'd1;
                end
                // Q21 to Q15 plus the existing mH-to-H approximation (1/1024).
                4'd3: reluctance_flux_q15 <= mul_product[33:16];
                4'd4: begin
                    mul_a <= iq_q9;
                    mul_b <= pm_flux_q15 + reluctance_flux_q15;
                end
                // The flux sum is within +/-3 Wb, so iq * flux fits in S35Q24.
                4'd7: iq_flux_q24 <= mul_product[34:0];
                // Multiply both parts by p to retain the full precision of iq * flux.
                4'd8: begin
                    mul_a <= {1'b0, iq_flux_q24[16:0]};
                    mul_b <= pole_pairs;
                end
                4'd9: mul_a <= iq_flux_q24[34:17];
                4'd11: low_product <= mul_product;
                4'd12: torque_base_q24 <= high_product + low_product;
                4'd13: begin
                    // Shift by 1 for the phase factor and by 7 for Q24 to Q17.
                    Torque_Out_S35_Q17 <= torque_times_five_q24[42:8];
                    step <= 4'd0;
                end
                default: begin end
            endcase
        end
    end
endmodule
