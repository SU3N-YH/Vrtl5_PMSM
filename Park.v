`timescale 1ns / 1ps

// d = alpha*cos(theta) + beta*sin(theta)
// q = beta*cos(theta) - alpha*sin(theta)
// Connect trig_valid, sin_theta_q17 and cos_theta_q17 to CORDIC_TDM's
// batch_valid, sin_a_q17 and cos_theta_q17 on the same clock.
// While idle, sample the currents and coefficients on a rising clk edge
// with trig_valid high. Both outputs update nine clocks later with a
// one-clock dq_valid pulse. CORDIC_TDM supplies a batch every 18 clocks.
module Park (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               trig_valid,
    input  wire signed [17:0] I_alpha_S18_Q9,
    input  wire signed [17:0] I_beta_S18_Q9,
    input  wire signed [17:0] sin_theta_q17,
    input  wire signed [17:0] cos_theta_q17,
    output reg  signed [17:0] I_d_S18_Q9,
    output reg  signed [17:0] I_q_S18_Q9,
    output reg                dq_valid
);
    reg [3:0] step;
    reg signed [17:0] alpha_q9, beta_q9;
    reg signed [17:0] sin_q17, cos_q17;
    reg signed [17:0] mul_current, mul_coeff;
    wire signed [35:0] mul_product_q26;

    MTPL_18x18 u_park_mul (
        .clk(clk),
        .a(mul_current),
        .b(mul_coeff),
        .p(mul_product_q26)
    );

    reg signed [35:0] product1_q26, product2_q26;
    wire signed [36:0] first_term_q26 = {product1_q26[35], product1_q26};
    wire signed [36:0] second_term_q26 = {product2_q26[35], product2_q26};
    reg signed [36:0] d_sum_q26, q_sum_q26;

    function automatic signed [17:0] to_s18_q9;
        input signed [36:0] value_q26;
        reg signed [36:0] value_q9;
        begin
            value_q9 = value_q26 >>> 17;
            if (value_q9 > 37'sd131071)
                to_s18_q9 = 18'sh1ffff;
            else if (value_q9 < -37'sd131072)
                to_s18_q9 = 18'sh20000;
            else
                to_s18_q9 = value_q9[17:0];
        end
    endfunction

    // A term launched on step N passes through the two IP stages on
    // N+1 and N+2 and is captured on N+3. Combine full Q26 products before
    // truncating and saturating to S18Q9.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step               <= 4'd0;
            alpha_q9           <= 18'sd0;
            beta_q9            <= 18'sd0;
            sin_q17            <= 18'sd0;
            cos_q17            <= 18'sd0;
            mul_current        <= 18'sd0;
            mul_coeff          <= 18'sd0;
            product1_q26  <= 36'sd0;
            product2_q26 <= 36'sd0;
            d_sum_q26          <= 37'sd0;
            q_sum_q26          <= 37'sd0;
            I_d_S18_Q9         <= 18'sd0;
            I_q_S18_Q9         <= 18'sd0;
            dq_valid           <= 1'b0;
        end else begin
            dq_valid <= 1'b0;
            if (step != 4'd0)
                step <= step + 1'b1;

            case (step)
                4'd0: if (trig_valid) begin
                    alpha_q9 <= I_alpha_S18_Q9;
                    beta_q9  <= I_beta_S18_Q9;
                    sin_q17  <= sin_theta_q17;
                    cos_q17  <= cos_theta_q17;
                    step     <= 4'd1;
                end
                4'd1: begin
                    mul_current <= alpha_q9;
                    mul_coeff   <= cos_q17;
                end
                4'd2: begin
                    mul_current <= beta_q9;
                    mul_coeff   <= sin_q17;
                end
                4'd3: begin
                    mul_current <= beta_q9;
                    mul_coeff   <= cos_q17;
                end
                4'd4: begin
                    mul_current       <= alpha_q9;
                    mul_coeff         <= sin_q17;
                    product1_q26 <= mul_product_q26; // alpha*cos
                end
                4'd5: product2_q26 <= mul_product_q26; // beta*sin
                4'd6: begin
                    d_sum_q26         <= first_term_q26 + second_term_q26;
                    product1_q26 <= mul_product_q26; // beta*cos
                end
                4'd7: product2_q26 <= mul_product_q26; // alpha*sin
                4'd8: q_sum_q26 <= first_term_q26 - second_term_q26;
                4'd9: begin
                    I_d_S18_Q9 <= to_s18_q9(d_sum_q26);
                    I_q_S18_Q9 <= to_s18_q9(q_sum_q26);
                    dq_valid   <= 1'b1;
                    step       <= 4'd0;
                end
                default: step <= 4'd0;
            endcase
        end
    end

endmodule
