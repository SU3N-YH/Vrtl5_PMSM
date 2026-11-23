`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Create Date: 19:44:41 11/20/2026
// Module Name: backEMF_3_HRMNY
// Description: Real-time five-phase third-harmonic back EMF using one
//              time-multiplexed multiplier and an 18-clock frame.
// Dependencies: CORDIC_TDM (external), MUL18x18_bEMF (IP core)
//////////////////////////////////////////////////////////////////////////////////
// e3[k] = -3 * omega_e * psi3 * sin(3*(theta_e - k*72 degrees) + phi3).
// CORDIC_TDM applies phi3 and publishes the five S18_Q17 sines together.

module backEMF_3_HRMNY (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire signed [17:0]   sin_Ax3_q17, sin_Bx3_q17, sin_Cx3_q17,
    input  wire signed [17:0]   sin_Dx3_q17, sin_Ex3_q17,
    input  wire signed [15:0]   eOMG_S16_Q2,    // Electrical angular speed in rad/s.
    input  wire signed [15:0]   flux_S16_Q15,   // Third-harmonic flux linkage in Wb.
    output reg  signed [34:0]   eA_3_S35_Q17, eB_3_S35_Q17, eC_3_S35_Q17,
    output reg  signed [34:0]   eD_3_S35_Q17, eE_3_S35_Q17
);

reg [4:0] Time_cnt;

// Sample speed and flux together at count 15 for the next multiplier frame.
// Widen before negating to preserve the most negative S16_Q2 input.
reg signed [15:0] speed_sample_Q2;
reg signed [17:0] flux_sample_Q15;
reg signed [17:0] neg_speed_S18_Q2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        speed_sample_Q2 <= 16'sd0;
        flux_sample_Q15 <= 18'sd0;
        neg_speed_S18_Q2 <= 18'sd0;
    end else if (Time_cnt == 5'd15) begin
        speed_sample_Q2 <= eOMG_S16_Q2;
        flux_sample_Q15 <= {{2{flux_S16_Q15[15]}}, flux_S16_Q15};
    end else if (Time_cnt == 5'd16) begin
        neg_speed_S18_Q2 <= -$signed({{2{speed_sample_Q2[15]}}, speed_sample_Q2});
    end
end

// Snapshot all five third-harmonic sines together at count 2.
wire signed [17:0] cordic_sin3_S18_Q17 [0:4];
reg  signed [17:0] sin3_frame_S18_Q17 [0:4];

assign cordic_sin3_S18_Q17[0] = sin_Ax3_q17;
assign cordic_sin3_S18_Q17[1] = sin_Bx3_q17;
assign cordic_sin3_S18_Q17[2] = sin_Cx3_q17;
assign cordic_sin3_S18_Q17[3] = sin_Dx3_q17;
assign cordic_sin3_S18_Q17[4] = sin_Ex3_q17;

genvar idx;
generate
    for (idx = 0; idx < 5; idx = idx + 1) begin : u_sin3_gen
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                sin3_frame_S18_Q17[idx] <= 18'sd0;
            end else if (Time_cnt == 5'd2) begin
                sin3_frame_S18_Q17[idx] <= cordic_sin3_S18_Q17[idx];
            end
        end
    end
endgenerate

// One signed 18x18 IP with two pipeline stages and full 36-bit output.
reg signed [17:0] mul_a1;
reg signed [17:0] mul_b1;
wire signed [35:0] mul_result1;

MTPL_18x18 u_bEMF3 (
    .clk(clk), .a(mul_a1), .b(mul_b1), .p(mul_result1)
);

// Magnitude: Q2 * Q15 = Q17. Sign-extend to 33 bits before x + (x << 1).
// Use a signed high word and a zero-extended 17-bit low word for the DSP.
reg  signed [31:0] mag_BackEMF_S32_Q17;
wire signed [32:0] mag_BackEMF_S33_Q17 =
    {mag_BackEMF_S32_Q17[31], mag_BackEMF_S32_Q17};
reg  signed [32:0] mag_BackEMF3_S33_Q17;
wire signed [17:0] mag_hi =
    {{2{mag_BackEMF3_S33_Q17[32]}}, mag_BackEMF3_S33_Q17[32:17]};
wire signed [17:0] mag_lo = {1'b0, mag_BackEMF3_S33_Q17[16:0]};

// Truncate the low product from Q34 to Q17. The high product already
// carries the upper word's 17-bit weight, so add both at Q17.
reg  signed [18:0] phase_lo_S19_Q17;
reg  signed [33:0] phase_hi_S34_Q17;
wire signed [34:0] phase_BackEMF3_S35_Q17 =
    {phase_hi_S34_Q17[33], phase_hi_S34_Q17} +
    {{16{phase_lo_S19_Q17[18]}}, phase_lo_S19_Q17};

// A-D wait in shadow registers. Count 1 publishes all five phases together.
reg signed [34:0] TMP_eA_3_S35_Q17, TMP_eB_3_S35_Q17, TMP_eC_3_S35_Q17;
reg signed [34:0] TMP_eD_3_S35_Q17;

// The result for operands loaded at N is captured at N+3.
// Magnitude 18->3, then multiply by 3 at count 4.
// Load each phase's low/high products at 5/6, 7/8, 9/10, 11/12, 13/14.
// Sum A-D at 10/12/14/16. Sum E directly at publication.
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        Time_cnt <= 5'd1;
        mul_a1 <= 18'sd0;
        mul_b1 <= 18'sd0;
        mag_BackEMF_S32_Q17 <= 32'sd0;
        mag_BackEMF3_S33_Q17 <= 33'sd0;
        phase_lo_S19_Q17 <= 19'sd0;
        phase_hi_S34_Q17 <= 34'sd0;
        TMP_eA_3_S35_Q17 <= 35'sd0;
        TMP_eB_3_S35_Q17 <= 35'sd0;
        TMP_eC_3_S35_Q17 <= 35'sd0;
        TMP_eD_3_S35_Q17 <= 35'sd0;
        eA_3_S35_Q17 <= 35'sd0;
        eB_3_S35_Q17 <= 35'sd0;
        eC_3_S35_Q17 <= 35'sd0;
        eD_3_S35_Q17 <= 35'sd0;
        eE_3_S35_Q17 <= 35'sd0;
    end else begin
        if (Time_cnt == 5'd18)
            Time_cnt <= 5'd1;
        else
            Time_cnt <= Time_cnt + 1'b1;

        case (Time_cnt)
            5'd18: begin
                mul_a1 <= neg_speed_S18_Q2;
                mul_b1 <= flux_sample_Q15;
            end
            5'd3: mag_BackEMF_S32_Q17 <= mul_result1[31:0];
            5'd4: mag_BackEMF3_S33_Q17 <= mag_BackEMF_S33_Q17 + (mag_BackEMF_S33_Q17 << 1);
            5'd5: begin
                mul_a1 <= sin3_frame_S18_Q17[0]; // A
                mul_b1 <= mag_lo;
            end
            5'd6: mul_b1 <= mag_hi;
            5'd7: begin
                mul_a1 <= sin3_frame_S18_Q17[1]; // B
                mul_b1 <= mag_lo;
            end
            5'd8: begin
                mul_b1 <= mag_hi;
                phase_lo_S19_Q17 <= mul_result1[35:17]; // A low
            end
            5'd9: begin
                mul_a1 <= sin3_frame_S18_Q17[2]; // C
                mul_b1 <= mag_lo;
                phase_hi_S34_Q17 <= mul_result1[33:0]; // A high
            end
            5'd10: begin
                mul_b1 <= mag_hi;
                phase_lo_S19_Q17 <= mul_result1[35:17]; // B low
                TMP_eA_3_S35_Q17 <= phase_BackEMF3_S35_Q17;
            end
            5'd11: begin
                mul_a1 <= sin3_frame_S18_Q17[3]; // D
                mul_b1 <= mag_lo;
                phase_hi_S34_Q17 <= mul_result1[33:0]; // B high
            end
            5'd12: begin
                mul_b1 <= mag_hi;
                phase_lo_S19_Q17 <= mul_result1[35:17]; // C low
                TMP_eB_3_S35_Q17 <= phase_BackEMF3_S35_Q17;
            end
            5'd13: begin
                mul_a1 <= sin3_frame_S18_Q17[4]; // E
                mul_b1 <= mag_lo;
                phase_hi_S34_Q17 <= mul_result1[33:0]; // C high
            end
            5'd14: begin
                mul_b1 <= mag_hi;
                phase_lo_S19_Q17 <= mul_result1[35:17]; // D low
                TMP_eC_3_S35_Q17 <= phase_BackEMF3_S35_Q17;
            end
            5'd15: phase_hi_S34_Q17 <= mul_result1[33:0]; // D high
            5'd16: begin
                phase_lo_S19_Q17 <= mul_result1[35:17]; // E low
                TMP_eD_3_S35_Q17 <= phase_BackEMF3_S35_Q17;
            end
            5'd17: phase_hi_S34_Q17 <= mul_result1[33:0]; // E high
            5'd1: begin
                eA_3_S35_Q17 <= TMP_eA_3_S35_Q17;
                eB_3_S35_Q17 <= TMP_eB_3_S35_Q17;
                eC_3_S35_Q17 <= TMP_eC_3_S35_Q17;
                eD_3_S35_Q17 <= TMP_eD_3_S35_Q17;
                eE_3_S35_Q17 <= phase_BackEMF3_S35_Q17;
            end
            default: begin end
        endcase
    end
end

endmodule
