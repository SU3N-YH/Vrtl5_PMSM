
`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: Sunito.SUEN
// 
// Create Date:    15:02:22 07/13/2026 
// Design Name: 
// Module Name:    BackEMF 
// Project Name: 
// Target Devices: 
// Tool versions: 
// Description: Real-time 5-phase Back-EMF calculation module using a
//              time-multiplexed hardware multiplier based on the Inductor model.
//              - Clock: 180MHz system clock, divided into 18 time steps (10MHz rate).
//              - Slots: magnitude 18-3, A 4-7, B 7-10, C 10-13,
//                       D 13-16, E 16-1, wrapping at count 18.
//              - All five outputs update together every 18 system clocks.
// [2026-11-20 14:45 CST] Use shared TDM CORDIC v4.0 IP outputs (sin_a..e_q17).
// Dependencies: CORDIC_TDM (external), MUL18x18_bEMF (IP core)
//////////////////////////////////////////////////////////////////////////////////
// Native five-phase permanent-magnet back EMF, 180 MHz / 18 = 10 MHz.
// e[k] = -magnitude * sin(theta - k*72 degrees), k = 0..4 (A..E).

module BackEMF (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire signed [17:0]   sin_a_q17, sin_b_q17, sin_c_q17,
    input  wire signed [17:0]   sin_d_q17, sin_e_q17,
    input  wire signed [15:0]   eOMG_S16_Q2,    // FMC signed velocity: Q2 -> internal Q4
    input  wire signed [15:0]   flux_S16_Q15,    // Permanent-magnet flux linkage in Wb(1Wb = 32768 Q15).
    output reg  signed [34:0]   eA_S35_Q17, eB_S35_Q17, eC_S35_Q17,
    output reg  signed [34:0]   eD_S35_Q17, eE_S35_Q17
);

// Append two fractional zero bits to retain the signed value in the wider format.
wire signed [17:0] eOMG_S18_Q4 = {eOMG_S16_Q2, 2'b0};
wire signed [17:0] flux_S18_Q17 = {flux_S16_Q15, 2'b0};

// Sample speed and flux together at count 15 for the next multiplier frame.
reg signed [17:0] speed_sample_Q4;
reg signed [17:0] flux_sample_Q17;

// 2. Five-phase negated sine snapshot from shared CORDIC_TDM.
// CORDIC_TDM publishes all five S18_Q17 sines atomically on one clock edge.
reg [4:0] Time_cnt;
wire signed [17:0] cordic_sin_S18_Q17 [0:4];
wire signed [17:0] nsin_S18_Q17 [0:4];
reg  signed [17:0] nsin_frame_S18_Q17 [0:4];

assign cordic_sin_S18_Q17[0] = sin_a_q17;
assign cordic_sin_S18_Q17[1] = sin_b_q17;
assign cordic_sin_S18_Q17[2] = sin_c_q17;
assign cordic_sin_S18_Q17[3] = sin_d_q17;
assign cordic_sin_S18_Q17[4] = sin_e_q17;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        speed_sample_Q4 <= 18'sd0;
        flux_sample_Q17 <= 18'sd0;
    end else if (Time_cnt == 5'd15) begin
        speed_sample_Q4 <= eOMG_S18_Q4;
        flux_sample_Q17 <= flux_S18_Q17;
    end
end

genvar idx;
generate
    for (idx = 0; idx < 5; idx = idx + 1) begin : u_nsin_gen
        // Saturate -(-1.0): +131072 is not representable in S18_Q17.
        assign nsin_S18_Q17[idx] =
            (cordic_sin_S18_Q17[idx] == 18'sh20000)
            ? 18'sh1ffff : -cordic_sin_S18_Q17[idx];

        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                nsin_frame_S18_Q17[idx] <= 18'sd0;
            end else if (Time_cnt == 5'd2) begin
                // Snapshot all five phases together; stays fixed through loads 4/7/10/13/16.
                nsin_frame_S18_Q17[idx] <= nsin_S18_Q17[idx];
            end
        end
    end
endgenerate

// [2026-11-16 19:30 CST] One signed 18x18 IP, full P=36, two stages.
// A/B input registers and MREG are inside the DSP for a short multiply path.
// Magnitude: Q4 * Q17 = Q21 -> S18_Q8 using product bits [30:13].
// This retains the original truncation/wrap behavior (no saturation).
// Phase: Q8 * Q17 = Q25 -> Q17, sign-extended to 35 bits.
// Ports are clk, a, b, p, with no CE/reset.
reg signed [17:0] mul_a1;
reg signed [17:0] mul_b1;
wire signed [35:0] mul_result1;
reg signed [17:0] mag_BackEMF_S18_Q8;

MTPL_18x18 u_mul_backEMF (
    .clk(clk), .a(mul_a1), .b(mul_b1), .p(mul_result1)
);

// A-D wait in shadow registers; E is captured directly at publication.
reg signed [34:0] TMP_eA_S35_Q17, TMP_eB_S35_Q17, TMP_eC_S35_Q17;
reg signed [34:0] TMP_eD_S35_Q17;

// [2026-11-16 19:30 CST] Retimed schedule for the two-stage multiplier.
// Register input at N; DSP input at N+1; MREG at N+2; capture at N+3.
// Magnitude 18->3; A 4->7; B 7->10; C 10->13; D 13->16; E 16->1.
// Count 1 captures E and publishes A-D together, without a stale E shadow.
// Speed/flux are sampled at count 15 before this frame, then loaded
// at count 18. Count 2 snapshots the latest completed
// angle batch for all five phases; it is independent of that speed sample.
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        Time_cnt <= 5'd1;
        mul_a1 <= 18'sd0;
        mul_b1 <= 18'sd0;
        mag_BackEMF_S18_Q8 <= 18'sd0;
        TMP_eA_S35_Q17 <= 35'sd0;
        TMP_eB_S35_Q17 <= 35'sd0;
        TMP_eC_S35_Q17 <= 35'sd0;
        TMP_eD_S35_Q17 <= 35'sd0;
        eA_S35_Q17 <= 35'sd0;
        eB_S35_Q17 <= 35'sd0;
        eC_S35_Q17 <= 35'sd0;
        eD_S35_Q17 <= 35'sd0;
        eE_S35_Q17 <= 35'sd0;
    end else begin
        if (Time_cnt == 5'd18)
            Time_cnt <= 5'd1;
        else
            Time_cnt <= Time_cnt + 1'b1;

        case (Time_cnt)
            5'd18: begin
                mul_a1 <= speed_sample_Q4;
                mul_b1 <= flux_sample_Q17;
            end
            5'd3: mag_BackEMF_S18_Q8 <= mul_result1[30:13]; // Q21 -> Q8
            5'd4: begin
                mul_a1 <= nsin_frame_S18_Q17[0]; // A
                mul_b1 <= mag_BackEMF_S18_Q8;
            end
            5'd7: begin
                TMP_eA_S35_Q17 <= {{7{mul_result1[35]}}, mul_result1[35:8]};
                mul_a1 <= nsin_frame_S18_Q17[1]; // B
            end
            5'd10: begin
                TMP_eB_S35_Q17 <= {{7{mul_result1[35]}}, mul_result1[35:8]};
                mul_a1 <= nsin_frame_S18_Q17[2]; // C
            end
            5'd13: begin
                TMP_eC_S35_Q17 <= {{7{mul_result1[35]}}, mul_result1[35:8]};
                mul_a1 <= nsin_frame_S18_Q17[3]; // D
            end
            5'd16: begin
                TMP_eD_S35_Q17 <= {{7{mul_result1[35]}}, mul_result1[35:8]};
                mul_a1 <= nsin_frame_S18_Q17[4]; // E
            end
            5'd1: begin
                eA_S35_Q17 <= TMP_eA_S35_Q17;
                eB_S35_Q17 <= TMP_eB_S35_Q17;
                eC_S35_Q17 <= TMP_eC_S35_Q17;
                eD_S35_Q17 <= TMP_eD_S35_Q17;
                eE_S35_Q17 <= {{7{mul_result1[35]}}, mul_result1[35:8]};
            end
            default: begin end
        endcase
    end
end

endmodule

