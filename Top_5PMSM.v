`timescale 1ns / 1ps
`default_nettype none
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date:    10:24:58 11/21/2026 
// Design Name: 
// Module Name:    Top_5PMSM 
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
module Top_5PMSM (
    input  wire         STM32_NE1_Low,
    input  wire         clk_ex,
    inout  wire [15:0]  DATAbus,
    input  wire         STM32_NWE_Low,
    input  wire         STM32_NOE_Low,
    input  wire [11:0]  ADDRbus,
    input  wire         epwm_1A,
    // input  wire         epwm_1B,
    input  wire         epwm_2A,
    // input  wire         epwm_2B,
    input  wire         epwm_3A,
    // input  wire         epwm_3B,
    input  wire         epwm_4A,
    // input  wire         epwm_4B, 
    input  wire         epwm_5A,
    // input  wire         epwm_5B,
    input  wire         rst_n,
    // [2026-11-10 16:39 CST] Disable the unused PWM input; GPIO61 drives grid channel 1.
    // input  wire         epwm_7A,
    input  wire         GPIO61,
    output wire         ePWM_ua_Grid
    // input  wire         epwm_8A,
    // output wire         ePWM_ub_Grid
);

    // Internal nets; comments retain the source schematic names for traceability.
    // Fixed-point arithmetic remains inside the existing child modules.
    wire [15:0]  I_ov_20L; // main.sch: XLXN_1007(15:0)
    wire [15:0]  R_idct_q12; // main.sch: XLXN_1005(15:0)
    wire [34:0]  phase_a_current; 
    wire [34:0]  phase_b_current; 
    wire [34:0]  phase_c_current; 
    wire [34:0]  phase_d_current;
    wire [34:0]  phase_e_current;
 
    wire [34:0]  bEMF_a_q17; 
    wire [34:0]  bEMF_b_q17; 
    wire [34:0]  bEMF_c_q17; 
    wire [34:0]  bEMF_d_q17;
    wire [34:0]  bEMF_e_q17;
    wire signed [34:0] bemf3_a_q17, bemf3_b_q17, bemf3_c_q17, bemf3_d_q17, bemf3_e_q17;
    wire signed [34:0] mutual_emf_a_q17, mutual_emf_b_q17, mutual_emf_c_q17;
    wire signed [34:0] mutual_emf_d_q17, mutual_emf_e_q17;
    // Mutual EMF is disabled in this build.
    assign {mutual_emf_a_q17, mutual_emf_b_q17, mutual_emf_c_q17,
            mutual_emf_d_q17, mutual_emf_e_q17} = 175'd0;

    wire signed [15:0] mutual_diff_q12, mutual_avg_q12, mutual_sine_q12, mutual_skew_q12;

    wire [34:0]  SUM_phase_V_q17;
    wire [34:0]  SUM_bEMF_q17; 
    wire [34:0]  SUM_mutEMF_q17; 

    wire [34:0]  V_a_q17; 
    wire [34:0]  V_b_q17; 
    wire [34:0]  V_c_q17;
    wire [34:0]  V_d_q17;
    wire [34:0]  V_e_q17;

    wire [34:0]  V_N_q17; 
    wire [15:0]  Vn_stm32;

    wire [15:0]  switch_R_q15; 
    wire [15:0]  diode_voltage_q15; 
    wire [15:0]  ePOS_in;
    wire [15:0]  eOMG_in;
    wire signed [15:0] flux_S16_Q15;
    wire signed [15:0] flux_3_S16_Q15;

    wire [15:0]  FMC_test1;
    wire [15:0]  FMC_test2;
    wire [15:0]  FMC_test3;



    wire         clk_180mhz; 
    wire         clk_50mhz;
    wire [15:0]  pwm_deadtime_cycles;
    wire A_Hi, A_Lo; // One-bit complementary gate commands per phase.
    wire B_Hi, B_Lo;
    wire C_Hi, C_Lo;
    wire D_Hi, D_Lo;
    wire E_Hi, E_Lo;
    wire [15:0]  half_Vdc_q5; 

    // The inductors publish Q25. The bridge feedback uses Q17.
    wire signed [34:0] phase_a_current_q17 = $signed(phase_a_current) >>> 8;
    wire signed [34:0] phase_b_current_q17 = $signed(phase_b_current) >>> 8;
    wire signed [34:0] phase_c_current_q17 = $signed(phase_c_current) >>> 8;
    wire signed [34:0] phase_d_current_q17 = $signed(phase_d_current) >>> 8;
    wire signed [34:0] phase_e_current_q17 = $signed(phase_e_current) >>> 8;

    // STM32 register interface; register numbering and data bus direction are unchanged.
    PCI u_pci (
        .sub_clk(clk_180mhz),
        .STM32_NWE_Low(STM32_NWE_Low),
        .STM32_NOE_Low(STM32_NOE_Low),
        .STM32_NE1_Low(STM32_NE1_Low),
        .addrbus(ADDRbus),
    /////////////////////TO_STM32////////////////////////
        .FPGAtoSTM32_Signal_1(phase_a_current[34:19]), // upper 16 bits of S35Q25 current
        .FPGAtoSTM32_Signal_2(phase_b_current[34:19]), 
        .FPGAtoSTM32_Signal_3(phase_c_current[34:19]), 
        .FPGAtoSTM32_Signal_4(phase_d_current[34:19]), 
        .FPGAtoSTM32_Signal_5(phase_e_current[34:19]), 
        .FPGAtoSTM32_Signal_6({bEMF_a_q17[34], bEMF_a_q17[24:9]}),
        .FPGAtoSTM32_Signal_7({mutual_emf_a_q17[34], mutual_emf_a_q17[18:3]}),
        .FPGAtoSTM32_Signal_8({bemf3_a_q17[34], bemf3_a_q17[24:9]}),  //observe in Q8 format.
        .FPGAtoSTM32_Signal_9(eOMG_S18_Q4[15:0]),  //Q4 to Q2
        .FPGAtoSTM32_Signal_10(Vn_stm32),
        .FPGAtoSTM32_Signal_11(ePOS_in),  
        .FPGAtoSTM32_Signal_12(),
        .FPGAtoSTM32_Signal_13(),
        .FPGAtoSTM32_Signal_14(V_a_q17[24:9]), 
        .FPGAtoSTM32_Signal_15(),
        .FPGAtoSTM32_Signal_16(FMC_test1), 
        .FPGAtoSTM32_Signal_17(FMC_test2),
        .FPGAtoSTM32_Signal_18(),
        .FPGAtoSTM32_Signal_19(), 
        .FPGAtoSTM32_Signal_20(FMC_test3),

        .STM32_Databus(DATAbus),
    /////////////////////FROM_STM32////////////////////////
        .STM32toFPGA_Signal_1(half_Vdc_q5),
        .STM32toFPGA_Signal_2(R_idct_q12),
        .STM32toFPGA_Signal_3(I_ov_20L),
        .STM32toFPGA_Signal_4(diode_voltage_q15),
        .STM32toFPGA_Signal_5(switch_R_q15),
        .STM32toFPGA_Signal_6(ePOS_in),
        .STM32toFPGA_Signal_7(eOMG_in),
        .STM32toFPGA_Signal_8(flux_S16_Q15),
        .STM32toFPGA_Signal_9(pwm_deadtime_cycles), //decimal 180 = 1us
        .STM32toFPGA_Signal_10(mutual_diff_q12), // (Ld - Lq)/5, word 0x058
        .STM32toFPGA_Signal_11(TsOverJ_S16_Q27),  
        .STM32toFPGA_Signal_12(TsOver2pi_S16_Q34), 
        .STM32toFPGA_Signal_13(), 
        .STM32toFPGA_Signal_14(FMC_test1),
        .STM32toFPGA_Signal_15(FMC_test2),
        .STM32toFPGA_Signal_16(POLE_PAIRS_S16_Q0),
        .STM32toFPGA_Signal_17(flux_3_S16_Q15), // word 0x385, STM32 0x6000070A
        .STM32toFPGA_Signal_18(B_S16_Q11),
        .STM32toFPGA_Signal_19(),
        .STM32toFPGA_Signal_20(FMC_test3)
    );

    wire signed [15:0]  NEG_half_Vdc_q5 = - half_Vdc_q5; 

///////////////////////////////////5-phase PWM with dead-time////////////////////////////////
    // Port 9 (FPGA word 0x182) supplies the deadtime in 180 MHz cycles.
    PWM_Deadzn u_pwm_deadzn (
        .clk_180MHz(clk_180mhz),
        .rst_n(rst_n),
        .deadtime(pwm_deadtime_cycles),
        .A_Ref(epwm_1A),
        .B_Ref(epwm_2A),
        .C_Ref(epwm_3A),
        .D_Ref(epwm_4A),
        .E_Ref(epwm_5A),
        .A_Hi(A_Hi), .A_Lo(A_Lo),
        .B_Hi(B_Hi), .B_Lo(B_Lo),
        .C_Hi(C_Hi), .C_Lo(C_Lo),
        .D_Hi(D_Hi), .D_Lo(D_Lo),
        .E_Hi(E_Hi), .E_Lo(E_Lo)
    );

/////////////////////////////////////////////3-phase inverter/////////////////////////////////////////
    VSI_3phase u_inverter (
        .clk_180MHz(clk_180mhz),
        .S1(A_Hi),
        .S2(A_Lo),
        .S3(B_Hi),
        .S4(B_Lo),
        .S5(C_Hi),
        .S6(C_Lo),
        .rst_n(rst_n),
        .Ia_S35_Q17(phase_a_current_q17),
        .Ib_S35_Q17(phase_b_current_q17),
        .Ic_S35_Q17(phase_c_current_q17),
        .Udc1P_S16_Q5(half_Vdc_q5),
        .Udc2P_S16_Q5(half_Vdc_q5),
        .Udc3P_S16_Q5(half_Vdc_q5),
        .Udc1N_S16_Q5(NEG_half_Vdc_q5),
        .Udc2N_S16_Q5(NEG_half_Vdc_q5),
        .Udc3N_S16_Q5(NEG_half_Vdc_q5),
        .Rd_S16_Q15(switch_R_q15),
        .Vd_S16_Q15(diode_voltage_q15),
/////////////////output///////////////
        .x_1(V_a_q17),
        .x_2(V_b_q17),
        .x_3(V_c_q17),
        .x_4(), 
        .x_5(), 
        .x_6(), 
        .x_7()
    );
 
    VSI_phaseDE u_inverter_de (
        .clk_180MHz(clk_180mhz), 
		.rst_n(rst_n),
        .S1(D_Hi),
		.S2(D_Lo),
		.S3(E_Hi),
		.S4(E_Lo),
        // .S5(1'b0), .S6(1'b0), // Third bridge leg disabled in copied module.
        .Id_S35_Q17(phase_d_current_q17), 
        .Ie_S35_Q17(phase_e_current_q17),
        .Udc1P_S16_Q5(half_Vdc_q5), 
        .Udc2P_S16_Q5(half_Vdc_q5),
        .Udc1N_S16_Q5(NEG_half_Vdc_q5), 
        .Udc2N_S16_Q5(NEG_half_Vdc_q5),
        .Rd_S16_Q15(switch_R_q15), 
        .Vd_S16_Q15(diode_voltage_q15),
        .Vd_q17(V_d_q17), 
        .Ve_q17(V_e_q17),
        .phase_d_lower_current_stm32(), 
        .phase_e_lower_current_stm32()
    );

/////////////////////////////////////////////////////______Inductor_____//////////////////////////////////////////////
    wire signed [34:0] total_emf_a_q17 = bEMF_a_q17; // + bemf3_a_q17; // + mutual_emf_a_q17;
    wire signed [34:0] total_emf_b_q17 = bEMF_b_q17; // + bemf3_b_q17; // + mutual_emf_b_q17;
    wire signed [34:0] total_emf_c_q17 = bEMF_c_q17; // + bemf3_c_q17; // + mutual_emf_c_q17;
    wire signed [34:0] total_emf_d_q17 = bEMF_d_q17; // + bemf3_d_q17; // + mutual_emf_d_q17;
    wire signed [34:0] total_emf_e_q17 = bEMF_e_q17; // + bemf3_e_q17; // + mutual_emf_e_q17;


    Inductor u_inductor (
        .clk_180MHz(clk_180mhz), .rst_n(rst_n),
        .UAO_P_S35(V_a_q17), 
        .UAO_N_S35(V_N_q17),
        .UBO_P_S35(V_b_q17), 
        .UBO_N_S35(V_N_q17),
        .UCO_P_S35(V_c_q17), 
        .UCO_N_S35(V_N_q17),
        .bEMF_A_S35_Q17(total_emf_a_q17),  //when adding bemf3 and mutual, a total EMF should be used.
        .bEMF_B_S35_Q17(total_emf_b_q17),
        .bEMF_C_S35_Q17(total_emf_c_q17),
        .I_OV_20LinuH_Q18(I_ov_20L), 
        .Res_S16_Q12(R_idct_q12),
        .x_1(phase_a_current), 
        .x_2(phase_b_current),
        .x_3(phase_c_current)
    );

    // [2026-11-10 16:00 CST] D/E copy of the verified module
    Inductor_DE u_inductor_de (
        .clk_180MHz(clk_180mhz), .rst_n(rst_n),
        .UDO_P_S35(V_d_q17), .UEO_P_S35(V_e_q17),
        .UDO_N_S35(V_N_q17), .UEO_N_S35(V_N_q17),
        .bEMF_D_S35_Q17(total_emf_d_q17),
        .bEMF_E_S35_Q17(total_emf_e_q17),
        .I_OV_20LinuH_Q18(I_ov_20L), 
        .Res_S16_Q12(R_idct_q12),
        .x_4(phase_d_current), 
        .x_5(phase_e_current)
    );

///////////////////////////////////////Five-phase averages for neutral-point calculation///////////////////////////////
    add5ov5 div5 (
        .clk_fast(clk_180mhz),
        .rst_n(rst_n),
        .Ua1_S35_Q17(V_a_q17),
        .Ub1_S35_Q17(V_b_q17),
        .Uc1_S35_Q17(V_c_q17),
        .Ud1_S35_Q17(V_d_q17),
        .Ue1_S35_Q17(V_e_q17),
        .Ua2_S35_Q17(total_emf_a_q17),
        .Ub2_S35_Q17(total_emf_b_q17),
        .Uc2_S35_Q17(total_emf_c_q17),
        .Ud2_S35_Q17(total_emf_d_q17),
        .Ue2_S35_Q17(total_emf_e_q17),
        .Ua3_S35_Q17(mutual_emf_a_q17),
        .Ub3_S35_Q17(mutual_emf_b_q17),
        .Uc3_S35_Q17(mutual_emf_c_q17),
        .Ud3_S35_Q17(mutual_emf_d_q17),
        .Ue3_S35_Q17(mutual_emf_e_q17),
        .U1_S35_Q17(SUM_phase_V_q17),
        .U2_S35_Q17(SUM_bEMF_q17),
        .U3_S35_Q17(SUM_mutEMF_q17)
    );

    // Neutral-point voltage.
    Volt_N neutral_voltage (
        .clk(clk_180mhz),
        .rst_n(rst_n),
        .sum_uX0_ovr5(SUM_phase_V_q17),
        .sum_eX_ovr5(SUM_bEMF_q17),
        .sum_eMUTUAL_ovr5(SUM_mutEMF_q17),
        .U_N_S35_Q17(V_N_q17),
        .U_N_STM32(Vn_stm32)
    );

//////////////////////////////////////CORDIC/////////////////////////////////////////////
    // [2026-11-20 14:45 CST] Shared TDM CORDIC v4.0 IP core serving both
    // fundamental, third-harmonic, and mutual EMF angle calculations.
    wire signed [17:0] trig_sin_a_q17, trig_sin_b_q17, trig_sin_c_q17;
    wire signed [17:0] trig_sin_d_q17, trig_sin_e_q17;
    wire signed [17:0] trig_cos_theta_q17;
    wire signed [17:0] trig_cos_2theta_q17, trig_sin_2theta_q17;
    wire signed [17:0] trig_sin_a3_q17, trig_sin_b3_q17, trig_sin_c3_q17;
    wire signed [17:0] trig_sin_d3_q17, trig_sin_e3_q17;
    wire               trig_batch_valid;

    CORDIC_TDM u_cordic_tdm (
        .clk(clk_180mhz),
        .rst_n(rst_n),
        .epos_S18_360(ePOS_S18_360), //({ePOS_in, 2'b0}), //formerly from stm32.
        .sin_a_q17(trig_sin_a_q17),
        .sin_b_q17(trig_sin_b_q17),
        .sin_c_q17(trig_sin_c_q17),
        .sin_d_q17(trig_sin_d_q17),
        .sin_e_q17(trig_sin_e_q17),
        .cos_2theta_q17(trig_cos_2theta_q17),
        .sin_2theta_q17(trig_sin_2theta_q17),
        .batch_valid(trig_batch_valid),
        .sin_Ax3_q17(trig_sin_a3_q17),
        .sin_Bx3_q17(trig_sin_b3_q17),
        .sin_Cx3_q17(trig_sin_c3_q17),
        .sin_Dx3_q17(trig_sin_d3_q17),
        .sin_Ex3_q17(trig_sin_e3_q17),
        .cos_theta_q17(trig_cos_theta_q17)
    );

////////////////////////////////////////////Clarke and Park Transforms///////////////////////////////////////
    wire signed [17:0] current_alpha_q9, current_beta_q9;
    wire signed [17:0] current_d_q9, current_q_q9;
    wire dq_valid;

    Clarke u_clarke (
        .clk_180MHz(clk_180mhz),
        .rst_n(rst_n),
        .I_A_S35_Q25(phase_a_current),
        .I_B_S35_Q25(phase_b_current),
        .I_C_S35_Q25(phase_c_current),
        .I_D_S35_Q25(phase_d_current),
        .I_E_S35_Q25(phase_e_current),
        .I_alpha_S18_Q9(current_alpha_q9),
        .I_beta_S18_Q9(current_beta_q9)
    );

    Park u_park (
        .clk(clk_180mhz),
        .rst_n(rst_n),
        .trig_valid(trig_batch_valid),
        .I_alpha_S18_Q9(current_alpha_q9),
        .I_beta_S18_Q9(current_beta_q9),
        .sin_theta_q17(trig_sin_a_q17),
        .cos_theta_q17(trig_cos_theta_q17),
        .I_d_S18_Q9(current_d_q9),
        .I_q_S18_Q9(current_q_q9),
        .dq_valid(dq_valid)
    );

//////////////////////////////////////////Torque Calculation///////////////////////////////////////
    wire [15:0] POLE_PAIRS_S16_Q0;  // 4 pole pairs for the 5-phase PMSM.
    // FMC port 10 supplies (Ld - Lq)/5. Restore the torque input's S16Q12 range.
    wire signed [18:0] mutual_diff_wide_q12 = {{3{mutual_diff_q12[15]}}, mutual_diff_q12};
    wire signed [18:0] ld_minus_lq_wide_q12 =
        (mutual_diff_wide_q12 <<< 2) + mutual_diff_wide_q12;  // multiply by (4 + 1) = 5
    wire signed [15:0] ld_minus_lq_q12 =
        (ld_minus_lq_wide_q12[18:15] == {4{ld_minus_lq_wide_q12[18]}})
        ? ld_minus_lq_wide_q12[15:0]
        : (ld_minus_lq_wide_q12[18] ? 16'sh8000 : 16'sh7fff);

    // Retain the full-precision result inside the FPGA for a downstream consumer.
    // (* KEEP = "TRUE" *) wire signed [34:0] torque_q17;
    wire signed [34:0] torque_q17;
    Torque u_torque (
        .clk_180MHz(clk_180mhz),
        .rst_n(rst_n),
        .dq_valid(dq_valid),
        .I_d_S18_Q9(current_d_q9),
        .I_q_S18_Q9(current_q_q9),
        .Ld_dash_Lq_S16_Q12(ld_minus_lq_q12),
        .flux_S16_Q15(flux_S16_Q15),
        .p_n_S16_Q0(POLE_PAIRS_S16_Q0),
        .Torque_Out_S35_Q17(torque_q17)
    );

////////////////////////////////////////Back EMF///////////////////////////////////////
    BackEMF u_back_EMF (
        .clk(clk_180mhz),
        .rst_n(rst_n),
        .sin_a_q17(trig_sin_a_q17),
        .sin_b_q17(trig_sin_b_q17),
        .sin_c_q17(trig_sin_c_q17),
        .sin_d_q17(trig_sin_d_q17),
        .sin_e_q17(trig_sin_e_q17),
        .eOMG_S16_Q2(eOMG_S18_Q4[15:0]),  // Q4 to Q2
        .flux_S16_Q15(flux_S16_Q15),
        .eA_S35_Q17(bEMF_a_q17),
        .eB_S35_Q17(bEMF_b_q17),
        .eC_S35_Q17(bEMF_c_q17),
        .eD_S35_Q17(bEMF_d_q17),
        .eE_S35_Q17(bEMF_e_q17)
    );

    // backEMF_3_HRMNY u_back_emf_3 (
    //     .clk(clk_180mhz),
    //     .rst_n(rst_n),
    //     .sin_Ax3_q17(trig_sin_a3_q17),
    //     .sin_Bx3_q17(trig_sin_b3_q17),
    //     .sin_Cx3_q17(trig_sin_c3_q17),
    //     .sin_Dx3_q17(trig_sin_d3_q17),
    //     .sin_Ex3_q17(trig_sin_e3_q17),
    //     .eOMG_S16_Q2(eOMG_in),
    //     .flux_S16_Q15(flux_3_S16_Q15),
    //     .eA_3_S35_Q17(bemf3_a_q17),
    //     .eB_3_S35_Q17(bemf3_b_q17),
    //     .eC_3_S35_Q17(bemf3_c_q17),
    //     .eD_3_S35_Q17(bemf3_d_q17),
    //     .eE_3_S35_Q17(bemf3_e_q17)
    // );

///////////////////////////////////////mutual EMF/////////////////////////////////////////
    // EMFm_calc u_mutual_emf (
    //     .clk(clk_180mhz),
    //     .rst_n(rst_n),
    //     .LdMinusLq_ov5_S16_Q12(mutual_diff_q12),
    //     .LdPlusLq_ov5_S16_Q12(mutual_avg_q12),
    //     .L1PlusL2_ov5_S16_Q12(mutual_sine_q12),
    //     .L1MinusL2_ov5_S16_Q12(mutual_skew_q12),
    //     .iA_S18_Q9({phase_a_current[34],phase_a_current[23:8]}),  //need to truncate the 35-bit to 18.
    //     .iB_S18_Q9({phase_b_current[34],phase_b_current[23:8]}),  //Q25 to Q9, 35-bit to 18-bit.
    //     .iC_S18_Q9({phase_c_current[34],phase_c_current[23:8]}),
    //     .iD_S18_Q9({phase_d_current[34],phase_d_current[23:8]}),
    //     .iE_S18_Q9({phase_e_current[34],phase_e_current[23:8]}),
    //     .cos_2theta_q17(trig_cos_2theta_q17),
    //     .sin_2theta_q17(trig_sin_2theta_q17),
    //     .eA_mutual_S35_Q17(mutual_emf_a_q17),
    //     .eB_mutual_S35_Q17(mutual_emf_b_q17),
    //     .eC_mutual_S35_Q17(mutual_emf_c_q17),
    //     .eD_mutual_S35_Q17(mutual_emf_d_q17),
    //     .eE_mutual_S35_Q17(mutual_emf_e_q17)
    // );

//////////////////////////////////////Clock generation/////////////////////////////
    clk_Init u_clock (
        .clkin(clk_ex),
        .clk10MHz(), 
        .clk50MHz(clk_50mhz),
        .clk180MHz(clk_180mhz)
    );

/////////////////////////////////////Kinetic model//////////////////////////////////////
    wire [15:0] Freq_Division_S16 = 16'd1;
    wire [34:0] TsOverJ_S16_Q27;
    wire [34:0] TsOver2pi_S16_Q34;
    wire [34:0] Te_S35_Q17;
    wire [15:0] TL_S16_Q5 = 16'd0;
    wire [15:0] B_S16_Q11;
    wire signed [18:0] OMGm_S18_Q4;
    wire signed [17:0] ePOS_S18_360;
    wire signed [17:0] eOMG_S18_Q4;

    Kinetic Kinetic_module (
        .clk_180MHz(clk_180mhz), 
        .rst_n(rst_n), 
        .Freq_Division_S16(Freq_Division_S16), 
        .TsOverJ_S16_Q27(TsOverJ_S16_Q27), 
        .TsOver2pi_S16_Q34(TsOver2pi_S16_Q34), 
        .Te_S35_Q17(torque_q17), 
        .TL_S16_Q5(TL_S16_Q5), 
        .B_S16_Q11(B_S16_Q11), 
        .p_n_S16_Q0(POLE_PAIRS_S16_Q0), 
        .OMGm_S18_Q4(OMGm_S18_Q4), 
        .ePOS_S18_360(ePOS_S18_360), 
        .eOMG_S18_Q4(eOMG_S18_Q4)
    );
    
    // Schematic: PE5/TIM9_CH1 -> GPIO61 (T4, IO_L63N_2) -> ePWM_ua_Grid (B16).
    // B16 feeds external U2 PWM_In1/Out1; PA4/DAC_OUT1 feeds Analog_In4/Out4.
    IN_equals_OUT grid_PWM_passthru (
        .In1(GPIO61),
        .In2(1'b0),
        .In3(1'b0),
        .Out1(ePWM_ua_Grid),
        .Out2(),
        .Out3() // Intentionally open, as in main.sch.
    );

endmodule

`default_nettype wire
