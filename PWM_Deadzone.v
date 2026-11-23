`timescale 1ns / 1ps
`default_nettype none

// Five active-high, complementary gate pairs sampled at 180 MHz.
// PCI supplies deadtime in the same clock domain. Each count is 1/180 us.
// On a sampled PWM edge, turn the conducting side off immediately and
// turn the opposite side on deadtime clocks later. A rising edge selects
// the high side, and a falling edge selects the low side.
module PWM_Deadzn (
    input  wire        clk_180MHz,
    input  wire        rst_n,
    input  wire [15:0] deadtime,

    input  wire        A_Ref,
    input  wire        B_Ref,
    input  wire        C_Ref,
    input  wire        D_Ref,
    input  wire        E_Ref,

    output wire        A_Hi,
    output wire        A_Lo,
    output wire        B_Hi,
    output wire        B_Lo,
    output wire        C_Hi,
    output wire        C_Lo,
    output wire        D_Hi,
    output wire        D_Lo,
    output wire        E_Hi,
    output wire        E_Lo
);
    // Assert reset asynchronously and release it on the 180 MHz clock.
    (* ASYNC_REG = "TRUE" *) reg [1:0] reset_release;
    always @(posedge clk_180MHz or negedge rst_n) begin
        if (!rst_n)
            reset_release <= 2'b00;
        else
            reset_release <= {reset_release[0], 1'b1};
    end
    wire reset_180_n = reset_release[1];

    PWM_Deadzn_Phase u_phase_a (
        .clk(clk_180MHz), .rst_n(reset_180_n), .deadtime(deadtime),
        .pwm_ref(A_Ref), .gate_hi(A_Hi), .gate_lo(A_Lo));
    PWM_Deadzn_Phase u_phase_b (
        .clk(clk_180MHz), .rst_n(reset_180_n), .deadtime(deadtime),
        .pwm_ref(B_Ref), .gate_hi(B_Hi), .gate_lo(B_Lo));
    PWM_Deadzn_Phase u_phase_c (
        .clk(clk_180MHz), .rst_n(reset_180_n), .deadtime(deadtime),
        .pwm_ref(C_Ref), .gate_hi(C_Hi), .gate_lo(C_Lo));
    PWM_Deadzn_Phase u_phase_d (
        .clk(clk_180MHz), .rst_n(reset_180_n), .deadtime(deadtime),
        .pwm_ref(D_Ref), .gate_hi(D_Hi), .gate_lo(D_Lo));
    PWM_Deadzn_Phase u_phase_e (
        .clk(clk_180MHz), .rst_n(reset_180_n), .deadtime(deadtime),
        .pwm_ref(E_Ref), .gate_hi(E_Hi), .gate_lo(E_Lo));
endmodule

module PWM_Deadzn_Phase (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] deadtime,
    input  wire        pwm_ref,
    output reg         gate_hi,
    output reg         gate_lo
);
    // The external PWM reference still needs synchronization.
    (* ASYNC_REG = "TRUE" *) reg pwm_meta;
    (* ASYNC_REG = "TRUE" *) reg pwm_sync;
    reg [1:0] pwm_valid;
    reg previous_pwm;
    reg started;
    reg [15:0] remaining;
    // Registered one cycle ahead so gate decisions use a single bit.
    reg due;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pwm_meta <= 1'b0;
            pwm_sync <= 1'b0;
            pwm_valid <= 2'b00;
        end else begin
            pwm_meta <= pwm_ref;
            pwm_sync <= pwm_meta;
            pwm_valid <= {pwm_valid[0], 1'b1};
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            previous_pwm <= 1'b0;
            started <= 1'b0;
            remaining <= 16'd0;
            due <= 1'b1;
            gate_hi <= 1'b0;
            gate_lo <= 1'b0;
        end else if (!pwm_valid[1]) begin
            previous_pwm <= 1'b0;
            started <= 1'b0;
            remaining <= 16'd0;
            due <= 1'b1;
            gate_hi <= 1'b0;
            gate_lo <= 1'b0;
        end else begin
            previous_pwm <= pwm_sync;
            if (!started || (pwm_sync != previous_pwm)) begin
                // A new edge replaces any pending turn-on and samples deadtime.
                started <= 1'b1;
                remaining <= deadtime;
                due <= (deadtime <= 16'd1);
                gate_hi <= (deadtime == 16'd0) && pwm_sync;
                gate_lo <= (deadtime == 16'd0) && !pwm_sync;
            end else if (!due) begin
                remaining <= remaining - 16'd1;
                due <= (remaining == 16'd2);
                gate_hi <= 1'b0;
                gate_lo <= 1'b0;
            end else begin
                remaining <= 16'd0;
                gate_hi <= pwm_sync;
                gate_lo <= !pwm_sync;
            end
        end
    end
endmodule

`default_nettype wire
