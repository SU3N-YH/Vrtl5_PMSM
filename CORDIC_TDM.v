`timescale 1ns / 1ps
// [2026-11-20 14:45 CST] Time-division multiplexed wrapper around a single
// Xilinx LogiCORE CORDIC v4.0 IP core (Parallel, Maximum Pipelining,
// 19-bit Scaled Radians 2Q16 -> 19-bit Signed Fraction 1Q17, latency = 23).
//
//   Channel 0..4:  sin(theta_e - k*72 deg), k = 0..4, and cos(theta_e) from channel 0
//   Channel 5:     cos(2*theta_e), sin(2*theta_e)
//   Channel 6..10: sin(3*(theta_e - k*72 deg) + THIRD_HARMONIC_PHASE)
//
// Input contract: epos_S18_360 uses 131072 counts per electrical revolution
// (low 17 bits wrap [0, 360) deg; sign-extending bit 16 to 19 bits maps
// exactly to [-1.0, +1.0) in 2Q16 Scaled Radians = [-pi, +pi)).
// Both banks use the same angle snapshot. Each bank updates together every
// 18 clocks (10 MHz). batch_valid marks completion of the third-harmonic bank.
module CORDIC_TDM (
    input  wire                clk,
    input  wire                rst_n,
    input  wire signed [17:0]  epos_S18_360,
    output reg  signed [17:0]  sin_a_q17,  //sin_theta
    output reg  signed [17:0]  sin_b_q17,  //sin(theta - 72 deg)
    output reg  signed [17:0]  sin_c_q17,  //sin(theta - 144 deg)
    output reg  signed [17:0]  sin_d_q17,  //sin(theta - 216 deg)
    output reg  signed [17:0]  sin_e_q17,  //sin(theta - 288 deg)
    output reg  signed [17:0]  cos_2theta_q17,
    output reg  signed [17:0]  sin_2theta_q17,
    output reg                 batch_valid,
    output reg signed [17:0]   sin_Ax3_q17, sin_Bx3_q17, sin_Cx3_q17,
    output reg signed [17:0]   sin_Dx3_q17, sin_Ex3_q17,
    output reg signed [17:0]   cos_theta_q17
);

    // 17-bit revolution offsets for 0, 72, 144, 216, 288 deg (131072 = 360 deg).
    localparam [16:0] OFF_72  = 17'd26214;
    localparam [16:0] OFF_144 = 17'd52429;
    localparam [16:0] OFF_216 = 17'd78643;
    localparam [16:0] OFF_288 = 17'd104858;
    localparam [16:0] THIRD_HARMONIC_PHASE = 17'd0; // 131072 counts per revolution

    // Synchronize active-high SCLR release separately for IP core and local FSM
    // so the high-fanout IP sclr net does not constrain local capture FFs.
    (* equivalent_register_removal = "no" *) reg rst_sync1, rst_sync2, rst_sync_ip;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_sync1   <= 1'b1;
            rst_sync2   <= 1'b1;
            rst_sync_ip <= 1'b1;
        end else begin
            rst_sync1   <= 1'b0;
            rst_sync2   <= rst_sync1;
            rst_sync_ip <= rst_sync1;
        end
    end

    // Start the burst on the snapshot edge so both banks are ready before
    // the next BackEMF sine capture at count 2.
    reg [4:0]  frame_cnt;
    reg [16:0] theta_snap;
    reg [16:0] theta3_snap;
    reg [16:0] ang17_r;
    reg        nd_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_cnt   <= 5'd0;
            theta_snap  <= 17'd0;
            theta3_snap <= 17'd0;
            ang17_r     <= 17'd0;
            nd_r        <= 1'b0;
        end else if (rst_sync2) begin
            frame_cnt   <= 5'd0;
            theta_snap  <= 17'd0;
            theta3_snap <= 17'd0;
            ang17_r     <= 17'd0;
            nd_r        <= 1'b0;
        end else begin
            frame_cnt <= (frame_cnt == 5'd17) ? 5'd0 : (frame_cnt + 5'd1);
            nd_r      <= 1'b0;
            case (frame_cnt)
                5'd0: begin
                    theta_snap  <= epos_S18_360[16:0];
                    ang17_r <= epos_S18_360[16:0];
                    nd_r <= 1'b1;
                end
                5'd1: begin
                    theta3_snap <= theta_snap + {theta_snap[15:0], 1'b0};  // 3*theta_snap
                    ang17_r <= theta_snap - OFF_72;
                    nd_r <= 1'b1;
                end
                5'd2: begin ang17_r <= theta_snap - OFF_144; nd_r <= 1'b1; end
                5'd3: begin ang17_r <= theta_snap - OFF_216; nd_r <= 1'b1; end
                5'd4: begin ang17_r <= theta_snap - OFF_288; nd_r <= 1'b1; end
                5'd5: begin ang17_r <= {theta_snap[15:0], 1'b0}; nd_r <= 1'b1; end
                // Three times the phase offsets modulo one revolution.
                5'd6: begin ang17_r <= theta3_snap + THIRD_HARMONIC_PHASE; nd_r <= 1'b1; end
                5'd7: begin ang17_r <= theta3_snap - (OFF_216 - THIRD_HARMONIC_PHASE); nd_r <= 1'b1; end
                5'd8: begin ang17_r <= theta3_snap - (OFF_72  - THIRD_HARMONIC_PHASE); nd_r <= 1'b1; end
                5'd9: begin ang17_r <= theta3_snap - (OFF_288 - THIRD_HARMONIC_PHASE); nd_r <= 1'b1; end
                5'd10: begin ang17_r <= theta3_snap - (OFF_144 - THIRD_HARMONIC_PHASE); nd_r <= 1'b1; end
                default: begin end
            endcase
        end
    end

    // Sign-extend 17-bit modulo angle to 19-bit 2Q16 Scaled Radians [-1, +1).
    wire [18:0]        phase_in_2q16 = {{2{ang17_r[16]}}, ang17_r};
    wire signed [18:0] cordic_x_out;
    wire signed [18:0] cordic_y_out;
    wire               cordic_rdy;

    cordic u_cordic_ip (
        .phase_in(phase_in_2q16),
        .nd(nd_r),
        .x_out(cordic_x_out),
        .y_out(cordic_y_out),
        .rdy(cordic_rdy),
        .clk(clk),
        .sclr(rst_sync_ip)
    );

    // Convert 19-bit 1Q17 ([-131072, +131072]) to S18_Q17 ([-131072, +131071]).
    function signed [17:0] sat_1q17_to_s18q17;
        input signed [18:0] val;
        begin
            case (val[18:17])
                2'b01:   sat_1q17_to_s18q17 = 18'sh1ffff;
                2'b10:   sat_1q17_to_s18q17 = 18'sh20000;
                default: sat_1q17_to_s18q17 = val[17:0];
            endcase
        end
    endfunction

    wire signed [17:0] cos_s18 = sat_1q17_to_s18q17(cordic_x_out);
    wire signed [17:0] sin_s18 = sat_1q17_to_s18q17(cordic_y_out);

    // The seven idle clocks between bursts resynchronize the output index.
    reg [3:0]          out_idx;
    reg signed [17:0]  buf_sin_a, buf_sin_b, buf_sin_c, buf_sin_d, buf_sin_e;
    reg signed [17:0]  buf_cos_theta;
    reg signed [17:0]  buf_sin_a3, buf_sin_b3, buf_sin_c3, buf_sin_d3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_idx        <= 4'd0;
            buf_sin_a      <= 18'sd0;
            buf_sin_b      <= 18'sd0;
            buf_sin_c      <= 18'sd0;
            buf_sin_d      <= 18'sd0;
            buf_sin_e      <= 18'sd0;
            buf_cos_theta  <= 18'sd0;
            sin_a_q17      <= 18'sd0;
            sin_b_q17      <= 18'sd0;
            sin_c_q17      <= 18'sd0;
            sin_d_q17      <= 18'sd0;
            sin_e_q17      <= 18'sd0;
            cos_theta_q17  <= 18'sd0;
            cos_2theta_q17 <= 18'sd0;
            sin_2theta_q17 <= 18'sd0;
            buf_sin_a3     <= 18'sd0;
            buf_sin_b3     <= 18'sd0;
            buf_sin_c3     <= 18'sd0;
            buf_sin_d3     <= 18'sd0;
            sin_Ax3_q17    <= 18'sd0;
            sin_Bx3_q17    <= 18'sd0;
            sin_Cx3_q17    <= 18'sd0;
            sin_Dx3_q17    <= 18'sd0;
            sin_Ex3_q17    <= 18'sd0;
            batch_valid    <= 1'b0;
        end else begin
            batch_valid <= 1'b0;
            if (rst_sync2 || !cordic_rdy) begin
                out_idx <= 4'd0;
            end else begin
                out_idx <= out_idx + 1'b1;
                case (out_idx)
                    4'd0: begin
                        buf_sin_a     <= sin_s18;
                        buf_cos_theta <= cos_s18;
                    end
                    4'd1: buf_sin_b <= sin_s18;
                    4'd2: buf_sin_c <= sin_s18;
                    4'd3: buf_sin_d <= sin_s18;
                    4'd4: buf_sin_e <= sin_s18;
                    4'd5: begin
                        sin_a_q17      <= buf_sin_a;
                        sin_b_q17      <= buf_sin_b;
                        sin_c_q17      <= buf_sin_c;
                        sin_d_q17      <= buf_sin_d;
                        sin_e_q17      <= buf_sin_e;
                        cos_theta_q17  <= buf_cos_theta;
                        cos_2theta_q17 <= cos_s18;
                        sin_2theta_q17 <= sin_s18;
                    end
                    4'd6: buf_sin_a3 <= sin_s18;
                    4'd7: buf_sin_b3 <= sin_s18;
                    4'd8: buf_sin_c3 <= sin_s18;
                    4'd9: buf_sin_d3 <= sin_s18;
                    4'd10: begin
                        sin_Ax3_q17 <= buf_sin_a3;
                        sin_Bx3_q17 <= buf_sin_b3;
                        sin_Cx3_q17 <= buf_sin_c3;
                        sin_Dx3_q17 <= buf_sin_d3;
                        sin_Ex3_q17 <= sin_s18;
                        batch_valid <= 1'b1;
                    end
                    default: out_idx <= 4'd0;
                endcase
            end
        end
    end

endmodule
