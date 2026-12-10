// =============================================================================
// File        : tb_taegeuk_aesa_64pe.sv
// Description : Multi-Mode Testbench for 64-PE Zero-MUL AESA & Plasma Core
//               Includes Verification for:
//                 - 7-Clock Synchronized Pipeline Beamforming & Phase Inversion
//                 - 3-Pulse MTI Clutter Cancellation & 2.25 Zero-MUL CFAR Detector
//                 - DRFM Pulse-to-Pulse Polarity Agility & T/R Fault Self-Healing
// =============================================================================

`timescale 1ns / 1ps

module tb_taegeuk_aesa_64pe;

    localparam int NUM_PES = 64;
    localparam int TRITS_PER_TILE = 72;
    localparam logic [29:0] MASK30 = 30'h3FFF_FFFF;

    logic                clk;
    logic                rst_n;
    logic                valid_in;
    logic                zeroize_trig;
    logic                cancel_mode_rho;
    logic                pulse_agility_pol;
    logic        [  1:0] op_mode;

    logic        [127:0] enc_echo_tiles       [NUM_PES];
    logic        [119:0] session_keys         [NUM_PES];
    logic        [ 71:0] tr_fault_masks       [NUM_PES];
    logic signed [  7:0] steering_weights     [NUM_PES] [TRITS_PER_TILE];
    logic signed [ 15:0] rx_samples           [NUM_PES] [TRITS_PER_TILE];
    logic signed [ 23:0] mti_p0               [NUM_PES];
    logic signed [ 23:0] mti_p1               [NUM_PES];
    logic signed [ 23:0] mti_p2               [NUM_PES];

    logic        [ 31:0] dist_sq_in;
    logic        [ 31:0] r_floor_sq_in;
    logic        [ 23:0] cfar_noise_est       [NUM_PES];

    logic                valid_out;
    logic signed [ 31:0] array_beam_sum;
    logic signed [ 23:0] pe_rd_mti_bus        [NUM_PES];
    logic        [ 63:0] cfar_det_flags;
    logic                safety_envelope_pass;
    logic                edge_active_zone;
    logic        [ 71:0] lpi_tx_en            [NUM_PES];
    logic        [ 71:0] lpi_phase_inv        [NUM_PES];

    initial clk = 1'b0;
    always #1 clk = ~clk;

    taegeuk_aesa_64pe_top #(
        .NUM_PES       (NUM_PES),
        .TRITS_PER_TILE(TRITS_PER_TILE)
    ) dut (
        .clk                 (clk),
        .rst_n               (rst_n),
        .valid_in            (valid_in),
        .zeroize_trig        (zeroize_trig),
        .cancel_mode_rho     (cancel_mode_rho),
        .pulse_agility_pol   (pulse_agility_pol),
        .op_mode             (op_mode),
        .enc_echo_tiles      (enc_echo_tiles),
        .session_keys        (session_keys),
        .tr_fault_masks      (tr_fault_masks),
        .steering_weights    (steering_weights),
        .rx_samples          (rx_samples),
        .mti_p0              (mti_p0),
        .mti_p1              (mti_p1),
        .mti_p2              (mti_p2),
        .dist_sq_in          (dist_sq_in),
        .r_floor_sq_in       (r_floor_sq_in),
        .cfar_noise_est      (cfar_noise_est),
        .valid_out           (valid_out),
        .array_beam_sum      (array_beam_sum),
        .pe_rd_mti_bus       (pe_rd_mti_bus),
        .cfar_det_flags      (cfar_det_flags),
        .safety_envelope_pass(safety_envelope_pass),
        .edge_active_zone    (edge_active_zone),
        .lpi_tx_en           (lpi_tx_en),
        .lpi_phase_inv       (lpi_phase_inv)
    );

    function automatic logic [127:0] make_encrypted_all_pos_tile(input logic [119:0] key);
        logic [127:0] p120;
        logic [29:0] w, x, y, z, w_d, x_d, y_d, z_d;
        logic [119:0] diffused, enc120;
        begin
            p120 = 128'd0;
            for (int b = 0; b < 8; b++) begin
                p120[b*15+:15] = 15'd19682;
            end
            w = p120[29:0];
            x = p120[59:30];
            y = p120[89:60];
            z = p120[119:90];

            w_d = w ^ ((x << 7) & MASK30) ^ (x >> 23);
            x_d = x ^ ((y << 11) & MASK30) ^ (y >> 19);
            y_d = y ^ ((z << 13) & MASK30) ^ (z >> 17);
            z_d = z ^ ((w_d << 5) & MASK30) ^ (w_d >> 25);

            diffused = {z_d, y_d, x_d, w_d};
            enc120 = diffused ^ key;
            return {1'b0, 3'd7, 4'd0, enc120};
        end
    endfunction

    logic signed [31:0] rx_corr_sum;
    logic signed [31:0] tx_cancel_sum;

    initial begin
        rst_n             = 1'b0;
        valid_in          = 1'b0;
        zeroize_trig      = 1'b0;
        cancel_mode_rho   = 1'b0;
        pulse_agility_pol = 1'b0;
        op_mode           = 2'b00;
        dist_sq_in        = 32'd10000;
        r_floor_sq_in     = 32'd6400;

        for (int p = 0; p < NUM_PES; p++) begin
            session_keys[p]   = 120'hA5A5_1234_5678_9ABC_DEF0_0F1E_2D3C + 120'(p);
            enc_echo_tiles[p] = make_encrypted_all_pos_tile(session_keys[p]);
            tr_fault_masks[p] = 72'd0;
            cfar_noise_est[p] = 24'd50;     // 2.25 임계값 = (50*9)>>2 = 112
            mti_p0[p]         = 24'sd51200; // 정지 클러터 진폭 51,200
            mti_p1[p]         = 24'sd51200;
            mti_p2[p]         = 24'sd51200;
            for (int t = 0; t < TRITS_PER_TILE; t++) begin
                steering_weights[p][t] = 8'sd1;
                rx_samples[p][t]       = 16'sd10;
            end
        end
        // PE[1]에는 이동 표적 반사파 주입: 750 - 2*500 + 400 = +150 (> 112 CFAR 임계값)
        mti_p0[1] = 24'sd400;
        mti_p1[1] = 24'sd500;
        mti_p2[1] = 24'sd750;

        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // [테스트 1] Mode 00: 공간 빔포밍 추적 (rho = +1)
        valid_in        = 1'b1;
        op_mode         = 2'b00;
        cancel_mode_rho = 1'b0;
        repeat (7) @(posedge clk);
        rx_corr_sum = array_beam_sum;
        $display("=== [RTL 시뮬레이션 검증 결과: 다중 모드 taegeuk_aesa_64pe_top] ===");
        $display("  1) [Mode 00] 수신 상관 추적(rho=+1) 4,608소자 합계 : %0d (기대값: +4608)", rx_corr_sum);
        $display("  2) [Mode 00] 2.25 경계 포락선 / 활성경계 상태    : pass=%b, edge=%b (기대값: 1, 1)", safety_envelope_pass, edge_active_zone);

        // [테스트 2] Mode 00: 역위상 재밍 상쇄 전환 (rho = -1)
        cancel_mode_rho = 1'b1;
        repeat (7) @(posedge clk);
        tx_cancel_sum = array_beam_sum;
        $display("  3) [Mode 00] 역위상 상쇄 간섭(rho=-1) 4,608소자 합계: %0d (기대값: -4608)", tx_cancel_sum);
        $display("  4) [Mode 00] 보강 + 역위상 중첩 잔류 에너지 합     : %0d (완전 상쇄 검증)", rx_corr_sum + tx_cancel_sum);

        // [테스트 3] Mode 01/10: 광대역 3진 펄스 압축 + DRFM 극성 민첩성 반전 검증
        op_mode           = 2'b01;
        cancel_mode_rho   = 1'b0;
        pulse_agility_pol = 1'b0;
        repeat (4) @(posedge clk);
        $display("  5) [Mode 01/10] 72-샘플 무곱셈 펄스압축 피크(pol=0): PE[0]=%0d (기대값: +720)", pe_rd_mti_bus[0]);

        pulse_agility_pol = 1'b1;
        repeat (4) @(posedge clk);
        $display("  6) [고도화 #10] DRFM 기만 차단 극성 반전(pol=1)    : PE[0]=%0d (기대값: -720, 비상관 상쇄)", pe_rd_mti_bus[0]);
        pulse_agility_pol = 1'b0;

        // [테스트 4] Mode 11: 비트 시프트 3-펄스 MTI 클러터 소거 & 2.25 OS-CFAR 표적 포착
        op_mode = 2'b11;
        repeat (4) @(posedge clk);
        $display("  7) [Mode 11 & #11] 3-펄스 MTI + 2.25 OS-CFAR 포착 : 클러터 PE[0]=%0d, 표적 PE[1]=%0d, CFAR_DET[1:0]=%b",
                 pe_rd_mti_bus[0], pe_rd_mti_bus[1], cfar_det_flags[1:0]);

        // [테스트 5] T/R 소자 결함 자가 치유(Self-Healing) 비트마스크 격리 검증
        op_mode           = 2'b00;
        tr_fault_masks[0] = 72'h0000_0000_0000_0000_FF; // PE[0] 하위 8개 T/R 소자 고장 주입
        repeat (7) @(posedge clk);
        $display("  8) [고도화 #12] PE[0] 8소자 고장 자가 치유 격리   : 빔 합산=%0d (기대값: +4600), lpi_tx_en[0][7:0]=0x%02X",
                 array_beam_sum, lpi_tx_en[0][7:0]);
        tr_fault_masks[0] = 72'd0;

        // [테스트 6] 2.25 바닥 경계 침범 인터록 및 1클럭 Zeroize 소거 검증
        dist_sq_in = 32'd4000;
        repeat (3) @(posedge clk);
        $display("  9) 바닥 경계 침범 시 LPI 송신 강제 차단           : pass=%b, lpi_tx_en[0]=0x%018X",
                 safety_envelope_pass, lpi_tx_en[0]);

        zeroize_trig = 1'b1;
        @(posedge clk);
        #1;
        $display(" 10) Zeroize 트리거 직후 출력 레지스터 상태        : array_beam_sum=%0d, cfar_det_flags=0x%016X, valid_out=%b",
                 array_beam_sum, cfar_det_flags, valid_out);

        $finish;
    end

endmodule
