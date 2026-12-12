// =============================================================================
// File        : taegeuk_aesa_64pe_top.sv
// Description : Top-Level 64-PE Multi-Mode Zero-MUL AESA Radar & Plasma RF Core
//               - Exact 7-Clock (14 ns @ 500 MHz) Synchronized Pipeline Latency
//               - Dual-Path Safety & Causality:
//                   * Physical RF Gate (`lpi_tx_en`): 1-Clock Real-Time Interlock
//                   * Packet Flags (`safety_envelope_pass`): 7-Clock Causal Alignment
//               - Mode 00: 4,608-Element Spatial Beamforming & LPI Gating
//               - Mode 01: Wideband Ternary Complementary Pulse Compression
//               - Mode 10: 72-Pulse Zero-MUL Doppler Filter Bank (MTD)
//               - Mode 11: Bit-Shift 3-Pulse MTI Clutter Canceller
//               - Enhanced: 64-Ch 2.25(9/4) Zero-MUL OS-CFAR Detector & Fault Mask
// =============================================================================

`timescale 1ns / 1ps

module taegeuk_aesa_64pe_top #(
    parameter int NUM_PES          = 64,
    parameter int TRITS_PER_TILE   = 72,
    parameter int SYMBOLS_PER_TILE = 8
) (
    input logic clk,
    input logic rst_n,
    input logic valid_in,
    input logic zeroize_trig,

    // [제어 모드] 0: 수신 상관 추적(+1), 1: 180도 역위상 재밍/난류 상쇄 간섭(-1)
    input logic cancel_mode_rho,

    // [고도화 #10] DRFM 기만 재밍 무력화용 펄스 간 극성 민첩성 (1-bit)
    input logic pulse_agility_pol,

    // [다중 연산 모드] 2'b00: 빔포밍 | 2'b01: 펄스압축 | 2'b10: 도플러MTD | 2'b11: 3-펄스MTI
    input logic [1:0] op_mode,

    // [입력 데이터] 64개 서브어레이 타일(총 4,608소자) 암호화 블록, 세션키, 결함 마스크
    input logic        [127:0] enc_echo_tiles  [NUM_PES],
    input logic        [119:0] session_keys    [NUM_PES],
    input logic        [ 71:0] tr_fault_masks  [NUM_PES],
    input logic signed [  7:0] steering_weights[NUM_PES][TRITS_PER_TILE],

    // [신규 확장 입력] 거리 펄스 압축 / 도플러 MTD 수신 샘플 & 3-펄스 MTI 입력
    input logic signed [15:0] rx_samples[NUM_PES][TRITS_PER_TILE],
    input logic signed [23:0] mti_p0    [NUM_PES],
    input logic signed [23:0] mti_p1    [NUM_PES],
    input logic signed [23:0] mti_p2    [NUM_PES],

    // [2.25 경계 필터 & OS-CFAR 입력]
    input logic [31:0] dist_sq_in,
    input logic [31:0] r_floor_sq_in,
    input logic [23:0] cfar_noise_est[NUM_PES],

    // [출력 결과] 빔포밍 합산, 64채널 MTI/도플러 버스, CFAR 포착 플래그, 안전 인터록
    output logic               valid_out,
    output logic signed [31:0] array_beam_sum,
    output logic signed [23:0] pe_rd_mti_bus       [NUM_PES],
    output logic        [63:0] cfar_det_flags,
    output logic               safety_envelope_pass,
    output logic               edge_active_zone,
    output logic        [71:0] lpi_tx_en           [NUM_PES],
    output logic        [71:0] lpi_phase_inv       [NUM_PES]
);

    logic        [ 7:0] pipe_valid;
    logic        [ 5:0] pipe_pass_sr;
    logic        [ 5:0] pipe_edge_sr;
    logic signed [15:0] pe_partial_sum  [NUM_PES];
    logic signed [23:0] pe_rd_mti_wire  [NUM_PES];
    logic        [71:0] pe_tx_en_wire   [NUM_PES];
    logic        [71:0] pe_phase_wire   [NUM_PES];

    // 4-Stage 트리 가산기 파이프라인 레지스터 (Cycles 4 ~ 7)
    logic signed [19:0] tree_lvl1       [   0:15];
    logic signed [23:0] tree_lvl2       [    0:3];
    logic signed [31:0] tree_lvl3_sum;

    // Mode 01/10/11 시공간 좌표 통일용 파이프라인 레지스터 (Cycles 4 ~ 6)
    logic signed [23:0] mti_pipe_s4     [NUM_PES];
    logic signed [23:0] mti_pipe_s5     [NUM_PES];
    logic signed [23:0] mti_pipe_s6     [NUM_PES];

    // -------------------------------------------------------------------------
    // [블록 1] STAP 2.25(9/4) 바닥 경계 동역학 안전 포락선 및 클러터 필터
    // -------------------------------------------------------------------------
    logic        [33:0] r_limit_sq_comb;
    logic pass_comb, edge_comb;

    always_comb begin
        r_limit_sq_comb = ({2'd0, r_floor_sq_in} << 2)
                        + {2'd0, r_floor_sq_in}
                        + ({2'd0, r_floor_sq_in} >> 4);

        if (dist_sq_in < r_floor_sq_in) begin
            pass_comb = 1'b0;
            edge_comb = 1'b0;
        end else if ({2'd0, dist_sq_in} <= r_limit_sq_comb) begin
            pass_comb = 1'b1;
            edge_comb = 1'b1;
        end else begin
            pass_comb = 1'b1;
            edge_comb = 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // [블록 2] 64개 다중 모드 PE 코어 병렬 인스턴스화 (Cycles 1 ~ 3)
    // -------------------------------------------------------------------------
    genvar pe_idx;
    generate
        for (pe_idx = 0; pe_idx < NUM_PES; pe_idx++) begin : GEN_PE_ARRAY
            taegeuk_aesa_pe #(
                .TRITS_PER_TILE  (TRITS_PER_TILE),
                .SYMBOLS_PER_TILE(SYMBOLS_PER_TILE)
            ) u_pe (
                .clk              (clk),
                .rst_n            (rst_n),
                .valid_in         (valid_in),
                .zeroize_trig     (zeroize_trig),
                .cancel_mode_rho  (cancel_mode_rho),
                .pulse_agility_pol(pulse_agility_pol),
                .tr_fault_mask    (tr_fault_masks[pe_idx]),
                .op_mode          (op_mode),
                .enc_echo_tile    (enc_echo_tiles[pe_idx]),
                .session_key      (session_keys[pe_idx]),
                .steering_weights (steering_weights[pe_idx]),
                .rx_samples       (rx_samples[pe_idx]),
                .mti_p0           (mti_p0[pe_idx]),
                .mti_p1           (mti_p1[pe_idx]),
                .mti_p2           (mti_p2[pe_idx]),
                .pe_partial_sum   (pe_partial_sum[pe_idx]),
                .pe_rd_mti_out    (pe_rd_mti_wire[pe_idx]),
                .pe_tx_en         (pe_tx_en_wire[pe_idx]),
                .pe_phase_inv     (pe_phase_wire[pe_idx])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // [블록 3] 64-PE 4단 트리 가산기 & 전 모드 7-클럭 시공간 동기화 엔진 (Cycles 4 ~ 7)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n || zeroize_trig) begin
            pipe_valid           <= 8'd0;
            pipe_pass_sr         <= 6'd0;
            pipe_edge_sr         <= 6'd0;
            valid_out            <= 1'b0;
            tree_lvl3_sum        <= 32'sd0;
            array_beam_sum       <= 32'sd0;
            cfar_det_flags       <= 64'd0;
            safety_envelope_pass <= 1'b0;
            edge_active_zone     <= 1'b0;
            for (int k = 0; k < 16; k++) tree_lvl1[k] <= 20'sd0;
            for (int k = 0; k < 4; k++) tree_lvl2[k] <= 24'sd0;
            for (int p = 0; p < NUM_PES; p++) begin
                mti_pipe_s4[p]   <= 24'sd0;
                mti_pipe_s5[p]   <= 24'sd0;
                mti_pipe_s6[p]   <= 24'sd0;
                pe_rd_mti_bus[p] <= 24'sd0;
                lpi_tx_en[p]     <= 72'd0;
                lpi_phase_inv[p] <= 72'd0;
            end
        end else begin
            // valid_in=1일 때만 안전 상태 진입, valid_in=0일 때는 Fail-Safe(0) 시프트
            pipe_valid   <= {pipe_valid[6:0], valid_in};
            pipe_pass_sr <= {pipe_pass_sr[4:0], (valid_in && pass_comb)};
            pipe_edge_sr <= {pipe_edge_sr[4:0], (valid_in && edge_comb)};

            // Cycle 4: Mode 00 트리 1단
            for (int g = 0; g < 16; g++) begin
                tree_lvl1[g] <= {{4{pe_partial_sum[g*4][15]}},   pe_partial_sum[g*4]}
                              + {{4{pe_partial_sum[g*4+1][15]}}, pe_partial_sum[g*4+1]}
                              + {{4{pe_partial_sum[g*4+2][15]}}, pe_partial_sum[g*4+2]}
                              + {{4{pe_partial_sum[g*4+3][15]}}, pe_partial_sum[g*4+3]};
            end

            // Cycle 5: Mode 00 트리 2단
            for (int g = 0; g < 4; g++) begin
                tree_lvl2[g] <= {{4{tree_lvl1[g*4][19]}},   tree_lvl1[g*4]}
                              + {{4{tree_lvl1[g*4+1][19]}}, tree_lvl1[g*4+1]}
                              + {{4{tree_lvl1[g*4+2][19]}}, tree_lvl1[g*4+2]}
                              + {{4{tree_lvl1[g*4+3][19]}}, tree_lvl1[g*4+3]};
            end

            // Cycle 6: Mode 00 트리 3단
            tree_lvl3_sum <= {{8{tree_lvl2[0][23]}}, tree_lvl2[0]}
                           + {{8{tree_lvl2[1][23]}}, tree_lvl2[1]}
                           + {{8{tree_lvl2[2][23]}}, tree_lvl2[2]}
                           + {{8{tree_lvl2[3][23]}}, tree_lvl2[3]};

            // Cycle 7: 전 모드 통합 출력 인터페이스 (파이프라인 스톨 없는 무손실 500 MHz 수렴)
            array_beam_sum <= tree_lvl3_sum;
            valid_out <= pipe_valid[5];
            safety_envelope_pass <= pipe_pass_sr[5];
            edge_active_zone <= pipe_edge_sr[5];

            for (int p = 0; p < NUM_PES; p++) begin
                logic [23:0] abs_rd_val;
                logic [26:0] thresh_9_4;

                mti_pipe_s4[p]   <= pe_rd_mti_wire[p];
                mti_pipe_s5[p]   <= mti_pipe_s4[p];
                mti_pipe_s6[p]   <= mti_pipe_s5[p];
                pe_rd_mti_bus[p] <= mti_pipe_s6[p];

                // [물리 불변 계층] 실시간 1클럭(2 ns) 즉각 차단 유지
                lpi_tx_en[p]     <= pass_comb ? pe_tx_en_wire[p] : 72'd0;
                lpi_phase_inv[p] <= pe_phase_wire[p];

                // [정보 관측 계층] 정렬된 데이터(mti_pipe_s6)와 정렬된 안전 상태(pipe_pass_sr[5]) 결합
                abs_rd_val = mti_pipe_s6[p][23] ? (-mti_pipe_s6[p]) : mti_pipe_s6[p];
                thresh_9_4 = (({3'd0, cfar_noise_est[p]} << 3) + {3'd0, cfar_noise_est[p]}) >> 2;
                cfar_det_flags[p] <= ({3'd0, abs_rd_val} > thresh_9_4) && pipe_pass_sr[5];
            end
        end
    end

endmodule
