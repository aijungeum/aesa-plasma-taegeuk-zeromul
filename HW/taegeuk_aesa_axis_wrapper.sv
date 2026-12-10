// =============================================================================
// File        : taegeuk_aesa_axis_wrapper.sv
// Description : 512-bit AXI4-Stream & Control Wrapper for `taegeuk_aesa_64pe_top`
//               - Streams 64 x 128-bit Encrypted Tiles over 16 Beats (512-bit/beat)
//               - Zero-Latency Polarity Inversion (`cancel_mode_rho`) & DRFM Agility
//               - Hardware Fault Mask Isolation & Packed AXI4-Stream Master Output
// =============================================================================

`timescale 1ns / 1ps

module taegeuk_aesa_axis_wrapper #(
    parameter int NUM_PES        = 64,
    parameter int TRITS_PER_TILE = 72
) (
    input logic aclk,
    input logic aresetn,

    // [제어 Sideband / AXI4-Lite 레지스터 직결 신호]
    input logic         ctrl_zeroize_trig,       // 1클럭 물리 소거 트리거
    input logic         ctrl_cancel_mode_rho,    // 1클럭 역위상 전환 (+1 <-> -1)
    input logic         ctrl_pulse_agility_pol,  // DRFM 기만 재밍 차단 극성 시드
    input logic [  1:0] ctrl_op_mode,            // 00:빔포밍 | 01:펄스압축 | 10:MTD | 11:MTI
    input logic [ 31:0] ctrl_dist_sq,            // 2.25 안전 포락선 현재 거리 제곱
    input logic [ 31:0] ctrl_r_floor_sq,         // 2.25 바닥 경계 임계 제곱값
    input logic [119:0] base_session_key,        // 마스터 세션키 (PE별 오프셋 자동 파생)
    input logic [ 71:0] ctrl_fault_masks[NUM_PES], // 64-PE T/R 결함 자가 치유 마스크

    // [AXI4-Stream Slave 입력: 512-bit 버스 = 클럭당 4개 128-bit 타일 수신]
    input  logic [511:0] s_axis_tdata,
    input  logic         s_axis_tvalid,
    input  logic         s_axis_tlast,
    output logic         s_axis_tready,

    // [AXI4-Stream Master 출력: 64-bit 결과 패킷 (빔 합산 + 안전 인터록 플래그)]
    output logic [63:0] m_axis_tdata,
    output logic        m_axis_tvalid,
    output logic        m_axis_tlast,
    input  logic        m_axis_tready,

    // [RF T/R 모듈 직결 하드웨어 출력: LPI 전력 차단 & 위상 천이기 제어]
    output logic [71:0] rf_lpi_tx_en    [NUM_PES],
    output logic [71:0] rf_lpi_phase_inv[NUM_PES]
);

    // 16 비트(Beat) x 4 타일 = 64 타일 버퍼
    logic        [  3:0] beat_cnt;
    logic                core_valid_in;
    logic        [127:0] tile_buffer      [NUM_PES];
    logic        [119:0] derived_keys     [NUM_PES];
    logic signed [  7:0] default_weights  [NUM_PES] [TRITS_PER_TILE];
    logic signed [ 15:0] zero_rx_samples  [NUM_PES] [TRITS_PER_TILE];
    logic signed [ 23:0] zero_mti_bus     [NUM_PES];
    logic        [ 23:0] default_cfar_est [NUM_PES];

    // 코어 출력 와이어
    logic                core_valid_out;
    logic signed [ 31:0] core_beam_sum;
    logic signed [ 23:0] core_rd_mti_bus  [NUM_PES];
    logic        [ 63:0] core_cfar_flags;
    logic                core_safety_pass;
    logic                core_edge_zone;

    assign s_axis_tready = aresetn && !ctrl_zeroize_trig;

    // PE별 도메인 분리 세션키 파생 및 기본 가중치 배선
    genvar p, t;
    generate
        for (p = 0; p < NUM_PES; p++) begin : GEN_KEY_DERIVE
            assign derived_keys[p]     = base_session_key + 120'(p);
            assign zero_mti_bus[p]     = 24'sd0;
            assign default_cfar_est[p] = 24'd1000;
            for (t = 0; t < TRITS_PER_TILE; t++) begin : GEN_INIT_W
                assign default_weights[p][t] = 8'sd1;
                assign zero_rx_samples[p][t] = 16'sd0;
            end
        end
    endgenerate

    // AXI4-Stream 16-Beat 패킹 및 1클럭 물리 소거(Zeroize)
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn || ctrl_zeroize_trig) begin
            beat_cnt      <= 4'd0;
            core_valid_in <= 1'b0;
            for (int i = 0; i < NUM_PES; i++) begin
                tile_buffer[i] <= 128'd0;
            end
        end else begin
            core_valid_in <= 1'b0;
            if (s_axis_tvalid && s_axis_tready) begin
                tile_buffer[{beat_cnt, 2'd0}] <= s_axis_tdata[127:0];
                tile_buffer[{beat_cnt, 2'd1}] <= s_axis_tdata[255:128];
                tile_buffer[{beat_cnt, 2'd2}] <= s_axis_tdata[383:256];
                tile_buffer[{beat_cnt, 2'd3}] <= s_axis_tdata[511:384];

                if (s_axis_tlast || beat_cnt == 4'd15) begin
                    beat_cnt      <= 4'd0;
                    core_valid_in <= 1'b1;
                end else begin
                    beat_cnt <= beat_cnt + 4'd1;
                end
            end
        end
    end

    // 최상위 64-PE Zero-MUL 코어 인스턴스화
    taegeuk_aesa_64pe_top #(
        .NUM_PES       (NUM_PES),
        .TRITS_PER_TILE(TRITS_PER_TILE)
    ) u_taegeuk_core (
        .clk                 (aclk),
        .rst_n               (aresetn),
        .valid_in            (core_valid_in),
        .zeroize_trig        (ctrl_zeroize_trig),
        .cancel_mode_rho     (ctrl_cancel_mode_rho),
        .pulse_agility_pol   (ctrl_pulse_agility_pol),
        .op_mode             (ctrl_op_mode),
        .enc_echo_tiles      (tile_buffer),
        .session_keys        (derived_keys),
        .tr_fault_masks      (ctrl_fault_masks),
        .steering_weights    (default_weights),
        .rx_samples          (zero_rx_samples),
        .mti_p0              (zero_mti_bus),
        .mti_p1              (zero_mti_bus),
        .mti_p2              (zero_mti_bus),
        .dist_sq_in          (ctrl_dist_sq),
        .r_floor_sq_in       (ctrl_r_floor_sq),
        .cfar_noise_est      (default_cfar_est),
        .valid_out           (core_valid_out),
        .array_beam_sum      (core_beam_sum),
        .pe_rd_mti_bus       (core_rd_mti_bus),
        .cfar_det_flags      (core_cfar_flags),
        .safety_envelope_pass(core_safety_pass),
        .edge_active_zone    (core_edge_zone),
        .lpi_tx_en           (rf_lpi_tx_en),
        .lpi_phase_inv       (rf_lpi_phase_inv)
    );

    // AXI4-Stream Master 결과 출력 레지스터 (Backpressure 스키드 버퍼)
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn || ctrl_zeroize_trig) begin
            m_axis_tdata  <= 64'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
        end else if (core_valid_out) begin
            // [63:35]=0 | [34]=any_cfar_det | [33]=edge_active | [32]=safety_pass | [31:0]=array_beam_sum
            m_axis_tdata  <= {29'd0, (|core_cfar_flags), core_edge_zone, core_safety_pass, core_beam_sum};
            m_axis_tvalid <= 1'b1;
            m_axis_tlast  <= 1'b1;
        end else if (m_axis_tvalid && m_axis_tready) begin
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
        end
    end

endmodule
