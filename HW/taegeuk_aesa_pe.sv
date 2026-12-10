// =============================================================================
// File        : taegeuk_aesa_pe.sv
// Description : Multi-Mode Zero-MUL Processing Element (PE) for 72-Element Tile
//               - 3-Stage Pipelined Architecture for 500 MHz (2.0 ns) Timing
//               - Mode 00: Spatial AESA Beamforming & LPI Zero-Trit Gating
//               - Mode 01: Wideband Ternary Complementary Pulse Compression
//               - Mode 10: 72-Pulse Zero-MUL Doppler Filter Bank (MTD)
//               - Mode 11: Bit-Shift 3-Pulse MTI Clutter Canceller
//               - Enhanced: 72-bit T/R Fault Self-Healing & DRFM Pulse Agility
// =============================================================================

`timescale 1ns / 1ps

module taegeuk_aesa_pe #(
    parameter int TRITS_PER_TILE   = 72,
    parameter int SYMBOLS_PER_TILE = 8
) (
    input logic clk,
    input logic rst_n,
    input logic valid_in,
    input logic zeroize_trig,
    input logic cancel_mode_rho,

    // [고도화 #10] DRFM 기만 재밍 무력화용 펄스 간 극성 민첩성 신호 (1-bit)
    input logic pulse_agility_pol,

    // [고도화 #12] T/R 소자 하드웨어 고장 자가 치유 마스크 (1: 고장 소자 강제 격리)
    input logic [71:0] tr_fault_mask,

    // [연산 모드 선택] 2'b00: 빔포밍 | 2'b01: 펄스압축 | 2'b10: 도플러MTD | 2'b11: 3-펄스MTI
    input logic [1:0] op_mode,

    // 암호화 타일 (공간 조향 코드 / 3진 상보 코드 / 3진 도플러 기저 공용) & 세션키
    input logic [127:0] enc_echo_tile,
    input logic [119:0] session_key,

    // 공간 빔포밍용 8-bit 가중치 (Mode 00)
    input logic signed [7:0] steering_weights[TRITS_PER_TILE],

    // 거리 펄스 압축(72샘플) 및 도플러 MTD(72펄스) 공용 16-bit 수신 데이터 (Mode 01/10)
    input logic signed [15:0] rx_samples[TRITS_PER_TILE],

    // 3-펄스 MTI 클러터 제거용 연속 3펄스 입력 (Mode 11)
    input logic signed [23:0] mti_p0,
    input logic signed [23:0] mti_p1,
    input logic signed [23:0] mti_p2,

    // 출력 포트: 공간 빔포밍 합산(16-bit) 및 거리·도플러·MTI 광역 누산 출력(24-bit)
    output logic signed [15:0] pe_partial_sum,
    output logic signed [23:0] pe_rd_mti_out,
    output logic        [71:0] pe_tx_en,
    output logic        [71:0] pe_phase_inv
);

    localparam logic [29:0] MASK30 = 30'h3FFF_FFFF;
    // -------------------------------------------------------------------------
    // [함수 1] 15비트 슈퍼심볼 -> 3개의 Base-27 심볼 무곱셈 분해 (0..19682 전 범위 무오차)
    // -------------------------------------------------------------------------
    function automatic void unpack_15bit_csd(input logic [14:0] x_sym, output logic [4:0] b0,
                                             output logic [4:0] b1, output logic [4:0] b2);
        logic [31:0] x32, x_mul_23015, rem, rem_mul_38837, b0_wide;
        logic [4:0] q2, q1;
        begin
            x32 = {17'd0, x_sym};
            x_mul_23015 = (x32 << 14) + (x32 << 13) - (x32 << 10) - (x32 << 9)
                        - (x32 << 5)  + (x32 << 2)  + (x32 << 1)  + x32;
            q2 = x_mul_23015[28:24];
            rem = x32 - (({27'd0, q2} << 9) + ({27'd0, q2} << 7) + ({27'd0, q2} << 6)
                       + ({27'd0, q2} << 4) + ({27'd0, q2} << 3) + {27'd0, q2});
            if (rem >= 32'd729) begin
                q2  = q2 + 5'd1;
                rem = rem - 32'd729;
            end

            rem_mul_38837 = (rem << 15) + (rem << 12) + (rem << 11)
                          - (rem << 6)  - (rem << 3)  - (rem << 2) + (rem << 1);
            q1 = rem_mul_38837[24:20];
            b0_wide = rem - (({27'd0, q1} << 4) + ({27'd0, q1} << 3) + ({27'd0, q1} << 1) + {27'd0, q1});
            if (b0_wide >= 32'd27) begin
                q1      = q1 + 5'd1;
                b0_wide = b0_wide - 32'd27;
            end

            b2 = q2;
            b1 = q1;
            b0 = b0_wide[4:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // [함수 2] Base-27 심볼 (0..26) -> 3개의 3진 디지트 {0, 1, 2} 상수 시간 분해
    // -------------------------------------------------------------------------
    function automatic void decode_base27_digits(input logic [4:0] sym, output logic [1:0] d1,
                                                 output logic [1:0] d2, output logic [1:0] d3);
        logic [11:0] s12, mul57, rem3, mul11;
        logic [1:0] q3, q2;
        logic [3:0] d1_wide;
        begin
            s12     = {7'd0, sym};
            mul57   = (s12 << 5) + (s12 << 4) + (s12 << 3) + s12; // sym * 57
            q3      = mul57[10:9];
            rem3    = s12 - (({10'd0, q3} << 3) + {10'd0, q3});

            mul11   = (rem3 << 3) + (rem3 << 1) + rem3; // rem3 * 11
            q2      = mul11[6:5];

            d3      = q3;
            d2      = q2;
            d1_wide = rem3[3:0] - (({2'd0, q2} << 1) + {2'd0, q2});
            d1      = d1_wide[1:0];
        end
    endfunction
    // =========================================================================
    // [Stage 1] 입력 암호문·제어 레지스터 적재 및 1클럭 물리 소거(Zeroize)
    // =========================================================================
    logic [127:0] reg_enc_tile;
    logic [119:0] reg_key;
    logic         reg_rho_override;
    logic         reg_agility_pol;
    logic [ 71:0] reg_fault_mask;
    logic [  1:0] reg_op_mode;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n || zeroize_trig) begin
            reg_enc_tile     <= 128'd0;
            reg_key          <= 120'd0;
            reg_rho_override <= 1'b0;
            reg_agility_pol  <= 1'b0;
            reg_fault_mask   <= 72'd0;
            reg_op_mode      <= 2'b00;
        end else if (valid_in) begin
            reg_enc_tile     <= enc_echo_tile;
            reg_key          <= session_key;
            reg_rho_override <= cancel_mode_rho;
            reg_agility_pol  <= pulse_agility_pol;
            reg_fault_mask   <= tr_fault_mask;
            reg_op_mode      <= op_mode;
        end
    end
    // =========================================================================
    // [Stage 2] 4위상팔 역확산 + 8개 CSD 디코더 + 결함 격리 & DRFM 극성 파이프라인
    // =========================================================================
    logic [119:0] c_120, plain_120;
    logic [29:0] w_d, x_d, y_d, z_d, w, x, y, z;
    logic               final_rho;
    logic signed [ 7:0] comb_signed_w [TRITS_PER_TILE];
    logic signed [15:0] comb_signed_s [TRITS_PER_TILE];
    logic        [71:0] comb_is_active;
    logic        [71:0] comb_tx_en;
    logic        [71:0] comb_phase_inv;
    logic signed [23:0] comb_mti_val;

    always_comb begin
        // DRFM 기만 재밍 무력화용 펄스 간 극성 반전(reg_agility_pol) 0-클럭 XOR 결합
        final_rho    = reg_enc_tile[127] ^ reg_rho_override ^ reg_agility_pol;
        c_120        = reg_enc_tile[119:0] ^ reg_key;

        w_d          = c_120[29:0];
        x_d          = c_120[59:30];
        y_d          = c_120[89:60];
        z_d          = c_120[119:90];

        // 4위상팔 역회전-XOR 확산 복원
        z            = z_d ^ ((w_d << 5) & MASK30) ^ (w_d >> 25);
        y            = y_d ^ ((z << 13) & MASK30) ^ (z >> 17);
        x            = x_d ^ ((y << 11) & MASK30) ^ (y >> 19);
        w            = w_d ^ ((x << 7) & MASK30) ^ (x >> 23);

        plain_120    = {z, y, x, w};

        // 비트 시프트 전용 3-펄스 MTI 클러터 소거기: P2 - 2*P1 + P0
        comb_mti_val = mti_p2 - (mti_p1 <<< 1) + mti_p0;

        for (int blk = 0; blk < SYMBOLS_PER_TILE; blk++) begin
            logic [14:0] x_sym;
            logic [ 4:0] b27_arr[0:2];
            x_sym = plain_120[blk*15+:15];
            unpack_15bit_csd(x_sym, b27_arr[0], b27_arr[1], b27_arr[2]);

            for (int i = 0; i < 3; i++) begin
                logic [1:0] digits[0:2];
                decode_base27_digits(b27_arr[i], digits[0], digits[1], digits[2]);

                for (int j = 0; j < 3; j++) begin
                    int         trit_pos;
                    logic [1:0] d;
                    logic is_healthy, is_active, neg_bit, eff_neg;
                    logic signed [7:0] w_val;
                    logic signed [15:0] s_val;

                    trit_pos = blk * 9 + i * 3 + j;
                    d = digits[j];

                    // T/R 소자 결함 비트마스크가 1이면 즉시 하드웨어 격리 (Stuck-at-0 우회)
                    is_healthy = !reg_fault_mask[trit_pos];
                    is_active = (d != 2'd1) && is_healthy;
                    neg_bit = (d == 2'd0);
                    eff_neg = neg_bit ^ final_rho;

                    comb_is_active[trit_pos] = is_active;
                    comb_tx_en[trit_pos]     = (reg_op_mode == 2'b00) ? is_active : 1'b0;
                    comb_phase_inv[trit_pos] = eff_neg;

                    w_val = steering_weights[trit_pos];
                    comb_signed_w[trit_pos] = eff_neg ? -w_val : w_val;

                    s_val = rx_samples[trit_pos];
                    comb_signed_s[trit_pos] = eff_neg ? -s_val : s_val;
                end
            end
        end
    end

    logic signed [ 7:0] s2_signed_w   [TRITS_PER_TILE];
    logic signed [15:0] s2_signed_s   [TRITS_PER_TILE];
    logic        [71:0] s2_is_active;
    logic        [71:0] s2_tx_en;
    logic        [71:0] s2_phase_inv;
    logic signed [23:0] s2_mti_val;
    logic        [ 1:0] s2_op_mode;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n || zeroize_trig) begin
            s2_is_active <= 72'd0;
            s2_tx_en     <= 72'd0;
            s2_phase_inv <= 72'd0;
            s2_mti_val   <= 24'sd0;
            s2_op_mode   <= 2'b00;
            for (int k = 0; k < TRITS_PER_TILE; k++) begin
                s2_signed_w[k] <= 8'sd0;
                s2_signed_s[k] <= 16'sd0;
            end
        end else begin
            s2_is_active <= comb_is_active;
            s2_tx_en     <= comb_tx_en;
            s2_phase_inv <= comb_phase_inv;
            s2_mti_val   <= comb_mti_val;
            s2_op_mode   <= reg_op_mode;
            for (int k = 0; k < TRITS_PER_TILE; k++) begin
                s2_signed_w[k] <= comb_signed_w[k];
                s2_signed_s[k] <= comb_signed_s[k];
            end
        end
    end
    // =========================================================================
    // [Stage 3] 72트릿 트리 가산기 누산 및 모드별 다중화 출력 레지스터
    // =========================================================================
    logic signed [15:0] comb_beam_sum;
    logic signed [23:0] comb_rd_sum;

    always_comb begin
        comb_beam_sum = 16'sd0;
        comb_rd_sum   = 24'sd0;

        for (int k = 0; k < TRITS_PER_TILE; k++) begin
            if (s2_is_active[k]) begin
                comb_beam_sum = comb_beam_sum + {{8{s2_signed_w[k][7]}}, s2_signed_w[k]};
                comb_rd_sum   = comb_rd_sum   + {{8{s2_signed_s[k][15]}}, s2_signed_s[k]};
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n || zeroize_trig) begin
            pe_partial_sum <= 16'sd0;
            pe_rd_mti_out  <= 24'sd0;
            pe_tx_en       <= 72'd0;
            pe_phase_inv   <= 72'd0;
        end else begin
            pe_partial_sum <= (s2_op_mode == 2'b00) ? comb_beam_sum : 16'sd0;
            pe_rd_mti_out  <= (s2_op_mode == 2'b11) ? s2_mti_val : comb_rd_sum;
            pe_tx_en       <= s2_tx_en;
            pe_phase_inv   <= s2_phase_inv;
        end
    end

endmodule
