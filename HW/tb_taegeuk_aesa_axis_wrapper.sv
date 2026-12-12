// =============================================================================
// File        : tb_taegeuk_aesa_axis_wrapper.sv
// Description : Verilator Testbench for `taegeuk_aesa_axis_wrapper`
//               Verifies:
//                 1) 512-bit AXI4-Stream 16-Beat Packet Streaming (64 x 128-bit)
//                 2) Master AXI4-Stream Result Handshake & Beam Sum (+4608)
//                 3) 1-Clock Polarity Inversion via Sideband Control (-4608)
//                 4) DRFM Pulse-to-Pulse Polarity Agility & T/R Fault Self-Healing
//                 5) 2.25 Floor-Boundary Safety Interlock & Emergency Zeroize
// =============================================================================

`timescale 1ns / 1ps

module tb_taegeuk_aesa_axis_wrapper;

    localparam int NUM_PES = 64;
    localparam int TRITS_PER_TILE = 72;
    localparam logic [29:0] MASK30 = 30'h3FFF_FFFF;

    logic         aclk;
    logic         aresetn;

    // Sideband 제어 신호
    logic         ctrl_zeroize_trig;
    logic         ctrl_cancel_mode_rho;
    logic         ctrl_pulse_agility_pol;
    logic [  1:0] ctrl_op_mode;
    logic [ 31:0] ctrl_dist_sq;
    logic [ 31:0] ctrl_r_floor_sq;
    logic [119:0] base_session_key;
    logic [ 71:0] ctrl_fault_masks       [NUM_PES];

    // AXI4-Stream Slave (입력)
    logic [511:0] s_axis_tdata;
    logic         s_axis_tvalid;
    logic         s_axis_tlast;
    logic         s_axis_tready;

    // AXI4-Stream Master (출력)
    logic [ 63:0] m_axis_tdata;
    logic         m_axis_tvalid;
    logic         m_axis_tlast;
    logic         m_axis_tready;

    // RF T/R 하드웨어 출력
    logic [ 71:0] rf_lpi_tx_en           [NUM_PES];
    logic [ 71:0] rf_lpi_phase_inv       [NUM_PES];

    // 500 MHz 클럭 생성 (주기 2ns)
    initial aclk = 1'b0;
    always #1 aclk = ~aclk;

    // DUT 인스턴스화
    taegeuk_aesa_axis_wrapper #(
        .NUM_PES       (NUM_PES),
        .TRITS_PER_TILE(TRITS_PER_TILE)
    ) dut (
        .aclk                  (aclk),
        .aresetn               (aresetn),
        .ctrl_zeroize_trig     (ctrl_zeroize_trig),
        .ctrl_cancel_mode_rho  (ctrl_cancel_mode_rho),
        .ctrl_pulse_agility_pol(ctrl_pulse_agility_pol),
        .ctrl_op_mode          (ctrl_op_mode),
        .ctrl_dist_sq          (ctrl_dist_sq),
        .ctrl_r_floor_sq       (ctrl_r_floor_sq),
        .base_session_key      (base_session_key),
        .ctrl_fault_masks      (ctrl_fault_masks),
        .s_axis_tdata          (s_axis_tdata),
        .s_axis_tvalid         (s_axis_tvalid),
        .s_axis_tlast          (s_axis_tlast),
        .s_axis_tready         (s_axis_tready),
        .m_axis_tdata          (m_axis_tdata),
        .m_axis_tvalid         (m_axis_tvalid),
        .m_axis_tlast          (m_axis_tlast),
        .m_axis_tready         (m_axis_tready),
        .rf_lpi_tx_en          (rf_lpi_tx_en),
        .rf_lpi_phase_inv      (rf_lpi_phase_inv)
    );

    // 72트릿(All +1) 4위상팔 암호화 생성 헬퍼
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

    // 16 Beat(512-bit/beat = 64 타일) AXI4-Stream 패킷 전송 태스크
    task automatic send_64_tiles_axis(input logic [119:0] mast_key);
        logic [127:0] t0, t1, t2, t3;
        begin
            for (int beat = 0; beat < 16; beat++) begin
                t0 = make_encrypted_all_pos_tile(mast_key + 120'(beat * 4 + 0));
                t1 = make_encrypted_all_pos_tile(mast_key + 120'(beat * 4 + 1));
                t2 = make_encrypted_all_pos_tile(mast_key + 120'(beat * 4 + 2));
                t3 = make_encrypted_all_pos_tile(mast_key + 120'(beat * 4 + 3));

                @(posedge aclk);
                #0.1;
                s_axis_tdata  = {t3, t2, t1, t0};
                s_axis_tvalid = 1'b1;
                s_axis_tlast  = (beat == 15);
            end
            @(posedge aclk);
            #0.1;
            s_axis_tvalid = 1'b0;
            s_axis_tlast  = 1'b0;
            s_axis_tdata  = 512'd0;
        end
    endtask

    logic signed [31:0] rx_sum_pos;
    logic signed [31:0] tx_sum_neg;
    logic signed [31:0] agile_sum;
    logic signed [31:0] fault_healed_sum;

    initial begin
        aresetn                = 1'b0;
        ctrl_zeroize_trig      = 1'b0;
        ctrl_cancel_mode_rho   = 1'b0;
        ctrl_pulse_agility_pol = 1'b0;
        ctrl_op_mode           = 2'b00;
        ctrl_dist_sq           = 32'd10000;  // 2.25 경계 활성 구간 (6400 <= 10000 <= 32400)
        ctrl_r_floor_sq        = 32'd6400;
        base_session_key       = 120'hA5A5_1234_5678_9ABC_DEF0_0F1E_2D3C;

        for (int p = 0; p < NUM_PES; p++) begin
            ctrl_fault_masks[p] = 72'd0;
        end

        s_axis_tdata  = 512'd0;
        s_axis_tvalid = 1'b0;
        s_axis_tlast  = 1'b0;
        m_axis_tready = 1'b1;

        repeat (4) @(posedge aclk);
        aresetn = 1'b1;
        @(posedge aclk);

        $display("=== [AXI4-Stream Wrapper 검증 결과: taegeuk_aesa_axis_wrapper] ===");

        // [테스트 1] 16-Beat AXI4-Stream 스트리밍 전송 -> 정방향(rho=+1) 빔 합산 수신
        ctrl_cancel_mode_rho = 1'b0;
        send_64_tiles_axis(base_session_key);

        wait (m_axis_tvalid == 1'b1);
        #0.1;  // 핸드셰이크가 일어나는 현재 클럭 주기 내에서 샘플링
        rx_sum_pos = signed'(m_axis_tdata[31:0]);
        $display("  1) AXI-Stream 16-Beat 적재 & 빔 합산(rho=+1) : %0d (기대값: +4608)",
                 rx_sum_pos);
        $display(
            "  2) Master AXI 패킷 플래그 (tlast, pass, edge) : tlast=%b, pass=%b, edge=%b (기대값: 1, 1, 1)",
            m_axis_tlast, m_axis_tdata[32], m_axis_tdata[33]);
        $display("  3) Tile[0] RF LPI 송신 인에이블 마스크       : 0x%018X",
                 rf_lpi_tx_en[0]);

        // [테스트 2] 동일 스트리밍 데이터에 대해 Sideband 역위상(rho=-1) 전환 검증
        ctrl_cancel_mode_rho = 1'b1;
        send_64_tiles_axis(base_session_key);

        wait (m_axis_tvalid == 1'b1);
        @(posedge aclk);
        #0.1;
        tx_sum_neg = signed'(m_axis_tdata[31:0]);
        $display("  4) AXI-Stream 역위상 상쇄 간섭(rho=-1) 합산  : %0d (기대값: -4608)",
                 tx_sum_neg);
        $display(
            "  5) 정방향 + 역위상 중첩 잔류 에너지 합      : %0d (완전 상쇄 검증)",
            rx_sum_pos + tx_sum_neg);
        ctrl_cancel_mode_rho   = 1'b0;

        // [테스트 3] DRFM 기만 재밍 차단용 펄스 간 극성 민첩성(pulse_agility_pol=1) 검증
        ctrl_pulse_agility_pol = 1'b1;
        send_64_tiles_axis(base_session_key);

        wait (m_axis_tvalid == 1'b1);
        @(posedge aclk);
        #0.1;
        agile_sum = signed'(m_axis_tdata[31:0]);
        $display(
            "  6) DRFM 극성 민첩성 전환(pol=1) 빔 합산 결과  : %0d (기대값: -4608, 즉각 반전)",
            agile_sum);
        ctrl_pulse_agility_pol = 1'b0;

        // [테스트 4] PE[0] 하위 8개 T/R 소자 고장 마스크 주입 -> 하드웨어 자동 격리 검증
        ctrl_fault_masks[0] = 72'h0000_0000_0000_0000_FF;
        send_64_tiles_axis(base_session_key);

        wait (m_axis_tvalid == 1'b1);
        @(posedge aclk);
        #0.1;
        fault_healed_sum = signed'(m_axis_tdata[31:0]);
        $display(
            "  7) PE[0] 8소자 고장 자가 치유 격리 후 빔 합산 : %0d (기대값: +4600), rf_lpi_tx_en[0]=0x%018X",
            fault_healed_sum, rf_lpi_tx_en[0]);
        ctrl_fault_masks[0] = 72'd0;

        // [테스트 5] 2.25 바닥 경계 침범 시 RF 송신 즉시 차단 검증
        ctrl_dist_sq = 32'd4000;
        repeat (3) @(posedge aclk);
        #0.1;
        $display(
            "  8) 바닥 경계 침범 시 RF LPI 송신 강제 차단    : rf_lpi_tx_en[0]=0x%018X (기대값: 0x0)",
            rf_lpi_tx_en[0]);

        // [테스트 6] 긴급 Zeroize 트리거 인가 후 1클럭 물리 소거 검증
        ctrl_zeroize_trig = 1'b1;
        @(posedge aclk);
        #0.1;
        $display(
            "  9) Zeroize 트리거 직후 AXI-Stream 출력 상태  : m_axis_tvalid=%b, m_axis_tdata=0x%016X (완전 소거)",
            m_axis_tvalid, m_axis_tdata);

        $finish;
    end

endmodule
