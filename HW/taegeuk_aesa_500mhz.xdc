# =============================================================================
# File        : taegeuk_aesa_500mhz.xdc
# Description : Timing & Physical Constraints for 500 MHz (2.0 ns) Synthesis
#               Target: Xilinx UltraScale+ / Versal (Compatible with Quartus SDC)
# =============================================================================

# 1. 주 클럭 정의: 500 MHz (주기 2.000 ns, 듀티비 50%)
create_clock -period 2.000 -name sys_clk_500m -waveform {0.000 1.000} [get_ports aclk]

# 2. 클럭 지터 및 불확실성(Uncertainty) 보수적 마진 설정
set_clock_uncertainty -setup 0.080 [get_clocks sys_clk_500m]
set_clock_uncertainty -hold  0.030 [get_clocks sys_clk_500m]

# 3. AXI4-Stream 입출력 I/O 지연 제약 (내부 SoC / NoC 연결 기준)
set_input_delay  -clock [get_ports {s_axis_tdata s_axis_tvalid s_axis_tlast ctrl_* base_session_key*}]
set_input_delay  -clock [get_ports {m_axis_tdata m_axis_tvalid m_axis_tlast rf_lpi_*}]

set_input_delay  -clock [get_ports m_axis_tready]
set_input_delay  -clock [get_ports s_axis_tready]

set_output_delay -clock [get_clocks sys_clk_500m] -max 0.450 [get_ports {m_axis_* rf_lpi_*}]
set_output_delay -clock [get_clocks sys_clk_500m] -min 0.100 [get_ports {m_axis_* rf_lpi_*}]

# 4. 비동기 리셋 및 긴급 Zeroize 트리거 거짓 경로(False Path) / 다중 사이클 예외 처리
set_false_path -from [get_ports aresetn]
set_max_delay  -from [get_ports ctrl_zeroize_trig] -to [all_registers] 1.800

# 5. 완전 무곱셈(Zero-MUL) 합성 강제: 합성기가 임의로 DSP48 슬라이스를 추론하지 못하도록 차단
set_property USE_DSP "no" [get_cells -hierarchical *]

# 6. 64-PE 파이프라인 트리 가산기 레지스터 리타이밍(Retiming) 허용 (500 MHz 임계 경로 분산)
set_property STEPS.SYNTH_DESIGN.ARGS.RETIMING true [get_runs synth_1]
