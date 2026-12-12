Verilator

1) 최상위 64-PE 다중 모드 코어 검증
// 64-PE Zero-MUL AESA 레이더 핵심 하드웨어 코어 기능 검증(Unit/Core RTL Verification)
rm -rf obj_dir && verilator --binary -j 0 --top-module tb_taegeuk_aesa_64pe \
  taegeuk_aesa_pe.sv \
  taegeuk_aesa_64pe_top.sv \
  tb_taegeuk_aesa_64pe.sv && ./obj_dir/Vtb_taegeuk_aesa_64pe  




2) 512-bit AXI4-Stream 래퍼 검증
// SoC 인터페이스 검증: AXI4-Stream Wrapper 실행 명령어
rm -rf obj_dir && verilator --binary -j 0 --top-module tb_taegeuk_aesa_axis_wrapper \
  taegeuk_aesa_pe.sv \
  taegeuk_aesa_64pe_top.sv \
  taegeuk_aesa_axis_wrapper.sv \
  tb_taegeuk_aesa_axis_wrapper.sv && ./obj_dir/Vtb_taegeuk_aesa_axis_wrapper
