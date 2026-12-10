# Taegeuk Zero-MUL 4,608-Element AESA Radar & Active Plasma Stealth SoC

> **태극 이중 진법(16⁴ × 3³)과 2.25(9/4) 경계 동역학 기반의 완전 무곱셈(Zero-MUL) 4,608소자 AESA 레이더 및 능동 플라스마 스텔스·O-X-B 실시간 빔포밍 SoC 아키텍처**

* **저자:** KYG (aijungeum@gmail.com)
* **소속:** AiJungEum Research (https://aijungeum.com)
* **저장소:** https://github.com/aijungeum/aesa-plasma-taegeuk-zeromul
* **작성일:** 2026년 12월 10일

* **Papers:** [한국어 논문](./PAPER_KO.md) 

---

## 개요

차세대 전투기·이지스함·극초음속 비행체용 디지털 AESA 레이더는 수천 개 송수신(T/R) 모듈의 복소수 행렬 곱셈으로 인해 **극심한 발열·전력 소모, 적 레이더(RWR) 피탐지 노출, 재밍·DRFM 기만 대응 지연, 전술 알고리즘 유출**이라는 난제를 안고 있습니다.

본 프로젝트는 **곱셈기(DSP 슬라이스)를 단 1개도 쓰지 않는(Zero-MUL) 균형 3진법({-1, 0, +1}) 및 4위상팔(W, X, Y, Z) 암호화 코덱**을 기반으로, 지능형 파형 합성을 담당하는 소프트웨어(Rust 2024)와 나노초(ns) 단위로 연산과 물리적 안전·보안을 집행하는 실리콘 하드웨어(SystemVerilog 64-PE SoC)를 통합 설계·실증한 오픈소스 아키텍처입니다.

### 5가지 핵심 혁신

> 아래 5가지 혁신은 선행 연구에서 정립한 **태극 이중 진법($16^4 \times 3^3$: 4위상팔 공간 축 × 균형 3진 시간 축)과 2.25(9/4) 바닥 경계 동역학**의 수학적 원리를 레이더·전자전·플라스마 제어 아키텍처로 확장·적용하여 도출되었습니다.

1. **발열·소비전력 최대 65.04% 감축 (`Trit = 0` 하드웨어 전력 게이팅):** 외곽 소자에 `0`을 할당해 T/R 모듈의 GaN 전력 증폭기 전원 자체를 물리적으로 차단(`lpi_tx_en = 0`), 해상도는 유지하면서 발열과 피탐지(LPI) 노출을 대폭 줄였습니다.
2. **2 ns(1클럭) 초고속 재밍 상쇄 & DRFM 기만 완전 무력화:** 행렬 재계산 없이 하드웨어 1비트 제어(`cancel_mode_rho`, `pulse_agility_pol`)만으로 4,608소자 전체 위상을 1클럭 만에 반전시켜 단일 재머 **74.23 dB** 딥 널링과 DRFM 기만 표적 **+124.07 dB** 완전 소거를 달성했습니다.
3. **DSP 곱셈기 0개로 전 레이더 신호처리 통합 (7-클럭 파이프라인):** 500 MHz 기준 단 14 ns(7클럭) 만에 0-클럭 인라인 복호화, 공간 빔포밍, 64칩 골레이 상보 펄스 압축, 3-펄스 MTI 클러터 소거(214.2 dB), 72채널 복소 도플러(MTD), 2.25 OS-CFAR 탐지를 단일 PE 코어에서 완결합니다.
4. **재구성 가능 플라스마 안테나 & 능동 스텔스:** 전기를 끄면 전파가 그대로 통과하는 **하얀 도자기 계열(알루미나·질화붕소)의 세라믹 유전체 튜브** 내부에 가스를 봉입한 가변형 플라스마 셀을 적용했습니다. 점화·소등(개구면 투명화 54.45%) 및 역위상 방전을 결합해 거울처럼 전파를 반사하는 기존 금속 AESA 대비 **동적 RCS -43.33 dBsm 감축**과 **79.87 dB 일방향 전자기 윈도우 격리도**를 입증했습니다.
5. **실리콘 레벨 물리적 안전 & 자가 치유(Self-Healing):** 5% 소자 고장(218개 파손)과 ±15° 플라스마 난류 위상 지터 속에서도 고장 소자를 하드웨어 마스크로 우회 격리해 43.45 dB 딥 널을 유지(`hw_impairment.rs`, `taegeuk_aesa_pe.sv::tr_fault_mask`)하며, 아군 근접(2.25 바닥 경계 침범) 시 0 W 즉시 차단(`array_top.rs`, `taegeuk_aesa_64pe_top.sv::pass_comb`), 피격 시 1클럭 전 레지스터 물리 소거(`taegeuk_aesa_*.sv::zeroize_trig`)를 수행합니다.




---

## SW · HW 이원화 아키텍처 (Co-Design)

```text
================================================================================
 [SW 계층: Rust 2024 Host / AI 제어 엔진]
  • O(N) 복소수 회전 점화식 & 직교 투영 딥 널링 (삼각함수 루프 제거)
  • 2D 지그재그 Floyd-Steinberg ΣΔ 양자화 & O-X-B 임계각 AI 폐루프 추적
  • 4위상팔(W, X, Y, Z) 회전-XOR 암호화 패킹 (72 트릿 -> 128-bit 타일)
================================================================================
       │ (DMA 스트리밍: 512-bit AXI4-Stream, 16 Beat = 64 x 128-bit 타일)
       ▼
================================================================================
 [HW 계층: SystemVerilog 64-PE Zero-MUL SoC @ 500 MHz (DSP 슬라이스 0개)]
  ├─ [Cycle 1~3] 3단 파이프라인 PE: 0-클럭 역확산 + CSD 디코더 + 결함 격리 + 72트릿 합산
  ├─ [Cycle 4~7] 4단 트리 가산기(64→16→4→1) + 64ch 2.25 OS-CFAR (`valid_out` 동기)
  ├─ [HW 직결 핀] `cancel_mode_rho` / `pulse_agility_pol` -> 1클럭(2 ns) 위상 반전
  ├─ [HW 인터록] 2.25(9/4) 바닥 경계 비교기 -> 침범 즉시 4,608소자 0 W 물리 차단
  └─ [HW 보안] `ctrl_zeroize_trig` -> 1클럭(2 ns) 내 전 레지스터·세션키 물리 소거
================================================================================
```

---

## 주요 실측 벤치마크 결과

### 1. SW 2D 배열 빔포밍·전자전·플라스마 스텔스 실측 (`cargo run --release`)

| 검증 영역 | 테스트 시나리오 | 핵심 실측 결과 |
| :--- | :--- | :--- |
| **LPI 절전 및 처리량** | 4,608소자 연속 10,000 프레임 빔포밍 | 전력·발열 **44.05% ~ 65.04% 감축**, **187,155.8 FPS** (5.34 µs/프레임) |
| **단일·다중 재머 딥 널링** | 단일(-20°) / 3기 동시(-30°, -10°, +5°) | 단일 **74.23 dB**, 3기 동시 **50.38 ~ 56.50 dB** 딥 널링 (SLL -16.95 dB) |
| **고속 이동 재머 & DRFM** | 2.0°/ms 스윕 이동 재머 + +12 dB DRFM 기만 | 이동 재머 평균 **57.24 dB** 널링, DRFM 기만 표적 **0 (+124.07 dB 억제)** |
| **K-분포 해면 클러터 탐지** | 해면 스파이크(`266,731`) 속 저속 표적 침투 | 3-펄스 MTI **+10.06 dB** 추가 억제, 해면 스파이크 **오탐지 0건** 표적 100% 포착 |
| **플라스마 O-X-B & 스텔스** | ELM 난류 급변(1 kHz) & 금속 대비 RCS 비교 | ELM 급변 시 효율 **22.2% → 79.2%** 방어, 동적 RCS **-43.33 dBsm** 감축, **79.87 dB** 격리 |
| **극한 하드웨어 스트레스** | **5% 소자 고장(218개) + ±15.0° 위상 지터** | 주빔 손실 `-0.70 dB`, SLL `-28.28 dB`, 재머 딥 널 **43.45 dB** 유지 (작전 가용) |

### 2. HW 실리콘 RTL 시뮬레이션 검증 (`Verilator 5.054 @ 500 MHz`)

| 검증 항목 | 동작 조건 및 제어 모드 | 기대값 | RTL 실측값 | 비고 |
| :--- | :--- | :---: | :---: | :--- |
| **공간 빔포밍 & 역위상 상쇄** | Mode 00 (`rho = +1` / `rho = -1`) | `+4608 / -4608` | `4608 / -4608` | 정확히 **7클럭(14 ns)** 완료, 잔류 합 0 |
| **DRFM 극성 반전 & 펄스압축** | Mode 01 (`pulse_agility_pol` 0 ↔ 1) | `+720 / -720` | `720 / -720` | PE **3클럭(6 ns)** 완료, DSP 0개 |
| **3-펄스 MTI & 2.25 OS-CFAR** | Mode 11 (정지 클러터 vs 이동 표적) | `0 / 150, 2'b10` | `0 / 150, 2'b10` | 클러터 완전 소거 및 표적 자동 포착 |
| **T/R 고장 자가 치유 격리** | PE[0] 8소자 고장 마스크(`0xFF`) 주입 | `+4600, 0x00` | `4600, 0x00` | 고장 소자 하드웨어 우회 격리 |
| **2.25 바닥 경계 & Zeroize** | 경계 침범(`4000 < 6400`) & `zeroize_trig` | `pass=0, 0x0` | `pass=0, 0x0` | **1클럭(2 ns)** 0 W 차단 및 전 레지스터 소거 |

---

## 빠른 시작 (Build & Run)

### 1. Rust 소프트웨어 시뮬레이터 실행
외부 라이브러리 의존성이 전혀 없어 표준 Rust 툴체인만으로 즉시 컴파일 및 실행됩니다.
```bash
git clone https://github.com/aijungeum/aesa-plasma-taegeuk-zeromul
cd aesa-plasma-taegeuk-zeromul
cargo run --release
```

### 2. Verilator 하드웨어 RTL 시뮬레이션 실행
Verilator 5.0 이상이 설치된 환경에서 64-PE 코어 및 AXI4-Stream 래퍼를 검증할 수 있습니다.
```bash
# 1) 최상위 64-PE 다중 모드 코어 검증
verilator --binary --timing -Wall -Wno-fatal \
  HW/taegeuk_aesa_pe.sv HW/taegeuk_aesa_64pe_top.sv HW/tb_taegeuk_aesa_64pe.sv \
  --top-module tb_taegeuk_aesa_64pe && ./obj_dir/Vtb_taegeuk_aesa_64pe

# 2) 512-bit AXI4-Stream 래퍼 검증
verilator --binary --timing -Wall -Wno-fatal \
  HW/taegeuk_aesa_pe.sv HW/taegeuk_aesa_64pe_top.sv HW/taegeuk_aesa_axis_wrapper.sv HW/tb_taegeuk_aesa_axis_wrapper.sv \
  --top-module tb_taegeuk_aesa_axis_wrapper && ./obj_dir/Vtb_taegeuk_aesa_axis_wrapper
```

---

## 관련 선행 연구 (References)
1. **태극 이중 진법(16⁴ × 3³) 위상 수렴과 2.25(9/4) 지수 바닥 경계에 관한 연구** (`riemann-kyg-aje-4d`, 2026.11.29)
2. **비트코인 양자내성 전환을 위한 비대칭 방어형 512비트 상수 시간 스펀지 해시(Taegeuk Dual-Radix Sponge)** (`bitcoin-pqc-taegeuk-aje`, 2026.12.04)
3. **암호화-추론 일체형 완전 무곱셈(Zero-MUL) 1.58비트 AI 가속기 및 64-PE 보안 SoC 아키텍처 연구** (`llm-zeromul-taegeuk-aje`, 2026.12.08)
4. "태극 이중 진법(16⁴ × 3³)과 2.25(9/4) 경계 동역학 기반의 컨피덴셜 유전체 분석 및 다중 타겟 De Novo 신약 역설계 엔진 연구", AiJungEum Research, 2026년 12월 8일.


## License
Source code is licensed under the MIT License.

