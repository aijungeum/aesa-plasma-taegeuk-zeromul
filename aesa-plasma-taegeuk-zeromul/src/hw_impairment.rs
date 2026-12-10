use std::f64::consts::PI;

pub struct StressLevelResult {
    pub label: &'static str,
    pub fault_rate_pct: f64,
    pub phase_jitter_deg: f64,
    pub failed_tr_count: usize,
    pub main_lobe_loss_db: f64,
    pub peak_sll_db: f64,
    pub null_depth_db: f64,
    pub mission_capable: bool, // SLL <= -13.0 dB 및 널링 깊이 >= 40.0 dB 충족 여부
}

pub struct HardwareImpairmentReport {
    pub scenarios: Vec<StressLevelResult>,
    pub pe0_fault_mask_preview: u128,
}

/// 결정론적 의사난수 생성기 (Box-Muller 정규분포 위상 지터 및 소자 결함 샘플링용)
struct StressPrng {
    state: u64,
}

impl StressPrng {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        self.state
    }

    fn next_f64(&mut self) -> f64 {
        (self.next_u64() as f64) / (u64::MAX as f64)
    }

    /// 표준정규분포 N(0, 1) 샘플 생성
    fn next_gaussian(&mut self) -> f64 {
        let u1 = self.next_f64().max(1e-12);
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}

/// 4,608소자 (64 PE x 72 트릿) 플라스마 위상 지터 & T/R 소자 결함 스트레스 테스트 실행
pub fn run_hardware_impairment_stress_test() -> HardwareImpairmentReport {
    const NUM_PE: usize = 64;
    const TRITS_PER_PE: usize = 72;
    const NUM_ELEMENTS: usize = NUM_PE * TRITS_PER_PE; // 4,608 소자

    let target_deg: f64 = 15.0;
    let jammer_deg: f64 = -20.0;
    let target_rad = target_deg * PI / 180.0;
    let jammer_rad = jammer_deg * PI / 180.0;

    // 3단계 스트레스 프로파일 정의
    let test_profiles = [
        ("기준 정상 상태 (Ideal Baseline)", 0.00, 0.0),
        ("중간 열화 (2% 소자고장 + ±7.5° 플라스마 지터)", 0.02, 7.5),
        (
            "극한 스트레스 (5% 소자고장 + ±15.0° 플라스마 지터)",
            0.05,
            15.0,
        ),
    ];

    let mut scenarios = Vec::new();
    let mut ideal_main_gain = 1.0;
    let mut pe0_fault_mask_preview: u128 = 0;

    for (s_idx, &(label, fault_rate, jitter_sigma_deg)) in test_profiles.iter().enumerate() {
        let mut prng = StressPrng::new(0x9404_7AE6_0003 + (s_idx as u64) * 997);

        // 1. 64-PE 하드웨어 결함 마스크(72-bit u128) 및 소자별 플라스마 위상 오차 주입
        let mut pe_fault_masks = vec![0u128; NUM_PE];
        let mut phase_errors_rad = vec![0.0f64; NUM_ELEMENTS];
        let mut failed_tr_count = 0usize;

        for pe in 0..NUM_PE {
            let mut mask: u128 = 0;
            for bit in 0..TRITS_PER_PE {
                let elem_idx = pe * TRITS_PER_PE + bit;
                if fault_rate > 0.0 && prng.next_f64() < fault_rate {
                    mask |= 1u128 << bit; // Stuck-at-0 고장 비트 마킹
                    failed_tr_count += 1;
                }
                if jitter_sigma_deg > 0.0 {
                    let err_deg = prng.next_gaussian() * jitter_sigma_deg;
                    phase_errors_rad[elem_idx] = err_deg * PI / 180.0;
                }
            }
            pe_fault_masks[pe] = mask;
        }

        if s_idx == 2 {
            // 극한 스트레스 시나리오의 PE[0] 결함 마스크 기록
            pe0_fault_mask_preview = pe_fault_masks[0];
        }

        // 2. 살아있는 소자(건강 마스크)만을 반영한 직교 투영 계수(alpha) 산출
        let mut dot_re = 0.0;
        let mut dot_im = 0.0;
        let mut healthy_cnt = 0usize;

        for pe in 0..NUM_PE {
            let f_mask = pe_fault_masks[pe];
            for bit in 0..TRITS_PER_PE {
                if (f_mask >> bit) & 1 == 1 {
                    continue; // 고장 소자 제외
                }
                healthy_cnt += 1;
                let idx = pe * TRITS_PER_PE + bit;
                let elem_pos = idx as f64 * 0.5;
                let phi_t = 2.0 * PI * elem_pos * target_rad.sin();
                let phi_j = 2.0 * PI * elem_pos * jammer_rad.sin();

                dot_re += (phi_t - phi_j).cos();
                dot_im += (phi_t - phi_j).sin();
            }
        }
        let alpha_re = dot_re / (healthy_cnt.max(1) as f64);
        let alpha_im = dot_im / (healthy_cnt.max(1) as f64);

        // 3. 태극 3진(-1, 0, +1) 양자화 + 1회 잔류 재머 보상 루프 (하드웨어 결함 마스크 적용)
        let mut final_trits = vec![0i32; NUM_ELEMENTS];
        let mut corr_re = 0.0;
        let mut corr_im = 0.0;

        for iter in 0..2 {
            let mut jam_re = 0.0;
            let mut jam_im = 0.0;

            for pe in 0..NUM_PE {
                let f_mask = pe_fault_masks[pe];
                for bit in 0..TRITS_PER_PE {
                    let idx = pe * TRITS_PER_PE + bit;
                    // 하드웨어 고장 소자는 64-PE 마스크에 의해 강제 0(차단) 처리
                    if (f_mask >> bit) & 1 == 1 {
                        final_trits[idx] = 0;
                        continue;
                    }

                    let elem_pos = idx as f64 * 0.5;
                    let phi_t = 2.0 * PI * elem_pos * target_rad.sin();
                    let phi_j = 2.0 * PI * elem_pos * jammer_rad.sin();

                    let proj_re = phi_t.cos()
                        - ((alpha_re + corr_re) * phi_j.cos() - (alpha_im + corr_im) * phi_j.sin());

                    let trit_w = if proj_re > 0.35 {
                        1
                    } else if proj_re < -0.35 {
                        -1
                    } else {
                        0
                    };
                    final_trits[idx] = trit_w;

                    if trit_w != 0 {
                        // 실제 방사 시 플라스마 난류 위상 지터(phase_errors_rad)가 중첩됨
                        let actual_phi_j = phi_j + phase_errors_rad[idx];
                        jam_re += (trit_w as f64) * actual_phi_j.cos();
                        jam_im += (trit_w as f64) * actual_phi_j.sin();
                    }
                }
            }

            if iter == 0 {
                corr_re = jam_re / (healthy_cnt.max(1) as f64);
                corr_im = jam_im / (healthy_cnt.max(1) as f64);
            }
        }

        // 4. 실제 플라스마 위상 오차 및 고장 소자가 반영된 전체 방사 패턴(-60° ~ +60°) 스캔
        let eval_pattern = |angle_deg: f64| -> f64 {
            let rad = angle_deg * PI / 180.0;
            let sin_a = rad.sin();
            let mut re = 0.0;
            let mut im = 0.0;
            for idx in 0..NUM_ELEMENTS {
                let w = final_trits[idx];
                if w != 0 {
                    let actual_phi = 2.0 * PI * (idx as f64 * 0.5) * sin_a + phase_errors_rad[idx];
                    re += (w as f64) * actual_phi.cos();
                    im += (w as f64) * actual_phi.sin();
                }
            }
            (re * re + im * im).sqrt() / (NUM_ELEMENTS as f64)
        };

        let main_gain = eval_pattern(target_deg);
        let jam_gain = eval_pattern(jammer_deg);

        if s_idx == 0 {
            ideal_main_gain = main_gain;
        }

        let main_lobe_loss_db = 20.0 * (main_gain / ideal_main_gain.max(1e-9)).log10();
        let null_depth_db = 20.0 * (main_gain / jam_gain.max(1e-9)).log10();

        // 전 방위각 스캔을 통한 최대 부엽 레벨(Peak SLL) 측정 (주빔 +15° 및 실수 가중치 대칭 빔 -15° 제외)
        let mut max_sidelobe = 0.0;
        let mut deg = -60.0;
        while deg <= 60.0 {
            if (deg - target_deg).abs() > 2.5 && (deg + target_deg).abs() > 2.5 {
                let g = eval_pattern(deg);
                if g > max_sidelobe {
                    max_sidelobe = g;
                }
            }
            deg += 0.5;
        }
        let peak_sll_db = 20.0 * (max_sidelobe / main_gain.max(1e-9)).log10();

        // 작전 가용성 판정: 부엽 -13.0 dB 이하 & 재머 널링 40.0 dB 이상 유지
        let mission_capable = peak_sll_db <= -13.0 && null_depth_db >= 40.0;

        scenarios.push(StressLevelResult {
            label,
            fault_rate_pct: fault_rate * 100.0,
            phase_jitter_deg: jitter_sigma_deg,
            failed_tr_count,
            main_lobe_loss_db,
            peak_sll_db,
            null_depth_db,
            mission_capable,
        });
    }

    HardwareImpairmentReport {
        scenarios,
        pe0_fault_mask_preview,
    }
}
