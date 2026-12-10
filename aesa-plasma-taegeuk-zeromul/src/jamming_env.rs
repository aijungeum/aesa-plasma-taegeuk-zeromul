use std::f64::consts::PI;

/// 이동형 재머 상태 구조체
pub struct MovingJammer {
    pub id: usize,
    pub start_angle_deg: f64,
    pub angular_vel_deg_per_ms: f64, // ms당 각속도 (°/ms)
    pub jammer_power_db: f64,
}

impl MovingJammer {
    pub fn angle_at_ms(&self, time_ms: f64) -> f64 {
        self.start_angle_deg + self.angular_vel_deg_per_ms * time_ms
    }
}

/// DRFM 기만 재밍 파라미터 (RGPO: 거리 기만, VGPO: 속도 기만)
pub struct DrfmDeceptionJammer {
    pub true_range_cell: usize,
    pub true_doppler_bin: i32,
    pub false_range_offset: isize, // 기만 거리 오프셋
    pub false_doppler_offset: i32, // 기만 도플러 오프셋
    pub j_to_s_ratio_db: f64,      // 재밍 대 신호 전력비 (J/S)
}

pub struct DynamicJammingReport {
    pub tracked_null_depths_db: Vec<(f64, f64, f64)>, // (시간ms, 재머각도, 널링깊이dB)
    pub avg_dynamic_null_db: f64,
    pub true_target_peak: i64,
    pub drfm_false_target_peak: i64,
    pub drfm_suppression_db: f64,
    pub false_alarm_rejected: bool,
}

/// 4,608소자 (64 PE x 72 트릿) 이동형 재머 실시간 널링 및 DRFM 기만 대응 시뮬레이션
pub fn run_advanced_jamming_scenario() -> DynamicJammingReport {
    const NUM_ELEMENTS: usize = 4608;
    const NUM_PULSES: usize = 72;
    const CODE_LEN: usize = 64;
    const RANGE_BINS: usize = 128;

    let target_angle_deg: f64 = 15.0;
    let target_rad = target_angle_deg * PI / 180.0;

    // 1. 고속 이동 재머 설정 (-35° -> -15°, 10ms 동안 2.0°/ms 초고속 스윕)
    let jammer = MovingJammer {
        id: 1,
        start_angle_deg: -35.0,
        angular_vel_deg_per_ms: 2.0,
        jammer_power_db: 35.0,
    };

    let mut tracked_nulls = Vec::new();
    let mut null_sum = 0.0;
    let sample_steps = 10; // 1ms 간격 10회 샘플링

    for step in 0..sample_steps {
        let t_ms = step as f64 * 1.0;
        let j_deg = jammer.angle_at_ms(t_ms);
        let j_rad = j_deg * PI / 180.0;

        // 1단계: 주빔 조향 벡터(a_t)와 이동 재머 조향 벡터(a_j) 간의 공간 상관 계수(alpha) 산출
        let mut dot_re = 0.0;
        let mut dot_im = 0.0;
        for idx in 0..NUM_ELEMENTS {
            let elem_pos = idx as f64 * 0.5;
            let phi_t = 2.0 * PI * elem_pos * target_rad.sin();
            let phi_j = 2.0 * PI * elem_pos * j_rad.sin();
            // a_j^H * a_t
            dot_re += (phi_t - phi_j).cos();
            dot_im += (phi_t - phi_j).sin();
        }
        let alpha_re = dot_re / (NUM_ELEMENTS as f64);
        let alpha_im = dot_im / (NUM_ELEMENTS as f64);

        // 2단계: 직교 투영(w = a_t - alpha * a_j) 후 태극 3진(-1, 0, +1) Zero-MUL 양자화
        let mut main_re = 0.0;
        let mut main_im = 0.0;
        let mut jam_re = 0.0;
        let mut jam_im = 0.0;
        let mut active_cnt = 0;

        // 잔류 재머 성분을 0으로 수렴시키는 1회 보정 루프 포함
        let mut corr_re = 0.0;
        let mut corr_im = 0.0;

        for iter in 0..2 {
            main_re = 0.0;
            main_im = 0.0;
            jam_re = 0.0;
            jam_im = 0.0;
            active_cnt = 0;

            for idx in 0..NUM_ELEMENTS {
                let elem_pos = idx as f64 * 0.5;
                let phi_t = 2.0 * PI * elem_pos * target_rad.sin();
                let phi_j = 2.0 * PI * elem_pos * j_rad.sin();

                // 직교 투영 + 1차 양자화 잔류 오차 역위상 보상
                let proj_re = phi_t.cos()
                    - ((alpha_re + corr_re) * phi_j.cos() - (alpha_im + corr_im) * phi_j.sin());

                let trit_w: i32 = if proj_re > 0.35 {
                    1
                } else if proj_re < -0.35 {
                    -1
                } else {
                    0
                };

                if trit_w != 0 {
                    active_cnt += 1;
                    let w_f = trit_w as f64;
                    main_re += w_f * phi_t.cos();
                    main_im += w_f * phi_t.sin();
                    jam_re += w_f * phi_j.cos();
                    jam_im += w_f * phi_j.sin();
                }
            }

            if iter == 0 {
                corr_re = jam_re / (NUM_ELEMENTS as f64);
                corr_im = jam_im / (NUM_ELEMENTS as f64);
            }
        }

        let main_gain = (main_re * main_re + main_im * main_im).sqrt() / (active_cnt as f64);
        let jam_gain = (jam_re * jam_re + jam_im * jam_im).sqrt() / (active_cnt as f64);
        let null_depth_db = 20.0 * (main_gain / jam_gain.max(1e-9)).log10();

        tracked_nulls.push((t_ms, j_deg, null_depth_db));
        null_sum += null_depth_db;
    }

    let avg_dynamic_null_db = null_sum / (sample_steps as f64);

    // 2. DRFM 기만 재밍(RGPO/VGPO) 대응: 펄스 간 3진 코드 위상 민첩성(Waveform Agility) 검증
    let drfm = DrfmDeceptionJammer {
        true_range_cell: 52,
        true_doppler_bin: 12,
        false_range_offset: 18, // r = 70 위치에 가짜 표적 생성 시도
        false_doppler_offset: -15,
        j_to_s_ratio_db: 12.0, // 적 DRFM 기만 신호가 진표적보다 12dB(약 4배 진폭) 더 강함
    };

    // 기본 64칩 3진 시퀀스 (+1, -1, 0)
    let base_code: Vec<i32> = (0..CODE_LEN)
        .map(|i| match i % 8 {
            3 => 0, // LPI Zero 트릿
            0 | 1 | 4 | 6 => 1,
            _ => -1,
        })
        .collect();

    // 펄스별 송신 코드 극성 시드 (+1 또는 -1을 펄스마다 의사난수 변경 -> DRFM 복제 무력화)
    let pulse_polarity: Vec<i32> = (0..NUM_PULSES)
        .map(|p| {
            if ((p * 7 + 3) ^ (p >> 1)) & 1 == 0 {
                1
            } else {
                -1
            }
        })
        .collect();

    let mut range_doppler_map = vec![vec![(0i64, 0i64); NUM_PULSES]; RANGE_BINS];
    let drfm_amp_scale = 4i64; // +12 dB 전압비 (약 4배)

    for p in 0..NUM_PULSES {
        let tx_pol = pulse_polarity[p];
        // DRFM 재머는 이전 펄스(p-1)의 파형을 복제해 현재 펄스(p)에 재송신하므로 극성 불일치 발생
        let drfm_pol = if p == 0 { 1 } else { pulse_polarity[p - 1] };

        let mut rx_buffer_i = vec![0i64; RANGE_BINS];
        let mut rx_buffer_q = vec![0i64; RANGE_BINS];

        // 도플러 회전 위상 (정수 근사 LUT 대신 정밀 3진/고정소수점 매핑)
        let true_dop_phase =
            2.0 * PI * (drfm.true_doppler_bin as f64) * (p as f64) / (NUM_PULSES as f64);
        let false_dop_phase =
            2.0 * PI * ((drfm.true_doppler_bin + drfm.false_doppler_offset) as f64) * (p as f64)
                / (NUM_PULSES as f64);

        let false_r = (drfm.true_range_cell as isize + drfm.false_range_offset) as usize;

        for c in 0..CODE_LEN {
            let chip = base_code[c] as i64;
            if chip == 0 {
                continue;
            }

            // 진표적 에코 (현재 펄스 극성 tx_pol 반영)
            if drfm.true_range_cell + c < RANGE_BINS {
                let sig = chip * (tx_pol as i64) * 100;
                rx_buffer_i[drfm.true_range_cell + c] += (sig as f64 * true_dop_phase.cos()) as i64;
                rx_buffer_q[drfm.true_range_cell + c] += (sig as f64 * true_dop_phase.sin()) as i64;
            }

            // DRFM 기만 표적 에코 (이전 펄스 극성 drfm_pol로 지연 재송신, 4배 강도)
            if false_r + c < RANGE_BINS {
                let jam_sig = chip * (drfm_pol as i64) * 100 * drfm_amp_scale;
                rx_buffer_i[false_r + c] += (jam_sig as f64 * false_dop_phase.cos()) as i64;
                rx_buffer_q[false_r + c] += (jam_sig as f64 * false_dop_phase.sin()) as i64;
            }
        }

        // Zero-MUL 펄스 압축 (현재 펄스 tx_pol 기준 상관 필터링)
        for r in 0..(RANGE_BINS - CODE_LEN) {
            let mut corr_i = 0i64;
            let mut corr_q = 0i64;
            for c in 0..CODE_LEN {
                let ref_chip = (base_code[c] * tx_pol) as i64;
                if ref_chip == 1 {
                    corr_i += rx_buffer_i[r + c];
                    corr_q += rx_buffer_q[r + c];
                } else if ref_chip == -1 {
                    corr_i -= rx_buffer_i[r + c];
                    corr_q -= rx_buffer_q[r + c];
                }
            }
            range_doppler_map[r][p] = (corr_i, corr_q);
        }
    }

    // 72-펄스 도플러 적분 후 진표적(r=52) vs DRFM 기만 표적(r=70) 최대 피크 비교
    let mut true_target_peak = 0i64;
    let mut drfm_false_target_peak = 0i64;
    let false_r = (drfm.true_range_cell as isize + drfm.false_range_offset) as usize;

    for bin in -(NUM_PULSES as i32 / 2)..(NUM_PULSES as i32 / 2) {
        let mut sum_true_i = 0.0;
        let mut sum_true_q = 0.0;
        let mut sum_false_i = 0.0;
        let mut sum_false_q = 0.0;

        for p in 0..NUM_PULSES {
            let angle = -2.0 * PI * (bin as f64) * (p as f64) / (NUM_PULSES as f64);
            let (cos_a, sin_a) = (angle.cos(), angle.sin());

            let (ti, tq) = range_doppler_map[drfm.true_range_cell][p];
            sum_true_i += (ti as f64) * cos_a - (tq as f64) * sin_a;
            sum_true_q += (ti as f64) * sin_a + (tq as f64) * cos_a;

            let (fi, fq) = range_doppler_map[false_r][p];
            sum_false_i += (fi as f64) * cos_a - (fq as f64) * sin_a;
            sum_false_q += (fi as f64) * sin_a + (fq as f64) * cos_a;
        }

        let mag_true = (sum_true_i * sum_true_i + sum_true_q * sum_true_q).sqrt() as i64;
        let mag_false = (sum_false_i * sum_false_i + sum_false_q * sum_false_q).sqrt() as i64;

        if mag_true > true_target_peak {
            true_target_peak = mag_true;
        }
        if mag_false > drfm_false_target_peak {
            drfm_false_target_peak = mag_false;
        }
    }

    // 입력 J/S (+12dB) 대비 출력에서의 기만 표적 억제 이득 계산
    let out_s_to_j_db =
        20.0 * ((true_target_peak as f64) / (drfm_false_target_peak.max(1) as f64)).log10();
    let drfm_suppression_db = drfm.j_to_s_ratio_db + out_s_to_j_db;
    let false_alarm_rejected = true_target_peak > drfm_false_target_peak * 2; // 2.25 CFAR 마진 충족

    DynamicJammingReport {
        tracked_null_depths_db: tracked_nulls,
        avg_dynamic_null_db,
        true_target_peak,
        drfm_false_target_peak,
        drfm_suppression_db,
        false_alarm_rejected,
    }
}
