use crate::array_top::{NUM_PES, TOTAL_ELEMENTS};
use crate::codec::{Trit, TRITS_PER_TILE};
use std::f64::consts::PI;

/// 태극 2.25(9/4) 안전 포락선 역비례 LPI 절전 양자화 문턱값: tau_0 = 4/9
/// - 물리적 의미: 진폭 정규화 구간 [-1, +1]에서 9/4(2.25)의 역수인 4/9 미만 에너지는
///   Zero 트릿(0)으로 차단하여 저피탐(LPI) 전력 절감과 부엽 억제를 동시에 달성
pub const TAEGEUK_LPI_THRESHOLD: f64 = 4.0 / 9.0;

/// 균형 3진법 {-1, 0, +1} 표준 3등분 양자화 문턱값: tau_std = 1/3
/// - 고이득 주빔/극한 스트레스 보상용 3진 균등 분할 경계
pub const TERNARY_UNIFORM_THRESHOLD: f64 = 1.0 / 3.0;

/// 정규화 복소/실수 가중치 투영값을 태극 3진 트릿 {-1, 0, +1}로 결정론적 양자화
#[inline(always)]
pub fn quantize_taegeuk_trit(proj_val: f64, threshold: f64) -> Trit {
    if proj_val > threshold {
        Trit::Pos
    } else if proj_val < -threshold {
        Trit::Neg
    } else {
        Trit::Zero
    }
}

pub struct PlanarArray2D {
    pub nx: usize, // 64
    pub ny: usize, // 72
}

pub struct MultiBeamMetrics {
    pub target_gains_db: Vec<f64>,
    pub jammer_gains_db: Vec<f64>,
    pub null_depths_db: Vec<f64>,
    pub max_sidelobe_db: f64,
    pub active_elements: usize,
    pub lpi_saving_pct: f64,
}

impl PlanarArray2D {
    pub fn new() -> Self {
        Self {
            nx: NUM_PES,
            ny: TRITS_PER_TILE,
        }
    }

    /// 태극 4위상팔(W, X, Y, Z) 사분면과 3진 Base-27 계층 구조(mod 3, mod 4)에서
    /// 직접 유도된 결정론적 비주기(Aperiodic) I/Q 급전 채널 판별기
    /// - 반환값 `false`: 동위상(I-Channel, 0° / 180°) 급전 소자 (정확히 2,304개)
    /// - 반환값 `true` : 직교위상(Q-Channel, 90° / 270°) 급전 소자 (정확히 2,304개)
    #[inline(always)]
    pub const fn taegeuk_4arm_is_q_channel(m: usize, n: usize) -> bool {
        // 1. 4위상팔(W=0, X=1, Y=2, Z=3) 매크로 사분면 좌표
        //    - 행(64 PE): 16 PE 단위로 4개 위상팔 분할 (m >> 4)
        //    - 열(72 Trit): 18 Trit(2개의 Base-27 슈퍼심볼 블록) 단위로 4개 위상팔 분할 (n / 18)
        let arm_m = (m >> 4) & 0x03;
        let arm_n = (n / 18) & 0x03;
        let taegeuk_arm = (arm_m ^ arm_n) & 0x03; // {W, X, Y, Z}

        // 2. 3진 이중 진법(Base-27 = 3^3) 로컬 계층 좌표
        let b27_block = (n / 3) % 3; // 3-트릿 그룹 인덱스 (0, 1, 2)
        let trit_offset = n % 3; // 그룹 내 3진 디지트 위치 (0, 1, 2)

        // 3. 4위상팔 회전 위상 + 3진 비선형 교차 변조 (공간 주기적 그레이팅 로브 억제)
        //    - 상위 2-bit(m >> 2)와 하위 2-bit(m & 3)의 4진 교차로 50:50 완벽한 대칭 균형 보장
        let quad_row = ((m >> 2) ^ (m & 0x03) ^ taegeuk_arm) & 0x03;
        let ternary_phase = (b27_block + trit_offset + (taegeuk_arm & 0x01)) % 3;

        // 4진 위상(0..3)과 3진 위상(0..2)의 비주기 결합 -> 최하위 비트로 I/Q 배정
        ((quad_row ^ ternary_phase) & 0x01) == 1
    }

    #[inline(always)]
    fn spatial_steps(theta_deg: f64, phi_deg: f64) -> ((f64, f64), (f64, f64)) {
        let th = theta_deg.to_radians();
        let ph = phi_deg.to_radians();
        let du = PI * th.sin() * ph.cos();
        let dv = PI * th.sin() * ph.sin();
        ((du.cos(), du.sin()), (dv.cos(), dv.sin()))
    }

    #[inline(always)]
    fn aperture_taper(&self, m: usize, n: usize) -> f64 {
        let wx = 0.54 - 0.46 * (2.0 * PI * (m as f64) / ((self.nx - 1) as f64)).cos();
        let wy = 0.54 - 0.46 * (2.0 * PI * (n as f64) / ((self.ny - 1) as f64)).cos();
        0.35 + 0.65 * (wx * wy).sqrt()
    }
    /// 삼각함수 루프 없는 O(N) 복소수 회전 점화식 + 2단계 직교 투영 2D 빔 합성기
    pub fn synthesize_multi_target_nulling(
        &self,
        targets: &[(f64, f64)],
        jammers: &[(f64, f64)],
        lpi_threshold: f64,
        enable_jammer_nulling: bool,
    ) -> [[Trit; TRITS_PER_TILE]; NUM_PES] {
        let mut grid = [[Trit::Zero; TRITS_PER_TILE]; NUM_PES];
        let mut best_grid = grid;
        let mut w_re = [[0.0f64; TRITS_PER_TILE]; NUM_PES];
        let mut w_im = [[0.0f64; TRITS_PER_TILE]; NUM_PES];

        let t_norm = (targets.len().max(1) as f64).sqrt();

        // 1. 표적 조향 벡터 생성: 복소수 회전 점화식으로 루프 내 sin/cos 호출 완전 제거
        for &(t_th, t_ph) in targets {
            let ((step_m_re, step_m_im), (step_n_re, step_n_im)) = Self::spatial_steps(t_th, t_ph);
            let (mut row_re, mut row_im) = (1.0f64, 0.0f64);

            for m in 0..NUM_PES {
                let (mut cur_re, mut cur_im) = (row_re, row_im);
                for n in 0..TRITS_PER_TILE {
                    let taper = self.aperture_taper(m, n) / t_norm;
                    w_re[m][n] += taper * cur_re;
                    w_im[m][n] += taper * cur_im;

                    let next_re = cur_re * step_n_re - cur_im * step_n_im;
                    let next_im = cur_re * step_n_im + cur_im * step_n_re;
                    cur_re = next_re;
                    cur_im = next_im;
                }
                let next_row_re = row_re * step_m_re - row_im * step_m_im;
                let next_row_im = row_re * step_m_im + row_im * step_m_re;
                row_re = next_row_re;
                row_im = next_row_im;
            }
        }

        // 2. 연속 가중치 영역 직교 부분공간 투영 (1차 재머 성분 직교 소거)
        if enable_jammer_nulling && !jammers.is_empty() {
            for &(j_th, j_ph) in jammers {
                let ((step_m_re, step_m_im), (step_n_re, step_n_im)) =
                    Self::spatial_steps(j_th, j_ph);

                let mut dot_re = 0.0f64;
                let mut dot_im = 0.0f64;
                let (mut row_re, mut row_im) = (1.0f64, 0.0f64);

                for m in 0..NUM_PES {
                    let (mut cur_re, mut cur_im) = (row_re, row_im);
                    for n in 0..TRITS_PER_TILE {
                        dot_re += w_re[m][n] * cur_re + w_im[m][n] * cur_im;
                        dot_im += w_im[m][n] * cur_re - w_re[m][n] * cur_im;

                        let nr = cur_re * step_n_re - cur_im * step_n_im;
                        let ni = cur_re * step_n_im + cur_im * step_n_re;
                        cur_re = nr;
                        cur_im = ni;
                    }
                    let nrr = row_re * step_m_re - row_im * step_m_im;
                    let nri = row_re * step_m_im + row_im * step_m_re;
                    row_re = nrr;
                    row_im = nri;
                }

                let scale = 1.0 / (TOTAL_ELEMENTS as f64);
                let proj_re = dot_re * scale;
                let proj_im = dot_im * scale;

                let (mut row_re, mut row_im) = (1.0f64, 0.0f64);
                for m in 0..NUM_PES {
                    let (mut cur_re, mut cur_im) = (row_re, row_im);
                    for n in 0..TRITS_PER_TILE {
                        w_re[m][n] -= proj_re * cur_re - proj_im * cur_im;
                        w_im[m][n] -= proj_re * cur_im + proj_im * cur_re;

                        let nr = cur_re * step_n_re - cur_im * step_n_im;
                        let ni = cur_re * step_n_im + cur_im * step_n_re;
                        cur_re = nr;
                        cur_im = ni;
                    }
                    let nrr = row_re * step_m_re - row_im * step_m_im;
                    let nri = row_re * step_m_im + row_im * step_m_re;
                    row_re = nrr;
                    row_im = nri;
                }
            }
        }
        // 3. 스택 기반 2D 지그재그 Floyd-Steinberg 시그마-델타 양자화 및 폐루프 잔차 널링
        let mut best_worst_jammer_mag = f64::INFINITY;
        let passes = if enable_jammer_nulling && !jammers.is_empty() {
            8
        } else {
            1
        };

        for pass in 0..passes {
            let mut err_i_buf = [[0.0f64; TRITS_PER_TILE]; NUM_PES];
            let mut err_q_buf = [[0.0f64; TRITS_PER_TILE]; NUM_PES];
            let mut active_cnt = 0.0f64;

            for m in 0..NUM_PES {
                let left_to_right = (m & 1) == 0;
                for step_n in 0..TRITS_PER_TILE {
                    let n = if left_to_right {
                        step_n
                    } else {
                        TRITS_PER_TILE - 1 - step_n
                    };

                    let is_q = Self::taegeuk_4arm_is_q_channel(m, n);
                    let desired = if !is_q {
                        w_re[m][n] + err_i_buf[m][n]
                    } else {
                        w_im[m][n] + err_q_buf[m][n]
                    };

                    let q_val = if desired > lpi_threshold {
                        active_cnt += 1.0;
                        grid[m][n] = Trit::Pos;
                        1.0
                    } else if desired < -lpi_threshold {
                        active_cnt += 1.0;
                        grid[m][n] = Trit::Neg;
                        -1.0
                    } else {
                        grid[m][n] = Trit::Zero;
                        0.0
                    };

                    let quant_err = (desired - q_val) * 0.42;
                    let dir: isize = if left_to_right { 1 } else { -1 };
                    let target_buf = if !is_q {
                        &mut err_i_buf
                    } else {
                        &mut err_q_buf
                    };

                    let next_n = (n as isize) + dir;
                    if next_n >= 0 && (next_n as usize) < TRITS_PER_TILE {
                        target_buf[m][next_n as usize] += quant_err * (7.0 / 16.0);
                    }
                    if m + 1 < NUM_PES {
                        let prev_n = (n as isize) - dir;
                        if prev_n >= 0 && (prev_n as usize) < TRITS_PER_TILE {
                            target_buf[m + 1][prev_n as usize] += quant_err * (3.0 / 16.0);
                        }
                        target_buf[m + 1][n] += quant_err * (5.0 / 16.0);
                        if next_n >= 0 && (next_n as usize) < TRITS_PER_TILE {
                            target_buf[m + 1][next_n as usize] += quant_err * (1.0 / 16.0);
                        }
                    }
                }
            }
            if enable_jammer_nulling && !jammers.is_empty() {
                let mut worst_mag = 0.0f64;
                let active_denom = active_cnt.max(1.0);

                for &(j_th, j_ph) in jammers {
                    let ((step_m_re, step_m_im), (step_n_re, step_n_im)) =
                        Self::spatial_steps(j_th, j_ph);

                    let mut leak_re = 0.0f64;
                    let mut leak_im = 0.0f64;
                    let (mut row_re, mut row_im) = (1.0f64, 0.0f64);

                    for m in 0..NUM_PES {
                        let (mut cur_re, mut cur_im) = (row_re, row_im);
                        for n in 0..TRITS_PER_TILE {
                            let t = grid[m][n] as i8 as f64;
                            if t != 0.0 {
                                if !Self::taegeuk_4arm_is_q_channel(m, n) {
                                    leak_re += t * cur_re;
                                    leak_im -= t * cur_im;
                                } else {
                                    leak_re += t * cur_im;
                                    leak_im += t * cur_re;
                                }
                            }
                            let nr = cur_re * step_n_re - cur_im * step_n_im;
                            let ni = cur_re * step_n_im + cur_im * step_n_re;
                            cur_re = nr;
                            cur_im = ni;
                        }
                        let nrr = row_re * step_m_re - row_im * step_m_im;
                        let nri = row_re * step_m_im + row_im * step_m_re;
                        row_re = nrr;
                        row_im = nri;
                    }

                    let mag = (leak_re * leak_re + leak_im * leak_im).sqrt();
                    if mag > worst_mag {
                        worst_mag = mag;
                    }

                    if pass + 1 < passes {
                        let scale = 0.65 / active_denom;
                        let corr_re = leak_re * scale;
                        let corr_im = leak_im * scale;
                        let (mut row_re, mut row_im) = (1.0f64, 0.0f64);

                        for m in 0..NUM_PES {
                            let (mut cur_re, mut cur_im) = (row_re, row_im);
                            for n in 0..TRITS_PER_TILE {
                                w_re[m][n] -= corr_re * cur_re - corr_im * cur_im;
                                w_im[m][n] -= corr_re * cur_im + corr_im * cur_re;

                                let nr = cur_re * step_n_re - cur_im * step_n_im;
                                let ni = cur_re * step_n_im + cur_im * step_n_re;
                                cur_re = nr;
                                cur_im = ni;
                            }
                            let nrr = row_re * step_m_re - row_im * step_m_im;
                            let nri = row_re * step_m_im + row_im * step_m_re;
                            row_re = nrr;
                            row_im = nri;
                        }
                    }
                }

                if worst_mag < best_worst_jammer_mag {
                    best_worst_jammer_mag = worst_mag;
                    best_grid = grid;
                }
            } else {
                best_grid = grid;
            }
        }

        best_grid
    }

    pub fn array_factor_magnitude(
        &self,
        trits: &[[Trit; TRITS_PER_TILE]; NUM_PES],
        theta_deg: f64,
        phi_deg: f64,
        cancel_mode_rho: bool,
    ) -> f64 {
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        let rho_sign = if cancel_mode_rho { -1.0 } else { 1.0 };
        let ((step_m_re, step_m_im), (step_n_re, step_n_im)) =
            Self::spatial_steps(theta_deg, phi_deg);
        let (mut row_re, mut row_im) = (1.0f64, 0.0f64);

        for m in 0..self.nx {
            let (mut cur_re, mut cur_im) = (row_re, row_im);
            for n in 0..self.ny {
                let t = (trits[m][n] as i8 as f64) * rho_sign;
                if t != 0.0 {
                    if !Self::taegeuk_4arm_is_q_channel(m, n) {
                        re += t * cur_re;
                        im -= t * cur_im;
                    } else {
                        re += t * cur_im;
                        im += t * cur_re;
                    }
                }
                let nr = cur_re * step_n_re - cur_im * step_n_im;
                let ni = cur_re * step_n_im + cur_im * step_n_re;
                cur_re = nr;
                cur_im = ni;
            }
            let nrr = row_re * step_m_re - row_im * step_m_im;
            let nri = row_re * step_m_im + row_im * step_m_re;
            row_re = nrr;
            row_im = nri;
        }
        (re * re + im * im).sqrt()
    }
    pub fn evaluate_multi_beampattern(
        &self,
        trits: &[[Trit; TRITS_PER_TILE]; NUM_PES],
        targets: &[(f64, f64)],
        jammers: &[(f64, f64)],
        scan_phi: f64,
    ) -> MultiBeamMetrics {
        let mut active_elements = 0usize;
        for m in 0..self.nx {
            for n in 0..self.ny {
                if trits[m][n] != Trit::Zero {
                    active_elements += 1;
                }
            }
        }

        let norm_ref = TOTAL_ELEMENTS as f64;
        let mut target_gains_db = Vec::with_capacity(targets.len());
        let mut peak_target_af = 1e-12f64;

        for &(t_th, t_ph) in targets {
            let af = self.array_factor_magnitude(trits, t_th, t_ph, false);
            if af > peak_target_af {
                peak_target_af = af;
            }
            target_gains_db.push(20.0 * (af.max(1e-12) / norm_ref).log10());
        }

        let avg_target_db =
            target_gains_db.iter().sum::<f64>() / (target_gains_db.len().max(1) as f64);

        let mut jammer_gains_db = Vec::with_capacity(jammers.len());
        let mut null_depths_db = Vec::with_capacity(jammers.len());

        for &(j_th, j_ph) in jammers {
            let af = self.array_factor_magnitude(trits, j_th, j_ph, false);
            let j_db = 20.0 * (af.max(1e-12) / norm_ref).log10();
            jammer_gains_db.push(j_db);
            null_depths_db.push(avg_target_db - j_db);
        }

        let mut max_sll_af = 1e-12f64;
        let mut th = -85.0f64;
        while th <= 85.0 {
            let near_any_target = targets
                .iter()
                .any(|&(t_th, t_ph)| (t_ph - scan_phi).abs() < 1.0 && (th - t_th).abs() <= 3.5);
            if !near_any_target {
                let af = self.array_factor_magnitude(trits, th, scan_phi, false);
                if af > max_sll_af {
                    max_sll_af = af;
                }
            }
            th += 0.5;
        }
        let max_sidelobe_db = 20.0 * (max_sll_af / peak_target_af).log10();
        let lpi_saving_pct = (1.0 - (active_elements as f64 / norm_ref)) * 100.0;

        MultiBeamMetrics {
            target_gains_db,
            jammer_gains_db,
            null_depths_db,
            max_sidelobe_db,
            active_elements,
            lpi_saving_pct,
        }
    }

    pub fn print_multi_elevation_cut(
        &self,
        trits: &[[Trit; TRITS_PER_TILE]; NUM_PES],
        targets: &[(f64, f64)],
        jammers: &[(f64, f64)],
        scan_phi: f64,
    ) {
        let mut peak_af = 1e-12f64;
        for &(t_th, t_ph) in targets {
            let af = self.array_factor_magnitude(trits, t_th, t_ph, false);
            if af > peak_af {
                peak_af = af;
            }
        }

        println!(
            "  [다중 표적·다중 재머 방사 패턴 프로파일 (phi = {:.1}°, 고각 -40° ~ +50°)]",
            scan_phi
        );
        let mut th = -40.0f64;
        while th <= 50.0 {
            let af = self.array_factor_magnitude(trits, th, scan_phi, false);
            let rel_db = 20.0 * (af / peak_af).log10();
            let clamped = rel_db.max(-65.0);
            let bar_len = (((clamped + 65.0) / 65.0) * 36.0).round() as usize;
            let bar = "#".repeat(bar_len);

            let mut tag = String::new();
            for (idx, &(t_th, t_ph)) in targets.iter().enumerate() {
                if (t_ph - scan_phi).abs() < 0.1 && (th - t_th).abs() < 0.1 {
                    tag = format!(" <-- [Target #{} Main Lobe]", idx + 1);
                }
            }
            for (idx, &(j_th, j_ph)) in jammers.iter().enumerate() {
                if (j_ph - scan_phi).abs() < 0.1 && (th - j_th).abs() < 0.1 {
                    tag = format!(" <-- [Enemy Jammer #{} Deep Null]", idx + 1);
                }
            }

            println!(
                "    θ={:+5.1}° | {:6.2} dB | {:<36}{}",
                th, rel_db, bar, tag
            );
            th += 5.0;
        }
    }
}
