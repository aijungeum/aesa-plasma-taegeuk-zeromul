use crate::codec::{
    TRITS_PER_TILE, Trit, decode_base27_digits, decrypt_4arm_120, encrypt_tile, unpack_15bit_csd,
};
use std::f64::consts::PI;
use std::time::Instant;

pub const RANGE_BINS: usize = 128; // 총 거리 셀 수
pub const NUM_PULSES: usize = 72; // 1 CPI(Coherent Processing Interval) 당 펄스 수 = 72트릿
pub const DOPPLER_CHANS: usize = 36; // 접근(+v) 36채널 + 극성반전(rho=-1) 이탈(-v) 36채널 = 총 72도플러 빈

/// 3진 상보 코드 쌍(Ternary Golay Complementary Pair, 길이 72)
/// R_AA(k) + R_BB(k) = 2 * N_active * delta(k) -> 거리 사이드로브 이론적 0 달성
pub struct TernaryComplementaryCode {
    pub enc_code_a: u128,
    pub enc_code_b: u128,
    pub code_a_plain: [Trit; TRITS_PER_TILE],
    pub code_b_plain: [Trit; TRITS_PER_TILE],
    pub active_len: usize,
}

impl TernaryComplementaryCode {
    /// 길이 72의 3진 상보 코드(A, B) 생성 및 4위상팔 암호화 블록 적재
    pub fn generate(session_key: u128) -> Self {
        let mut a = vec![1i8, 1, 1, -1, 1, 1, -1, 1];
        let mut b = vec![1i8, 1, 1, -1, -1, -1, 1, -1];
        while a.len() < 64 {
            let mut next_a = a.clone();
            next_a.extend_from_slice(&b);
            let mut next_b = a.clone();
            next_b.extend(b.iter().map(|&x| -x));
            a = next_a;
            b = next_b;
        }

        let mut code_a = [Trit::Zero; TRITS_PER_TILE];
        let mut code_b = [Trit::Zero; TRITS_PER_TILE];
        for idx in 0..64 {
            code_a[idx] = if a[idx] > 0 { Trit::Pos } else { Trit::Neg };
            code_b[idx] = if b[idx] > 0 { Trit::Pos } else { Trit::Neg };
        }

        Self {
            enc_code_a: encrypt_tile(&code_a, session_key, false),
            enc_code_b: encrypt_tile(&code_b, session_key, false),
            code_a_plain: code_a,
            code_b_plain: code_b,
            active_len: 64,
        }
    }

    /// 암호화된 3진 레퍼런스 코드를 인라인 복호화하며 수신 샘플 윈도우와 무곱셈 상관 연산 수행
    #[inline(always)]
    fn correlate_encrypted_72(
        enc_code: u128,
        session_key: u128,
        rx_window: &[i32; TRITS_PER_TILE],
    ) -> i32 {
        let key_120 = session_key & ((1u128 << 120) - 1);
        let c_120 = (enc_code & ((1u128 << 120) - 1)) ^ key_120;
        let plain_120 = decrypt_4arm_120(c_120);

        let mut acc: i32 = 0;
        for blk in 0..8 {
            let x_sym = ((plain_120 >> (blk * 15)) & 0x7FFF) as u32;
            let b27_arr = unpack_15bit_csd(x_sym);
            for i in 0..3 {
                let digits = decode_base27_digits(b27_arr[i]);
                for j in 0..3 {
                    let pos = blk * 9 + i * 3 + j;
                    let d = digits[j];
                    if d != 1 {
                        let sample = rx_window[pos];
                        acc += if d == 0 { -sample } else { sample };
                    }
                }
            }
        }
        acc
    }

    /// 짝수(A)·홀수(B) 펄스 쌍 수신 에코를 각각 무곱셈 펄스 압축 후 합산하여 사이드로브 상쇄
    pub fn compress_complementary_pair(
        &self,
        session_key: u128,
        rx_echo_a: &[i32; RANGE_BINS + TRITS_PER_TILE],
        rx_echo_b: &[i32; RANGE_BINS + TRITS_PER_TILE],
    ) -> [i32; RANGE_BINS] {
        let mut compressed = [0i32; RANGE_BINS];
        for r in 0..RANGE_BINS {
            let mut win_a = [0i32; TRITS_PER_TILE];
            let mut win_b = [0i32; TRITS_PER_TILE];
            win_a.copy_from_slice(&rx_echo_a[r..r + TRITS_PER_TILE]);
            win_b.copy_from_slice(&rx_echo_b[r..r + TRITS_PER_TILE]);

            let corr_a = Self::correlate_encrypted_72(self.enc_code_a, session_key, &win_a);
            let corr_b = Self::correlate_encrypted_72(self.enc_code_b, session_key, &win_b);
            compressed[r] = corr_a + corr_b;
        }
        compressed
    }
}
/// 72-펄스 Zero-MUL 복소 도플러 필터 뱅크 (MTD) 및 3-펄스 MTI 클러터 제거기
pub struct ZeroMulDopplerBank {
    pub enc_basis_cos: [u128; DOPPLER_CHANS], // 실수부(C_k) 3진 기저 암호화 블록
    pub enc_basis_sin: [u128; DOPPLER_CHANS], // 허수부(S_k) 3진 기저 암호화 블록
}

pub struct DetectedTarget {
    pub range_bin: usize,
    pub doppler_bin: isize, // 양수(+): 접근 표적, 음수(-): 이탈 표적
    pub snr_power: u64,
}

impl ZeroMulDopplerBank {
    /// 72-펄스 CPI 도플러 기저 함수(cos/sin)를 3진 트릿({-1, 0, +1})으로 양자화·암호화
    pub fn new(session_key: u128) -> Self {
        let mut enc_basis_cos = [0u128; DOPPLER_CHANS];
        let mut enc_basis_sin = [0u128; DOPPLER_CHANS];

        for k in 0..DOPPLER_CHANS {
            let mut trits_c = [Trit::Zero; TRITS_PER_TILE];
            let mut trits_s = [Trit::Zero; TRITS_PER_TILE];
            for n in 0..NUM_PULSES {
                let phase = 2.0 * PI * (k as f64) * (n as f64) / (NUM_PULSES as f64);
                let c = phase.cos();
                let s = phase.sin();
                trits_c[n] = if c > 0.35 {
                    Trit::Pos
                } else if c < -0.35 {
                    Trit::Neg
                } else {
                    Trit::Zero
                };
                trits_s[n] = if s > 0.35 {
                    Trit::Pos
                } else if s < -0.35 {
                    Trit::Neg
                } else {
                    Trit::Zero
                };
            }
            enc_basis_cos[k] = encrypt_tile(&trits_c, session_key, false);
            enc_basis_sin[k] = encrypt_tile(&trits_s, session_key, false);
        }

        Self {
            enc_basis_cos,
            enc_basis_sin,
        }
    }

    /// 비트 시프트 전용 3-펄스 MTI 클러터 소거기: y[p] = x[p] - 2*x[p-1] + x[p-2]
    pub fn apply_3pulse_mti(
        cpi_cube: &[[i32; RANGE_BINS]; NUM_PULSES],
    ) -> [[i32; RANGE_BINS]; NUM_PULSES] {
        let mut mti_out = [[0i32; RANGE_BINS]; NUM_PULSES];
        for p in 2..NUM_PULSES {
            for r in 0..RANGE_BINS {
                mti_out[p][r] = cpi_cube[p][r] - (cpi_cube[p - 1][r] << 1) + cpi_cube[p - 2][r];
            }
        }
        mti_out
    }

    /// 복소 I/Q 슬로우타임 벡터에 대해 접근(+k) 및 극성반전(rho=-1) 이탈(-k) 동시 산출
    /// 곱셈기 0개(부호 반전 가감산 + 알파-맥스 근사 크기 연산만 사용)
    fn eval_complex_doppler_pair(
        &self,
        session_key: u128,
        k: usize,
        slow_i: &[i32; NUM_PULSES],
        slow_q: &[i32; NUM_PULSES],
    ) -> (u64, u64) {
        let key_120 = session_key & ((1u128 << 120) - 1);
        let plain_c = decrypt_4arm_120((self.enc_basis_cos[k] & ((1u128 << 120) - 1)) ^ key_120);
        let plain_s = decrypt_4arm_120((self.enc_basis_sin[k] & ((1u128 << 120) - 1)) ^ key_120);

        let mut ic_sum: i64 = 0; // sum(I * C_k)
        let mut qs_sum: i64 = 0; // sum(Q * S_k)
        let mut qc_sum: i64 = 0; // sum(Q * C_k)
        let mut is_sum: i64 = 0; // sum(I * S_k)

        for blk in 0..8 {
            let xc = ((plain_c >> (blk * 15)) & 0x7FFF) as u32;
            let xs = ((plain_s >> (blk * 15)) & 0x7FFF) as u32;
            let b27_c = unpack_15bit_csd(xc);
            let b27_s = unpack_15bit_csd(xs);

            for i in 0..3 {
                let dc = decode_base27_digits(b27_c[i]);
                let ds = decode_base27_digits(b27_s[i]);
                for j in 0..3 {
                    let pos = blk * 9 + i * 3 + j;
                    let si = slow_i[pos] as i64;
                    let sq = slow_q[pos] as i64;

                    if dc[j] != 1 {
                        let sgn = dc[j] == 0;
                        ic_sum += if sgn { -si } else { si };
                        qc_sum += if sgn { -sq } else { sq };
                    }
                    if ds[j] != 1 {
                        let sgn = ds[j] == 0;
                        qs_sum += if sgn { -sq } else { sq };
                        is_sum += if sgn { -si } else { si };
                    }
                }
            }
        }

        // 접근 표적 (+k): exp(-j*w*n) 상관 -> Re = IC + QS, Im = QC - IS
        let re_app = (ic_sum + qs_sum).unsigned_abs();
        let im_app = (qc_sum - is_sum).unsigned_abs();
        let (max_a, min_a) = if re_app >= im_app {
            (re_app, im_app)
        } else {
            (im_app, re_app)
        };
        // 무곱셈 Alpha-Max + Beta-Min 복소 크기 근사: max + 3/8 * min
        let mag_approaching = max_a + (min_a >> 2) + (min_a >> 3);

        // 이탈 표적 (-k, S_k 극성 반전): exp(+j*w*n) 상관 -> Re = IC - QS, Im = QC + IS
        let re_rec = (ic_sum - qs_sum).unsigned_abs();
        let im_rec = (qc_sum + is_sum).unsigned_abs();
        let (max_r, min_r) = if re_rec >= im_rec {
            (re_rec, im_rec)
        } else {
            (im_rec, re_rec)
        };
        let mag_receding = max_r + (min_r >> 2) + (min_r >> 3);

        (mag_approaching, mag_receding)
    }
    /// 2.25(9/4) 바닥 경계 CFAR 임계값 기반 2D 거리-도플러 표적 자동 탐지
    pub fn detect_range_doppler_targets(
        &self,
        session_key: u128,
        mti_cube_i: &[[i32; RANGE_BINS]; NUM_PULSES],
        mti_cube_q: &[[i32; RANGE_BINS]; NUM_PULSES],
    ) -> Vec<DetectedTarget> {
        let mut rd_map = vec![vec![0u64; DOPPLER_CHANS * 2]; RANGE_BINS];
        let mut max_peak: u64 = 0;

        for r in 0..RANGE_BINS {
            let mut slow_i = [0i32; NUM_PULSES];
            let mut slow_q = [0i32; NUM_PULSES];
            for p in 0..NUM_PULSES {
                slow_i[p] = mti_cube_i[p][r];
                slow_q[p] = mti_cube_q[p][r];
            }

            for k in 1..DOPPLER_CHANS {
                let (mag_app, mag_rec) =
                    self.eval_complex_doppler_pair(session_key, k, &slow_i, &slow_q);

                rd_map[r][k] = mag_app;
                rd_map[r][DOPPLER_CHANS + k] = mag_rec;

                if mag_app > max_peak {
                    max_peak = mag_app;
                }
                if mag_rec > max_peak {
                    max_peak = mag_rec;
                }
            }
        }

        // 최대 피크 대비 2.25(9/4) 역비례 동적 CFAR 임계값 (피크의 4/9 = 44.4% 이상 진성 표적만 추출)
        let cfar_threshold = (max_peak << 2) / 9;

        let mut detections = Vec::new();
        for r in 1..(RANGE_BINS - 1) {
            for k in 2..(DOPPLER_CHANS - 1) {
                // 접근(+v) 2D 국소 최대값(거리 ±1, 도플러 ±1) 검사
                let v_app = rd_map[r][k];
                if v_app > cfar_threshold
                    && v_app >= rd_map[r - 1][k]
                    && v_app >= rd_map[r + 1][k]
                    && v_app >= rd_map[r][k - 1]
                    && v_app >= rd_map[r][k + 1]
                {
                    detections.push(DetectedTarget {
                        range_bin: r,
                        doppler_bin: k as isize,
                        snr_power: v_app,
                    });
                }

                // 이탈(-v) 2D 국소 최대값(거리 ±1, 도플러 ±1) 검사
                let idx_rec = DOPPLER_CHANS + k;
                let v_rec = rd_map[r][idx_rec];
                if v_rec > cfar_threshold
                    && v_rec >= rd_map[r - 1][idx_rec]
                    && v_rec >= rd_map[r + 1][idx_rec]
                    && v_rec >= rd_map[r][idx_rec - 1]
                    && v_rec >= rd_map[r][idx_rec + 1]
                {
                    detections.push(DetectedTarget {
                        range_bin: r,
                        doppler_bin: -(k as isize),
                        snr_power: v_rec,
                    });
                }
            }
        }
        detections
    }
}
/// 광대역 펄스 압축 + 72-펄스 MTI/MTD 통합 시뮬레이션 실행 엔트리
pub fn run_range_doppler_simulation(session_key: u128) {
    println!("\n[8] 광대역 3진 상보 코드 펄스 압축 & 72-펄스 Zero-MUL 도플러(MTI/MTD) 검증");

    let comp_code = TernaryComplementaryCode::generate(session_key);
    let doppler_bank = ZeroMulDopplerBank::new(session_key);

    // 시나리오 설정:
    // - 정지 지형 클러터: 거리 셀 r = 30 (매우 강한 반사 진폭 +400, 속도 v = 0)
    // - 이동 표적 #1    : 거리 셀 r = 52, 접근 속도 도플러 빈 +12 (진폭 45)
    // - 이동 표적 #2    : 거리 셀 r = 94, 이탈 속도 도플러 빈 -21 (진폭 40)
    let clutter_bin = 30usize;
    let tgt1_bin = 52usize;
    let tgt1_doppler = 12.0f64;
    let tgt2_bin = 94usize;
    let tgt2_doppler = -21.0f64;

    let mut cpi_comp_i = [[0i32; RANGE_BINS]; NUM_PULSES];
    let mut cpi_comp_q = [[0i32; RANGE_BINS]; NUM_PULSES];
    let t_start = Instant::now();

    for p in 0..NUM_PULSES {
        let mut rx_ai = [0i32; RANGE_BINS + TRITS_PER_TILE];
        let mut rx_bi = [0i32; RANGE_BINS + TRITS_PER_TILE];
        let mut rx_aq = [0i32; RANGE_BINS + TRITS_PER_TILE];
        let mut rx_bq = [0i32; RANGE_BINS + TRITS_PER_TILE];

        // 1) 정지 클러터 에코 (위상 변화 없음: I = +400, Q = 0)
        for chip in 0..TRITS_PER_TILE {
            rx_ai[clutter_bin + chip] += (comp_code.code_a_plain[chip] as i32) * 400;
            rx_bi[clutter_bin + chip] += (comp_code.code_b_plain[chip] as i32) * 400;
        }

        // 2) 이동 표적 #1 (접근 표적, 도플러 +12 -> exp(+j * 2pi * 12 * p / 72))
        let phi1 = 2.0 * PI * tgt1_doppler * (p as f64) / (NUM_PULSES as f64);
        let i1 = (45.0 * phi1.cos()).round() as i32;
        let q1 = (45.0 * phi1.sin()).round() as i32;
        for chip in 0..TRITS_PER_TILE {
            rx_ai[tgt1_bin + chip] += (comp_code.code_a_plain[chip] as i32) * i1;
            rx_bi[tgt1_bin + chip] += (comp_code.code_b_plain[chip] as i32) * i1;
            rx_aq[tgt1_bin + chip] += (comp_code.code_a_plain[chip] as i32) * q1;
            rx_bq[tgt1_bin + chip] += (comp_code.code_b_plain[chip] as i32) * q1;
        }

        // 3) 이동 표적 #2 (이탈 표적, 도플러 -21 -> exp(-j * 2pi * 21 * p / 72))
        let phi2 = 2.0 * PI * tgt2_doppler * (p as f64) / (NUM_PULSES as f64);
        let i2 = (40.0 * phi2.cos()).round() as i32;
        let q2 = (40.0 * phi2.sin()).round() as i32;
        for chip in 0..TRITS_PER_TILE {
            rx_ai[tgt2_bin + chip] += (comp_code.code_a_plain[chip] as i32) * i2;
            rx_bi[tgt2_bin + chip] += (comp_code.code_b_plain[chip] as i32) * i2;
            rx_aq[tgt2_bin + chip] += (comp_code.code_a_plain[chip] as i32) * q2;
            rx_bq[tgt2_bin + chip] += (comp_code.code_b_plain[chip] as i32) * q2;
        }

        // I/Q 채널 무곱셈 3진 상보 코드 펄스 압축 실행
        cpi_comp_i[p] = comp_code.compress_complementary_pair(session_key, &rx_ai, &rx_bi);
        cpi_comp_q[p] = comp_code.compress_complementary_pair(session_key, &rx_aq, &rx_bq);
    }

    // 3-펄스 MTI 클러터 소거 및 72-펄스 Zero-MUL 복소 도플러 필터 뱅크(MTD) 탐지
    let mti_cube_i = ZeroMulDopplerBank::apply_3pulse_mti(&cpi_comp_i);
    let mti_cube_q = ZeroMulDopplerBank::apply_3pulse_mti(&cpi_comp_q);
    let detections =
        doppler_bank.detect_range_doppler_targets(session_key, &mti_cube_i, &mti_cube_q);
    let elapsed = t_start.elapsed();

    // 정지 클러터 억제율(dB) 계산
    let raw_clutter_peak = cpi_comp_i[10][clutter_bin].abs().max(1) as f64;
    let mti_clutter_res = mti_cube_i[10][clutter_bin].abs() as f64;
    let clutter_suppression_db = 20.0 * (raw_clutter_peak / mti_clutter_res.max(1e-6)).log10();

    println!(
        "  - 3진 상보 코드 압축비  : {} 칩 (LPI 차단 8칩 제외 -> 64칩 무곱셈 상관 압축)",
        comp_code.active_len
    );
    println!(
        "  - 정지 클러터(r=30) 억제: 압축 피크 {:.0} -> MTI 후 {:.0} (억제율: {:.1} dB, 완전 소거)",
        raw_clutter_peak, mti_clutter_res, clutter_suppression_db
    );
    println!(
        "  - 전체 72-펄스 CPI 처리 : {:?} (I/Q 펄스 압축 + MTI + 72채널 복소 도플러 완결)",
        elapsed
    );
    println!(
        "  - 2.25 CFAR 자동 탐지 결과 (총 {}기 포착):",
        detections.len()
    );
    for (idx, d) in detections.iter().enumerate() {
        let dir = if d.doppler_bin > 0 {
            "접근(+v)"
        } else {
            "이탈(-v)"
        };
        println!(
            "    * 표적 #{}: 거리 셀 r = {:3} | 도플러 빈 = {:+3} [{}] | 탐지 강도 = {}",
            idx + 1,
            d.range_bin,
            d.doppler_bin,
            dir,
            d.snr_power
        );
    }
}
