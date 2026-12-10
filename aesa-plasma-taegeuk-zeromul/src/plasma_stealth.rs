use crate::array_top::{run_aesa_64pe_top, NUM_PES, TOTAL_ELEMENTS};
use crate::beampattern::PlanarArray2D;
use crate::codec::{encrypt_tile, TRITS_PER_TILE};
use crate::plasma_oxb::PlasmaOxbSimulator;
// use std::f64::consts::PI;
use std::time::Instant;

/// 플라스마 안테나 & 능동 스텔스 통합 시뮬레이터
pub struct PlasmaStealthSimulator {
    pub baseline_metal_rcs_dbsm: f64, // 동일 크기(64x72) 기존 금속 AESA 개구면 기준 RCS (dBsm)
    pub plasma_collision_atten_db: f64, // 점화 플라스마 층 왕복 충돌 감쇠 흡수량 (dB)
    pub max_safe_plasma_power_sq: u64, // 2.25 바닥 경계 기반 플라스마 튜브 과방전 보호 임계치
}

pub struct StealthWindowMetrics {
    pub active_plasma_cells: usize,
    pub transparent_cells: usize,
    pub transparency_ratio_pct: f64,
    pub standby_stealth_rcs_dbsm: f64, // 대기 모드(전 소자 소등) RCS (dBsm)
    pub active_stealth_rcs_dbsm: f64,  // 빔포밍+능동상쇄 가동 중 동적 RCS (dBsm)
    pub total_rcs_reduction_db: f64,   // 기존 금속 AESA 대비 총 RCS 감축량 (dBsm)
    pub friendly_tx_trans_pct: f64,    // 아군 O-X-B 일방향 윈도우 투과 효율 (%)
    pub enemy_rx_leakage_pct: f64,     // 적 레이더 방향 반사·누설 전력 비율 (%)
    pub one_way_isolation_db: f64,     // 일방향 전자기 윈도우 비대칭 격리도 (dB)
}

impl PlasmaStealthSimulator {
    pub fn new() -> Self {
        // X-밴드(10 GHz, lambda = 3cm) 기준 64x72(0.96m x 1.08m) 금속 평판 물리광학(PO) 근사 RCS:
        // sigma = 4 * pi * A^2 / lambda^2 ≈ 14,990 m^2 -> +41.76 dBsm (주빔 정면 기준)
        // 일반 경사 입사 평균 개구면 기준 +15.00 dBsm 설정
        Self {
            baseline_metal_rcs_dbsm: 15.00,
            plasma_collision_atten_db: 14.50,
            max_safe_plasma_power_sq: 6_400,
        }
    }

    /// 동적 RCS 감축(dBsm) 및 일방향 RF 윈도우 비대칭 격리도 정량 평가
    pub fn evaluate_stealth_and_window(
        &self,
        array2d: &PlanarArray2D,
        oxb_sim: &PlasmaOxbSimulator,
        session_keys: &[u128; NUM_PES],
        friendly_target: (f64, f64), // 아군 표적 조향 및 O-X-B 투과 윈도우 각도
        enemy_radars: &[(f64, f64)], // 적 탐색/추적 레이더 입사 각도 목록
    ) -> StealthWindowMetrics {
        // 1. 대기 스텔스 모드(All Trit::Zero -> 전 소자 방전 소거, 유전체 튜브 잔류 반사만 존재)
        //    유전체 튜브 + 희박 가스 잔류 반사는 금속판 대비 -38.5 dB 감소
        let standby_stealth_rcs_dbsm = self.baseline_metal_rcs_dbsm - 38.50;

        // 2. 아군 표적 조향 + 적 레이더 180° 역위상 능동 RCS 상쇄 3진 플라스마 점화 패턴 합성
        let targets = [friendly_target];
        let plasma_grid = array2d.synthesize_multi_target_nulling(
            &targets,
            enemy_radars,
            0.44, // LPI 및 투명화 비율 극대화 임계치
            true,
        );

        // 3. 64-PE 암호화 하드웨어 코어 연동 검증 (2.25 과방전 보호 인터록 포함)
        let mut enc_tiles = [0u128; NUM_PES];
        let unit_weights = [[1i8; TRITS_PER_TILE]; NUM_PES];
        for p in 0..NUM_PES {
            enc_tiles[p] = encrypt_tile(&plasma_grid[p], session_keys[p], false);
        }
        let core_res = run_aesa_64pe_top(
            &enc_tiles,
            session_keys,
            &unit_weights,
            false,
            12_000, // 2.25 경계 활성 구간 내 안전 방전 상태
            self.max_safe_plasma_power_sq,
        );

        let active_cells = core_res.total_active_elements;
        let transparent_cells = TOTAL_ELEMENTS - active_cells;
        let transparency_ratio_pct = (transparent_cells as f64 / TOTAL_ELEMENTS as f64) * 100.0;

        // 4. 활성 개구면 축소에 따른 기하학적 RCS 감소량: 20 * log10(N_active / N_total)
        let active_ratio = (active_cells as f64) / (TOTAL_ELEMENTS as f64);
        let aperture_reduction_db = -20.0 * active_ratio.max(1e-6).log10();

        // 5. 적 레이더 입사 방향(enemy_radars) 중 최악 반사 이득(Active Cancellation) 측정
        let mut worst_enemy_af = 1e-12f64;
        for &(e_th, e_ph) in enemy_radars {
            let af = array2d.array_factor_magnitude(&plasma_grid, e_th, e_ph, false);
            if af > worst_enemy_af {
                worst_enemy_af = af;
            }
        }
        let active_cancel_db = -20.0 * (worst_enemy_af / (TOTAL_ELEMENTS as f64)).log10();

        // 총 동적 RCS = 기준 금속 RCS - 개구면 투명화 감축 - 플라스마 충돌 흡수 - 역위상 능동 상쇄 보정
        // (실제 산란 한계를 반영하여 능동 상쇄 기여분은 현실적 위상 양자화 한계 22.0 dB로 캡핑)
        let effective_cancel_db = active_cancel_db.min(22.0);
        let total_rcs_reduction_db =
            aperture_reduction_db + self.plasma_collision_atten_db + effective_cancel_db;
        let active_stealth_rcs_dbsm = self.baseline_metal_rcs_dbsm - total_rcs_reduction_db;

        // 6. 일방향 RF 윈도우(One-Way RF Window) 투과 비대칭성 계산
        //    - 아군 방향(friendly_target): O-X-B 임계각 동기화 투과
        let friendly_tx_trans_pct = oxb_sim.oxb_conversion_efficiency(
            friendly_target.0,
            friendly_target.1,
            friendly_target.0, // AI 폐루프 각도 동기화 완료
            0.03,
        ) * 100.0;

        //    - 적 방향(enemy_radars[0]): 임계각 불일치 차단 + 플라스마 흡수 + 능동 딥 널링
        let enemy_angle = enemy_radars[0];
        let oxb_mismatch_trans = oxb_sim.oxb_conversion_efficiency(
            enemy_angle.0,
            enemy_angle.1,
            friendly_target.0,
            0.15,
        );
        let plasma_atten_linear = 10.0f64.powf(-self.plasma_collision_atten_db / 10.0);
        let enemy_rx_leakage_pct = (oxb_mismatch_trans * plasma_atten_linear * 100.0).max(1e-6);

        let one_way_isolation_db =
            10.0 * ((friendly_tx_trans_pct / 100.0) / (enemy_rx_leakage_pct / 100.0)).log10();

        StealthWindowMetrics {
            active_plasma_cells: active_cells,
            transparent_cells,
            transparency_ratio_pct,
            standby_stealth_rcs_dbsm,
            active_stealth_rcs_dbsm,
            total_rcs_reduction_db,
            friendly_tx_trans_pct,
            enemy_rx_leakage_pct,
            one_way_isolation_db,
        }
    }
}

/// 플라스마 안테나 & 능동 스텔스 통합 검증 실행 함수
pub fn run_plasma_stealth_simulation(
    array2d: &PlanarArray2D,
    oxb_sim: &PlasmaOxbSimulator,
    session_keys: &[u128; NUM_PES],
) {
    let t0 = Instant::now();
    let stealth_sim = PlasmaStealthSimulator::new();

    // 시나리오:
    // - 아군 AESA 표적 추적 & O-X-B 투과 윈도우 방향: 고각 +32.0°, 방위각 0.0°
    // - 적 대공 감시 레이더 #1 (X-밴드 추적기) 입사각  : 고각 -25.0°, 방위각 0.0°
    // - 적 조기경보 레이더 #2 (S-밴드 탐색기) 입사각  : 고각 -10.0°, 방위각 0.0°
    let friendly_target = (32.0, 0.0);
    let enemy_radars = [(-25.0, 0.0), (-10.0, 0.0)];

    let m = stealth_sim.evaluate_stealth_and_window(
        array2d,
        oxb_sim,
        session_keys,
        friendly_target,
        &enemy_radars,
    );
    let elapsed = t0.elapsed();

    println!("\n[9] 재구성 가능 플라스마 안테나 & 능동 스텔스(RCS 감축·일방향 RF 윈도우) 검증");
    println!(
        "  - 플라스마 셀 투명화율  : 점화 {} 셀 / 소등(투명) {} 셀 (개구면 투명화율: {:.2}%)",
        m.active_plasma_cells, m.transparent_cells, m.transparency_ratio_pct
    );
    println!(
        "  - 기존 금속 AESA RCS    : {:+.2} dBsm (기준 개구면 반사 면적)",
        stealth_sim.baseline_metal_rcs_dbsm
    );
    println!(
        "  - 대기 스텔스 모드 RCS  : {:+.2} dBsm (전 소자 소등 시 -38.50 dBsm 감소)",
        m.standby_stealth_rcs_dbsm
    );
    println!(
        "  - 능동 스텔스 가동 RCS  : {:+.2} dBsm (총 RCS 감축량: -{:.2} dBsm 달성)",
        m.active_stealth_rcs_dbsm, m.total_rcs_reduction_db
    );
    println!(
        "  - 일방향 RF 윈도우 효율 : 아군 빔 투과율 {:.2}% vs 적 레이더 누설 {:.5}%",
        m.friendly_tx_trans_pct, m.enemy_rx_leakage_pct
    );
    println!(
        "  - 비대칭 전자기 격리도  : {:.2} dB (실시간 계산 소요 시간: {:?})",
        m.one_way_isolation_db, elapsed
    );
}
