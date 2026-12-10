// cargo run --release

mod array_top;
mod beampattern;
mod clutter_model;
mod codec;
mod jamming_env;
mod pe_core;
mod plasma_oxb;
mod plasma_stealth;
mod range_doppler;
mod hw_impairment;

use array_top::{run_aesa_64pe_top, NUM_PES, TOTAL_ELEMENTS};
use beampattern::PlanarArray2D;
use codec::{encrypt_tile, Trit, TRITS_PER_TILE};
use std::time::Instant;

struct LcgRng(u64);
impl LcgRng {
    fn next_u32(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 32) as u32
    }
}

fn main() {
    println!("=========================================================================");
    println!(" [4,608소자(64-PE) 태극 Zero-MUL AESA 레이더 실시간 시뮬레이터]");
    println!("=========================================================================\n");

    let mut session_keys = [0u128; NUM_PES];
    let mut steering_weights = [[1i8; TRITS_PER_TILE]; NUM_PES];
    let mut rng = LcgRng(2026_1209_001);

    for p in 0..NUM_PES {
        session_keys[p] = 0xA5A5_1234_5678_9ABC_DEF0_0F1E_2D3Cu128.wrapping_add(p as u128);
        for t in 0..TRITS_PER_TILE {
            steering_weights[p][t] = ((rng.next_u32() % 3) + 1) as i8;
        }
    }

    let mut enc_tiles = [0u128; NUM_PES];
    let mut expected_active_trits = 0usize;

    for p in 0..NUM_PES {
        let mut tile_trits = [Trit::Zero; TRITS_PER_TILE];
        for t in 0..TRITS_PER_TILE {
            let r = rng.next_u32() % 100;
            tile_trits[t] = if r < 25 {
                expected_active_trits += 1;
                Trit::Pos
            } else if r < 35 {
                expected_active_trits += 1;
                Trit::Neg
            } else {
                Trit::Zero
            };
        }
        enc_tiles[p] = encrypt_tile(&tile_trits, session_keys[p], false);
    }

    let r_floor_sq = 6_400u64;
    let dist_sq_edge = 10_000u64;

    // [1] 다중 표적 추적 (+1) & LPI 소비전력 절감률 검증
    let t0 = Instant::now();
    let res_track = run_aesa_64pe_top(
        &enc_tiles,
        &session_keys,
        &steering_weights,
        false,
        dist_sq_edge,
        r_floor_sq,
    );
    let elapsed_track = t0.elapsed();

    // [2] 적 재밍 실시간 180도 역위상 상쇄 (-1) 검증
    let t1 = Instant::now();
    let res_cancel = run_aesa_64pe_top(
        &enc_tiles,
        &session_keys,
        &steering_weights,
        true,
        dist_sq_edge,
        r_floor_sq,
    );
    let elapsed_cancel = t1.elapsed();

    println!("[1] 다중 표적 추적(+1) 및 LPI 저피탐 전력 절감 검증");
    println!(
        "  - 전체 T/R 소자 수      : {} 개 (64 PE x 72 트릿)",
        TOTAL_ELEMENTS
    );
    println!(
        "  - LPI 실제 활성 소자 수 : {} 개 (이론치: {} 개)",
        res_track.total_active_elements, expected_active_trits
    );
    println!(
        "  - LPI 송신 전력 절감률  : {:.2}% (Zero 트릿 하드웨어 전력 차단)",
        res_track.lpi_power_saving_pct
    );
    println!(
        "  - 다중 표적 빔포밍 합산 : {:+} (소요 시간: {:?})",
        res_track.array_beam_sum, elapsed_track
    );
    println!(
        "  - Tile[0] LPI 활성마스크: 0x{:018X}\n",
        res_track.tile0_tx_mask
    );

    println!("[2] 적 재밍(Jamming) 실시간 180도 역위상 상쇄(-1) 검증");
    println!(
        "  - 역위상 상쇄 빔포밍 합 : {:+} (소요 시간: {:?})",
        res_cancel.array_beam_sum, elapsed_cancel
    );
    println!(
        "  - 전자기파 중첩 잔류합  : {} (완전 상쇄 여부: {})\n",
        res_track.array_beam_sum + res_cancel.array_beam_sum,
        res_track.array_beam_sum + res_cancel.array_beam_sum == 0
    );

    // [3] 2.25(9/4) 바닥 경계 침범 인터록 검증
    let res_breach = run_aesa_64pe_top(
        &enc_tiles,
        &session_keys,
        &steering_weights,
        false,
        4_000,
        r_floor_sq,
    );

    println!("[3] 2.25(9/4) 안전 포락선 바닥 경계 침범 인터록 검증");
    println!(
        "  - 경계 통과 / 활성 상태 : pass={}, edge={}",
        res_breach.safety_envelope_pass, res_breach.edge_active_zone
    );
    println!(
        "  - 강제 차단 후 활성 소자: {} 개 (전력 절감률: {:.2}%)",
        res_breach.total_active_elements, res_breach.lpi_power_saving_pct
    );
    println!(
        "  - Tile[0] 차단 마스크   : 0x{:018X}\n",
        res_breach.tile0_tx_mask
    );

    // [4] 10,000 프레임 연속 빔포밍 처리량 벤치마크
    let num_frames = 10_000;
    let mut acc_guard: i64 = 0;
    let bench_start = Instant::now();
    for f in 0..num_frames {
        let out = run_aesa_64pe_top(
            &enc_tiles,
            &session_keys,
            &steering_weights,
            (f & 1) == 1,
            dist_sq_edge,
            r_floor_sq,
        );
        acc_guard = acc_guard.wrapping_add(out.array_beam_sum as i64);
    }
    let bench_elapsed = bench_start.elapsed();
    let fps = num_frames as f64 / bench_elapsed.as_secs_f64();
    let elements_per_sec = (num_frames * TOTAL_ELEMENTS) as f64 / bench_elapsed.as_secs_f64();

    println!("[4] 대규모 4,608소자 실시간 연속 빔포밍 처리량 벤치마크");
    println!(
        "  - 처리 프레임 수        : {} 프레임 (누적 검증값: {})",
        num_frames, acc_guard
    );
    println!(
        "  - 총 소요 시간          : {:.3} ms",
        bench_elapsed.as_secs_f64() * 1000.0
    );
    println!(
        "  - 프레임 처리 속도      : {:.1} FPS (프레임당 {:.2} µs)",
        fps,
        (bench_elapsed.as_secs_f64() * 1e6) / num_frames as f64
    );
    println!(
        "  - 소자 연산 처리량      : {:.2} 백만 소자·연산/초\n",
        elements_per_sec / 1e6
    );

    // [5] 단일 표적 + 단일 재머 2D 평면 배열 빔포밍 검증
    let array2d = PlanarArray2D::new();
    let single_target = [(15.0, 0.0)];
    let single_jammer = [(-20.0, 0.0)];

    let s_before =
        array2d.synthesize_multi_target_nulling(&single_target, &single_jammer, 0.35, false);
    let s_met_before =
        array2d.evaluate_multi_beampattern(&s_before, &single_target, &single_jammer, 0.0);

    let s_after =
        array2d.synthesize_multi_target_nulling(&single_target, &single_jammer, 0.35, true);
    let s_met_after =
        array2d.evaluate_multi_beampattern(&s_after, &single_target, &single_jammer, 0.0);

    println!("[5] 단일 표적(+15°) + 단일 재머(-20°) 2D 평면 배열 빔포밍 검증");
    println!(
        "  - [널링 전] 주빔: {:6.2} dB | 재밍: {:6.2} dB | 널링 깊이: {:5.2} dB",
        s_met_before.target_gains_db[0],
        s_met_before.jammer_gains_db[0],
        s_met_before.null_depths_db[0]
    );
    println!(
        "  - [널링 후] 주빔: {:6.2} dB | 재밍: {:6.2} dB | 널링 깊이: {:5.2} dB (개선: {:+.2} dB)",
        s_met_after.target_gains_db[0],
        s_met_after.jammer_gains_db[0],
        s_met_after.null_depths_db[0],
        s_met_after.null_depths_db[0] - s_met_before.null_depths_db[0]
    );
    println!(
        "  - 전 각도 최대 SLL      : {:.2} dB | LPI 활성: {} / {} 개 (전력 절감률: {:.2}%)\n",
        s_met_after.max_sidelobe_db,
        s_met_after.active_elements,
        TOTAL_ELEMENTS,
        s_met_after.lpi_saving_pct
    );

    // [6] 다중 표적(2기) 동시 추적 + 다중 재밍원(3기) 동시 딥 널링 검증
    let multi_targets = [(15.0, 0.0), (35.0, 0.0)];
    let multi_jammers = [(-30.0, 0.0), (-10.0, 0.0), (5.0, 0.0)];

    let m_before =
        array2d.synthesize_multi_target_nulling(&multi_targets, &multi_jammers, 0.38, false);
    let m_met_before =
        array2d.evaluate_multi_beampattern(&m_before, &multi_targets, &multi_jammers, 0.0);

    let m_after =
        array2d.synthesize_multi_target_nulling(&multi_targets, &multi_jammers, 0.38, true);
    let m_met_after =
        array2d.evaluate_multi_beampattern(&m_after, &multi_targets, &multi_jammers, 0.0);

    println!("[6] 다중 표적(2기) 동시 추적 + 다중 재밍원(3기) 동시 딥 널링 검증");
    println!(
        "  - 동시 추적 표적 주빔   : 표적#1(+15°)={:6.2} dB | 표적#2(+35°)={:6.2} dB",
        m_met_after.target_gains_db[0], m_met_after.target_gains_db[1]
    );
    for j in 0..multi_jammers.len() {
        println!(
            "  - 재머 #{} ({:+5.1}°) 널링: 전 {:5.2} dB -> 후 {:5.2} dB (추가 억제 {:+.2} dB)",
            j + 1,
            multi_jammers[j].0,
            m_met_before.null_depths_db[j],
            m_met_after.null_depths_db[j],
            m_met_after.null_depths_db[j] - m_met_before.null_depths_db[j]
        );
    }
    println!(
        "  - 전 각도 최대 SLL      : {:.2} dB | LPI 활성: {} / {} 개 (전력 절감률: {:.2}%)\n",
        m_metrics_sll(&m_met_after),
        m_met_after.active_elements,
        TOTAL_ELEMENTS,
        m_met_after.lpi_saving_pct
    );

    // 64-PE 암호화 코어 연동 정합성 교차 검증
    let mut enc_multi_tiles = [0u128; NUM_PES];
    let unit_weights = [[1i8; TRITS_PER_TILE]; NUM_PES];
    for p in 0..NUM_PES {
        enc_multi_tiles[p] = encrypt_tile(&m_after[p], session_keys[p], false);
    }
    let res_multi_core = run_aesa_64pe_top(
        &enc_multi_tiles,
        &session_keys,
        &unit_weights,
        false,
        dist_sq_edge,
        r_floor_sq,
    );
    println!(
        "  - 64-PE 암호화 코어 연동: 활성 소자 {} 개 일치({}), 빔 합산 {:+}\n",
        res_multi_core.total_active_elements,
        res_multi_core.total_active_elements == m_met_after.active_elements,
        res_multi_core.array_beam_sum
    );

    array2d.print_multi_elevation_cut(&m_after, &multi_targets, &multi_jammers, 0.0);

    // [7] Plasma O-X-B 밀도 요동(난류) 실시간 폐루프(Closed-Loop) 추적 검증
    let plasma_sim = plasma_oxb::PlasmaOxbSimulator::new();
    plasma_sim.run_closed_loop_tracking(&array2d, &session_keys);

    // [8] 광대역 3진 상보 코드 펄스 압축 & 72-펄스 Zero-MUL 도플러(MTI/MTD) 검증
    range_doppler::run_range_doppler_simulation(session_keys[0]);

    // [9] 재구성 가능 플라스마 안테나 & 능동 스텔스(RCS 감축·일방향 RF 윈도우) 검증
    plasma_stealth::run_plasma_stealth_simulation(&array2d, &plasma_sim, &session_keys);

    // [10]
    println!("\n[10] 고속 이동형 재머(-35° -> -15°) 추적 & DRFM 기만 재밍(RGPO/VGPO) 무력화 검증");
    let jam_report = jamming_env::run_advanced_jamming_scenario();
    println!(
        "  - 이동 재머 평균 널링 깊이 : {:.2} dB (스윕 속도: 2.0°/ms 실시간 추적)",
        jam_report.avg_dynamic_null_db
    );
    for (t_ms, deg, depth) in jam_report.tracked_null_depths_db.iter().step_by(3) {
        println!(
            "    * t = {:4.1} ms | 재머 위치 = {:+6.1}° | 실시간 널링 깊이 = {:5.2} dB",
            t_ms, deg, depth
        );
    }
    println!(
        "  - DRFM 기만 재밍 억제 성능 : 진표적 피크 {} vs 기만 표적 피크 {} (총 억제 이득: +{:.2} dB)",
        jam_report.true_target_peak,
        jam_report.drfm_false_target_peak,
        jam_report.drfm_suppression_db
    );
    println!(
        "  - 2.25 CFAR 오탐지 차단   : 기만 표적 자동 기각 여부 = {}",
        jam_report.false_alarm_rejected
    );

    // [11]
    println!("\n[11] 분포형 K-분포 해면/지표 동적 클러터 & 3-펄스 Zero-MUL MTI + 2.25 OS-CFAR 검증");
    let clutter_rep = clutter_model::run_dynamic_clutter_scenario();
    println!(
        "  - K-분포 해면 클러터 피크: {} (거리 r=15~55 분포형 스파이크 + 강풍 도플러 확산)",
        clutter_rep.raw_clutter_peak
    );
    println!(
        "  - 동적 클러터 잔류량 비교: 기존 2-펄스 MTI {} -> 3-펄스 Zero-MUL MTI {} (추가 억제 +{:.2} dB)",
        clutter_rep.mti2_residual_peak,
        clutter_rep.mti3_residual_peak,
        clutter_rep.improvement_db
    );
    println!(
        "  - 2.25 OS-CFAR 탐지 결과 : 총 {}기 포착 (해면 스파이크 오탐지: {} 건)",
        clutter_rep.detected_targets.len(),
        clutter_rep.sea_spike_false_alarms
    );
    for (r, dop, mag) in &clutter_rep.detected_targets {
        let tag = if *r <= 55 {
            "해면 클러터 내부 저속침투"
        } else {
            "원거리 고속이탈"
        };
        println!(
            "    * 포착 표적: 거리 셀 r = {:3} | 도플러 빈 = {:+3} [{}] | 탐지 강도 = {}",
            r, dop, tag, mag
        );
    }

    // [12]
    println!("\n[12] 플라스마 난류 위상 지터(±15°) & T/R 소자 랜덤 고장(5%) 하드웨어 스트레스 테스트");
    let hw_rep = hw_impairment::run_hardware_impairment_stress_test();
    println!(
        "  - PE[0] 극한 고장 비트마스크(72-bit): 0x{:018X} (Stuck-at-0 하드웨어 우회)",
        hw_rep.pe0_fault_mask_preview
    );
    for sc in &hw_rep.scenarios {
        println!("  - [{}]", sc.label);
        println!(
            "    * 고장 소자: {:3} / 4608 개 ({:.1}%) | 위상 지터(1σ): ±{:4.1}°",
            sc.failed_tr_count, sc.fault_rate_pct, sc.phase_jitter_deg
        );
        println!(
            "    * 주빔 손실: {:+5.2} dB | 최대 SLL: {:6.2} dB | 재머 딥 널: {:5.2} dB | 작전 가용: {}",
            sc.main_lobe_loss_db, sc.peak_sll_db, sc.null_depth_db, sc.mission_capable
        );
    }
}

#[inline(always)]
fn m_metrics_sll(m: &beampattern::MultiBeamMetrics) -> f64 {
    m.max_sidelobe_db
}
