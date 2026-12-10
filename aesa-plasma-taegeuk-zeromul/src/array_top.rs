use crate::codec::TRITS_PER_TILE;
use crate::pe_core::{run_aesa_pe, run_aesa_pe_multimode, PeOpMode};

pub const NUM_PES: usize = 64;
pub const TOTAL_ELEMENTS: usize = NUM_PES * TRITS_PER_TILE; // 4,608 T/R 소자

/// 태극 안전 포락선(Safety Envelope) 거리 상한 비율: r_limit / r_floor = 2.25 (9/4)
pub const ENVELOPE_RATIO_NUM: u64 = 9;
pub const ENVELOPE_RATIO_DEN: u64 = 4;

/// 제곱 거리(dist_sq) 도메인 무곱셈 비교를 위한 제곱 비율: (9/4)^2 = 81/16 = 5.0625
/// 이진 시프트 전개: 81/16 = 64/16 + 16/16 + 1/16 = 4 + 1 + 1/16 = (x << 2) + x + (x >> 4)
pub const ENVELOPE_RATIO_SQ_NUM: u64 = ENVELOPE_RATIO_NUM * ENVELOPE_RATIO_NUM; // 81
pub const ENVELOPE_RATIO_SQ_DEN: u64 = ENVELOPE_RATIO_DEN * ENVELOPE_RATIO_DEN; // 16

#[inline(always)]
pub const fn compute_envelope_limit_sq(r_floor_sq: u64) -> u64 {
    (r_floor_sq << 2) + r_floor_sq + (r_floor_sq >> 4)
}

#[inline]
pub fn evaluate_safety_envelope(dist_sq: u64, r_floor_sq: u64) -> (bool, bool) {
    let r_limit_sq = compute_envelope_limit_sq(r_floor_sq);
    if dist_sq < r_floor_sq {
        (false, false)
    } else if dist_sq <= r_limit_sq {
        (true, true)
    } else {
        (true, false)
    }
}

pub struct ArrayBeamResult {
    pub array_beam_sum: i32,
    pub pe_rd_mti_bus: [i64; NUM_PES],
    pub cfar_det_flags: u64,
    pub safety_envelope_pass: bool,
    pub edge_active_zone: bool,
    pub total_active_elements: usize,
    pub lpi_power_saving_pct: f64,
    pub tile0_tx_mask: u128,
}

/// 기존 Mode 00 호환 엔트리포인트
pub fn run_aesa_64pe_top(
    enc_tiles: &[u128; NUM_PES],
    session_keys: &[u128; NUM_PES],
    steering_weights: &[[i8; TRITS_PER_TILE]; NUM_PES],
    cancel_mode_rho: bool,
    dist_sq_in: u64,
    r_floor_sq_in: u64,
) -> ArrayBeamResult {
    let zero_rx = [[0i16; TRITS_PER_TILE]; NUM_PES];
    let zero_mti = [[0i64; 3]; NUM_PES];
    let zero_faults = [0u128; NUM_PES];
    let default_cfar = [1000u64; NUM_PES];

    run_aesa_64pe_top_multimode(
        enc_tiles,
        session_keys,
        &zero_faults,
        steering_weights,
        &zero_rx,
        &zero_mti,
        &default_cfar,
        PeOpMode::Beamforming,
        cancel_mode_rho,
        false,
        dist_sq_in,
        r_floor_sq_in,
    )
}

/// RTL `taegeuk_aesa_64pe_top.sv`와 100% 동일한 다중 모드 64-PE 4,608소자 통합 엔진
#[allow(clippy::too_many_arguments)]
pub fn run_aesa_64pe_top_multimode(
    enc_tiles: &[u128; NUM_PES],
    session_keys: &[u128; NUM_PES],
    tr_fault_masks: &[u128; NUM_PES],
    steering_weights: &[[i8; TRITS_PER_TILE]; NUM_PES],
    rx_samples: &[[i16; TRITS_PER_TILE]; NUM_PES],
    mti_pulses: &[[i64; 3]; NUM_PES],
    cfar_noise_est: &[u64; NUM_PES],
    op_mode: PeOpMode,
    cancel_mode_rho: bool,
    pulse_agility_pol: bool,
    dist_sq_in: u64,
    r_floor_sq_in: u64,
) -> ArrayBeamResult {
    let (pass_comb, edge_comb) = evaluate_safety_envelope(dist_sq_in, r_floor_sq_in);

    let mut array_beam_sum: i32 = 0;
    let mut pe_rd_mti_bus = [0i64; NUM_PES];
    let mut cfar_det_flags: u64 = 0;
    let mut total_active_elements: usize = 0;
    let mut tile0_tx_mask: u128 = 0;

    for p in 0..NUM_PES {
        let pe_out = run_aesa_pe_multimode(
            enc_tiles[p],
            session_keys[p],
            &steering_weights[p],
            &rx_samples[p],
            mti_pulses[p],
            op_mode,
            cancel_mode_rho,
            pulse_agility_pol,
            tr_fault_masks[p],
        );

        array_beam_sum += pe_out.partial_sum;
        pe_rd_mti_bus[p] = pe_out.rd_mti_out;

        // 64채널 병렬 2.25(9/4) Zero-MUL OS-CFAR 판별기
        let abs_rd_val = pe_out.rd_mti_out.unsigned_abs();
        let thresh_9_4 = ((cfar_noise_est[p] << 3) + cfar_noise_est[p]) >> 2;
        if abs_rd_val > thresh_9_4 && pass_comb {
            cfar_det_flags |= 1u64 << p;
        }

        if pass_comb {
            total_active_elements += pe_out.active_tr_count;
            if p == 0 {
                tile0_tx_mask = pe_out.lpi_tx_en_mask;
            }
        }
    }

    let power_saving = (1.0 - (total_active_elements as f64 / TOTAL_ELEMENTS as f64)) * 100.0;

    ArrayBeamResult {
        array_beam_sum,
        pe_rd_mti_bus,
        cfar_det_flags,
        safety_envelope_pass: pass_comb,
        edge_active_zone: edge_comb,
        total_active_elements,
        lpi_power_saving_pct: power_saving,
        tile0_tx_mask,
    }
}
