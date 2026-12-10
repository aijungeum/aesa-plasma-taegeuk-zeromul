use crate::codec::{decode_base27_digits, decrypt_4arm_120, unpack_15bit_csd, TRITS_PER_TILE};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PeOpMode {
    Beamforming = 0,      // Mode 00: 공간 빔포밍 및 LPI 게이팅
    PulseCompression = 1, // Mode 01: 광대역 3진 상보 코드 펄스 압축
    DopplerMtd = 2,       // Mode 10: 72-펄스 Zero-MUL 도플러 필터 뱅크
    Mti3Pulse = 3,        // Mode 11: 비트 시프트 3-펄스 MTI 클러터 제거
}

pub struct PeOutput {
    pub partial_sum: i32,
    pub rd_mti_out: i64,
    pub active_tr_count: usize,
    pub lpi_tx_en_mask: u128,
    #[allow(dead_code)]
    pub lpi_phase_inv_mask: u128,
}

/// 기존 Mode 00 호환 래퍼 (결함 없음, 극성 반전 없음)
#[inline]
pub fn run_aesa_pe(
    enc_echo_tile: u128,
    session_key: u128,
    steering_weights: &[i8; TRITS_PER_TILE],
    cancel_mode_rho: bool,
) -> PeOutput {
    run_aesa_pe_multimode(
        enc_echo_tile,
        session_key,
        steering_weights,
        &[0i16; TRITS_PER_TILE],
        [0i64; 3], // <-- 35번째 줄을 이렇게 수정
        PeOpMode::Beamforming,
        cancel_mode_rho,
        false,
        0,
    )
}

/// RTL `taegeuk_aesa_pe.sv`와 1:1 비트 정밀도로 일치하는 다중 모드 72-트릿 Zero-MUL PE 코어
#[allow(clippy::too_many_arguments)]
pub fn run_aesa_pe_multimode(
    enc_echo_tile: u128,
    session_key: u128,
    steering_weights: &[i8; TRITS_PER_TILE],
    rx_samples: &[i16; TRITS_PER_TILE],
    mti_pulses: [i64; 3], // [mti_p0, mti_p1, mti_p2]
    op_mode: PeOpMode,
    cancel_mode_rho: bool,
    pulse_agility_pol: bool,
    tr_fault_mask: u128, // 72-bit T/R 고장 마스크 (1: 고장 소자 하드웨어 격리)
) -> PeOutput {
    // RTL Stage 2: final_rho = enc_tile[127] ^ cancel_mode_rho ^ pulse_agility_pol
    let tile_rho = ((enc_echo_tile >> 127) & 1) != 0;
    let final_rho = tile_rho ^ cancel_mode_rho ^ pulse_agility_pol;

    let key_120 = session_key & ((1u128 << 120) - 1);
    let c_120 = (enc_echo_tile & ((1u128 << 120) - 1)) ^ key_120;
    let plain_120 = decrypt_4arm_120(c_120);

    let mut comb_beam_sum: i32 = 0;
    let mut comb_rd_sum: i64 = 0;
    let mut active_tr_count: usize = 0;
    let mut lpi_tx_en_mask: u128 = 0;
    let mut lpi_phase_inv_mask: u128 = 0;

    // Mode 11: 비트 시프트 전용 3-펄스 MTI 클러터 소거기 (P2 - 2*P1 + P0)
    let comb_mti_val = mti_pulses[2] - (mti_pulses[1] << 1) + mti_pulses[0];

    for blk in 0..8 {
        let x_sym = ((plain_120 >> (blk * 15)) & 0x7FFF) as u32;
        let b27_arr = unpack_15bit_csd(x_sym);

        for i in 0..3 {
            let digits = decode_base27_digits(b27_arr[i]);
            for j in 0..3 {
                let trit_pos = blk * 9 + i * 3 + j;
                let d = digits[j];

                // T/R 소자 결함 비트마스크(tr_fault_mask)가 1이면 즉시 하드웨어 격리
                let is_healthy = ((tr_fault_mask >> trit_pos) & 1) == 0;
                let is_active = (d != 1) && is_healthy;
                let neg_bit = d == 0;
                let eff_neg = neg_bit ^ final_rho;

                if eff_neg {
                    lpi_phase_inv_mask |= 1u128 << trit_pos;
                }

                if is_active {
                    active_tr_count += 1;
                    if op_mode == PeOpMode::Beamforming {
                        lpi_tx_en_mask |= 1u128 << trit_pos;
                    }

                    let w_val = steering_weights[trit_pos] as i32;
                    comb_beam_sum += if eff_neg { -w_val } else { w_val };

                    let s_val = rx_samples[trit_pos] as i64;
                    comb_rd_sum += if eff_neg { -s_val } else { s_val };
                }
            }
        }
    }

    PeOutput {
        partial_sum: if op_mode == PeOpMode::Beamforming {
            comb_beam_sum
        } else {
            0
        },
        rd_mti_out: if op_mode == PeOpMode::Mti3Pulse {
            comb_mti_val
        } else {
            comb_rd_sum
        },
        active_tr_count,
        lpi_tx_en_mask,
        lpi_phase_inv_mask,
    }
}
