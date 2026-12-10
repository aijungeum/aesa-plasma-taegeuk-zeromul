pub const TRITS_PER_TILE: usize = 72;
pub const MASK30: u32 = 0x3FFF_FFFF;

/// Balanced Ternary Trit: -1 (역위상), 0 (LPI 전력 차단), +1 (정위상)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i8)]
pub enum Trit {
    Neg = -1,
    Zero = 0,
    Pos = 1,
}

impl Trit {
    #[inline(always)]
    pub fn to_digit(self) -> u8 {
        match self {
            Trit::Neg => 0,
            Trit::Zero => 1,
            Trit::Pos => 2,
        }
    }
}

/// 1개의 72-트릿 서브어레이 타일(PE)을 128비트 암호화 패킷으로 패킹
pub fn encrypt_tile(trits: &[Trit; TRITS_PER_TILE], session_key: u128, rho_bit: bool) -> u128 {
    let mut plain_120: u128 = 0;

    for blk in 0..8 {
        let mut x_sym: u32 = 0;
        let mut pow27: u32 = 1;
        for i in 0..3 {
            let base_idx = blk * 9 + i * 3;
            let d0 = trits[base_idx].to_digit() as u32;
            let d1 = trits[base_idx + 1].to_digit() as u32;
            let d2 = trits[base_idx + 2].to_digit() as u32;
            let b27 = d0 + d1 * 3 + d2 * 9;
            x_sym += b27 * pow27;
            pow27 *= 27;
        }
        plain_120 |= (x_sym as u128) << (blk * 15);
    }

    let w = (plain_120 & (MASK30 as u128)) as u32;
    let x = ((plain_120 >> 30) & (MASK30 as u128)) as u32;
    let y = ((plain_120 >> 60) & (MASK30 as u128)) as u32;
    let z = ((plain_120 >> 90) & (MASK30 as u128)) as u32;

    // 4위상팔(W, X, Y, Z) 순방향 회전-XOR 확산
    let w_d = w ^ ((x << 7) & MASK30) ^ (x >> 23);
    let x_d = x ^ ((y << 11) & MASK30) ^ (y >> 19);
    let y_d = y ^ ((z << 13) & MASK30) ^ (z >> 17);
    let z_d = z ^ ((w_d << 5) & MASK30) ^ (w_d >> 25);

    let diffused =
        (w_d as u128) | ((x_d as u128) << 30) | ((y_d as u128) << 60) | ((z_d as u128) << 90);

    let key_120 = session_key & ((1u128 << 120) - 1);
    let enc_120 = diffused ^ key_120;
    let header = ((rho_bit as u128) << 127) | (7u128 << 124);

    header | enc_120
}

/// 4위상팔(W, X, Y, Z) 역회전-XOR 복원
#[inline(always)]
pub fn decrypt_4arm_120(c_120: u128) -> u128 {
    let w_d = (c_120 & (MASK30 as u128)) as u32;
    let x_d = ((c_120 >> 30) & (MASK30 as u128)) as u32;
    let y_d = ((c_120 >> 60) & (MASK30 as u128)) as u32;
    let z_d = ((c_120 >> 90) & (MASK30 as u128)) as u32;

    let z = z_d ^ ((w_d << 5) & MASK30) ^ (w_d >> 25);
    let y = y_d ^ ((z << 13) & MASK30) ^ (z >> 17);
    let x = x_d ^ ((y << 11) & MASK30) ^ (y >> 19);
    let w = w_d ^ ((x << 7) & MASK30) ^ (x >> 23);

    (w as u128) | ((x as u128) << 30) | ((y as u128) << 60) | ((z as u128) << 90)
}

/// 0..19682 전 범위 무오차 CSD Barrett 15-bit -> Base-27 분해
#[inline(always)]
pub fn unpack_15bit_csd(x_sym: u32) -> [u8; 3] {
    let x_mul_23015 = (x_sym << 14)
        .wrapping_add(x_sym << 13)
        .wrapping_sub(x_sym << 10)
        .wrapping_sub(x_sym << 9)
        .wrapping_sub(x_sym << 5)
        .wrapping_add(x_sym << 2)
        .wrapping_add(x_sym << 1)
        .wrapping_add(x_sym);
    let mut q2 = (x_mul_23015 >> 24) & 0x1F;
    let mut rem =
        x_sym.wrapping_sub((q2 << 9) + (q2 << 7) + (q2 << 6) + (q2 << 4) + (q2 << 3) + q2);
    if rem >= 729 {
        q2 += 1;
        rem -= 729;
    }

    let rem_mul_38837 = (rem << 15)
        .wrapping_add(rem << 12)
        .wrapping_add(rem << 11)
        .wrapping_sub(rem << 6)
        .wrapping_sub(rem << 3)
        .wrapping_sub(rem << 2)
        .wrapping_add(rem << 1);
    let mut q1 = (rem_mul_38837 >> 20) & 0x1F;
    let mut b0 = rem.wrapping_sub((q1 << 4) + (q1 << 3) + (q1 << 1) + q1);
    if b0 >= 27 {
        q1 += 1;
        b0 -= 27;
    }

    [b0 as u8, q1 as u8, q2 as u8]
}

/// Base-27 심볼 (0..26) -> 3개의 3진 디지트 {0, 1, 2} 무곱셈 복원
#[inline(always)]
pub fn decode_base27_digits(sym: u8) -> [u8; 3] {
    let s12 = sym as u32;
    let mul57 = (s12 << 5) + (s12 << 4) + (s12 << 3) + s12; // sym * 57
    let q3 = (mul57 >> 9) & 0x03;
    let rem3 = s12 - ((q3 << 3) + q3);

    let mul11 = (rem3 << 3) + (rem3 << 1) + rem3; // rem3 * 11
    let q2 = (mul11 >> 5) & 0x03;
    let d1 = (rem3 - ((q2 << 1) + q2)) as u8;

    [d1, q2 as u8, q3 as u8]
}
