//! The HT block encoder's working form (ITU-T T.814 | ISO/IEC 15444-15
//! clause 7, run forward): the cleanup segment built a quad pair at a
//! time from the caller's magnitudes, and the refinement segment from
//! one nibble per stripe column.
//!
//! [`crate::htenc`] is the public face and documents the choices an
//! encoder is free to make (which Annex C entry, how the streams are
//! padded); this module makes the same ones, so the segments are the
//! bytes the per-sample transcription in `htenc` produces. What differs
//! is the bookkeeping:
//!
//! * the three bit-streams are packed through 64-bit accumulators —
//!   the MagSgn writer puts a whole value at a time and moves four
//!   bytes at once while no `0xFF` shows up, the VLC writer forms its
//!   backward bytes as soon as eight bits are known;
//! * the Annex C entry of a quad is one read of a table keyed by the
//!   context, the significance pattern, `u_off` and the known-bit
//!   pattern the samples dictate;
//! * as in the decoder, the only state carried between quad rows is the
//!   magnitude exponent of the bottom sample row.
//!
//! All truth in this module comes from `docs/image/jpeg2000/` (T.814 |
//! 15444-15).

use crate::Error;
use crate::ht_tables::{CXT_VLC_TABLE_0, CXT_VLC_TABLE_1, CxtVlcEntry};
use crate::htenc::{MagRefWriter, MelEncoder, SigPropWriter};

/// The MagSgn bit-stream writer (§7.1.2 run forward): values packed
/// little-endian into forward bytes, a byte after `0xFF` taking seven
/// bits.
struct MagSgnPacker {
    out: Vec<u8>,
    /// Bits not yet written out, the oldest lowest.
    acc: u64,
    /// Number of bits in `acc` (below 32 between calls).
    held: u32,
    /// The last byte written was `0xFF`.
    after_ones: bool,
}

/// Write bytes one at a time, with the stuffing rule, until fewer than
/// `floor` bits (at least 8) are held. Returns the accumulator, the
/// bits it still holds and whether the last byte written was `0xFF`.
#[cold]
#[inline(never)]
fn magsgn_bytes(
    out: &mut Vec<u8>,
    mut acc: u64,
    mut held: u32,
    mut after_ones: bool,
    floor: u32,
) -> (u64, u32, bool) {
    while held >= floor {
        let bits = if after_ones { 7 } else { 8 };
        let byte = (acc & ((1 << bits) - 1)) as u8;
        out.push(byte);
        after_ones = byte == 0xFF;
        acc >>= bits;
        held -= bits;
    }
    (acc, held, after_ones)
}

impl MagSgnPacker {
    fn with_capacity(bytes: usize) -> Self {
        Self {
            out: Vec::with_capacity(bytes),
            acc: 0,
            held: 0,
            after_ones: false,
        }
    }

    /// Append `m ≤ 31` bits: `value`, which has no bit above them.
    #[inline(always)]
    fn put(&mut self, value: u32, m: u32) {
        self.acc |= u64::from(value) << self.held;
        self.held += m;
        if self.held >= 32 {
            let word = self.acc as u32;
            let inverted = !word;
            // Four bytes at once when none of them is 0xFF: no byte
            // then takes seven bits.
            if !self.after_ones && inverted.wrapping_sub(0x0101_0101) & !inverted & 0x8080_8080 == 0
            {
                self.out.extend_from_slice(&word.to_le_bytes());
                self.acc >>= 32;
                self.held -= 32;
            } else {
                (self.acc, self.held, self.after_ones) =
                    magsgn_bytes(&mut self.out, self.acc, self.held, self.after_ones, 32);
            }
        }
    }

    /// Pad a partial last byte with ones and return the stream.
    fn finish(mut self) -> Vec<u8> {
        // Whole bytes first; a byte after 0xFF is whole at seven bits.
        loop {
            let bits = if self.after_ones { 7 } else { 8 };
            if self.held < bits {
                if self.held > 0 {
                    let pad = ((1u64 << bits) - 1) & !((1u64 << self.held) - 1);
                    self.out.push((self.acc | pad) as u8);
                }
                break;
            }
            let byte = (self.acc & ((1 << bits) - 1)) as u8;
            self.out.push(byte);
            self.after_ones = byte == 0xFF;
            self.acc >>= bits;
            self.held -= bits;
        }
        self.out
    }
}

/// The VLC bit-stream writer (§7.1.4 run forward). Bits arrive in the
/// order the decoder reads them; the first three or four go to the high
/// nibble of byte `Lcup − 2`, the rest to bytes from `Lcup − 3`
/// downward, a byte with seven low ones after a byte above `0x8F`
/// taking seven bits.
struct VlcPacker {
    /// The bytes below `Lcup − 2` in the order the decoder reads them.
    body: Vec<u8>,
    acc: u64,
    /// Number of bits in `acc` (below 32 between calls).
    held: u32,
    /// The high nibble of byte `Lcup − 2`, once formed.
    nibble: Option<u8>,
    /// `VLC_last` as the decoder will see it.
    last: u32,
}

/// Form the nibble if it is not formed yet, then bytes one at a time,
/// with the stuffing rule, until fewer than `floor` bits (at least 8)
/// are held.
#[cold]
#[inline(never)]
fn vlc_bytes(
    body: &mut Vec<u8>,
    mut acc: u64,
    mut held: u32,
    mut nibble: Option<u8>,
    mut last: u32,
    floor: u32,
) -> (u64, u32, Option<u8>, u32) {
    if nibble.is_none() && held >= 4 {
        // Three bits, and a fourth unless those are all ones.
        let bits = if acc & 7 < 7 { 4 } else { 3 };
        let value = (acc & ((1 << bits) - 1)) as u32;
        acc >>= bits;
        held -= bits;
        nibble = Some(value as u8);
        last = (value << 4) | 0x0F;
    }
    while nibble.is_some() && held >= floor {
        let bits = if last > 0x8F && acc & 0x7F == 0x7F {
            7
        } else {
            8
        };
        let byte = (acc & ((1 << bits) - 1)) as u32;
        body.push(byte as u8);
        last = byte;
        acc >>= bits;
        held -= bits;
    }
    (acc, held, nibble, last)
}

impl VlcPacker {
    fn with_capacity(bytes: usize) -> Self {
        Self {
            body: Vec::with_capacity(bytes),
            acc: 0,
            held: 0,
            nibble: None,
            last: 0,
        }
    }

    /// Append `len ≤ 24` bits: `value`, first bit lowest, which has no
    /// bit above them.
    #[inline(always)]
    fn put(&mut self, value: u32, len: u32) {
        self.acc |= u64::from(value) << self.held;
        self.held += len;
        if self.held >= 32 {
            let word = self.acc as u32;
            let widened = !(word | 0x8080_8080);
            // Four bytes at once when none of them has seven low ones:
            // no byte then takes seven bits.
            if self.nibble.is_some()
                && widened.wrapping_sub(0x0101_0101) & !widened & 0x8080_8080 == 0
            {
                self.body.extend_from_slice(&word.to_le_bytes());
                self.last = word >> 24;
                self.acc >>= 32;
                self.held -= 32;
            } else {
                (self.acc, self.held, self.nibble, self.last) = vlc_bytes(
                    &mut self.body,
                    self.acc,
                    self.held,
                    self.nibble,
                    self.last,
                    32,
                );
            }
        }
    }

    /// Pad with ones and return the high nibble of byte `Lcup − 2` and
    /// the bytes below it in reading order. A byte holding nothing but
    /// padding is not written.
    fn finish(mut self) -> (u8, Vec<u8>) {
        // Everything whose bits are all known.
        (self.acc, self.held, self.nibble, self.last) = vlc_bytes(
            &mut self.body,
            self.acc,
            self.held,
            self.nibble,
            self.last,
            8,
        );
        // Ones above the bits still held.
        let mut acc = self.acc | (u64::MAX << self.held);
        let mut held = self.held;
        let nibble = match self.nibble {
            Some(nibble) => u32::from(nibble),
            None => {
                let low = (acc & 7) as u32;
                let bits = if low < 7 { 4 } else { 3 };
                let nibble = (acc & ((1 << bits) - 1)) as u32;
                acc = (acc >> bits) | (u64::MAX << (64 - bits));
                held = held.saturating_sub(bits);
                self.last = (nibble << 4) | 0x0F;
                nibble
            }
        };
        while held > 0 {
            let low = (acc & 0x7F) as u32;
            let bits = if self.last > 0x8F && low == 0x7F {
                7
            } else {
                8
            };
            let byte = (acc & ((1 << bits) - 1)) as u32;
            self.body.push(byte as u8);
            self.last = byte;
            acc = (acc >> bits) | (u64::MAX << (64 - bits));
            held = held.saturating_sub(bits);
        }
        (nibble as u8, self.body)
    }
}

/// Bit layout of a [`CXT_VLC_CHOICE`] entry: the codeword `w` in bits
/// 0..7, its length `lw` in bits 7..10 (zero: no usable entry), `ε̄ᵏ`
/// in bits 10..14, `ε̄¹` in bits 14..18.
const CHOICE_LEN_SHIFT: u32 = 7;
const CHOICE_EK_SHIFT: u32 = 10;
const CHOICE_E1_SHIFT: u32 = 14;

/// The Annex C entry an encoder uses for a quad, by
/// `cq << 9 | ρ << 5 | u_off << 4 | b`, where bit `j` of `b` is bit
/// `U_q − 1` of the value `v_n` of sample `j` (the bit the decoder
/// takes from `ε̄¹` when `ε̄ᵏ` marks the sample). An entry is usable
/// when every sample its `ε̄ᵏ` marks has the `ε̄¹` bit the data
/// dictates; among the usable ones the choice is the one marking the
/// most samples (fewest MagSgn bits), then the shortest codeword, then
/// the last in table order.
const fn cxt_vlc_choice_table<const N: usize>(table: &[CxtVlcEntry; N]) -> [u32; 8192] {
    let mut slots = [0u32; 8192];
    // Marked-sample count and length of the entry held by each slot.
    let mut marked = [0u8; 8192];
    let mut length = [0u8; 8192];
    let mut i = 0;
    while i < N {
        let e = &table[i];
        if e.e_k & !e.rho == 0 && e.e_1 & !e.e_k == 0 {
            let mut b = 0u8;
            while b < 16 {
                if e.e_1 & e.e_k == b & e.e_k {
                    let key = ((e.cq as usize) << 9)
                        | ((e.rho as usize) << 5)
                        | ((e.u_off as usize) << 4)
                        | b as usize;
                    let count = e.e_k.count_ones() as u8;
                    let better = length[key] == 0
                        || count > marked[key]
                        || (count == marked[key] && e.len <= length[key]);
                    if better {
                        marked[key] = count;
                        length[key] = e.len;
                        slots[key] = e.cwd as u32
                            | ((e.len as u32) << CHOICE_LEN_SHIFT)
                            | ((e.e_k as u32) << CHOICE_EK_SHIFT)
                            | ((e.e_1 as u32) << CHOICE_E1_SHIFT);
                    }
                }
                b += 1;
            }
        }
        i += 1;
    }
    slots
}

/// [`cxt_vlc_choice_table`] of `CxtVLC_table_0` (first quad row) and
/// `CxtVLC_table_1` (the others).
static CXT_VLC_CHOICE: [[u32; 8192]; 2] = [
    cxt_vlc_choice_table(&CXT_VLC_TABLE_0),
    cxt_vlc_choice_table(&CXT_VLC_TABLE_1),
];

/// What the cleanup pass needs of one quad's samples.
#[derive(Clone, Copy, Default)]
struct Quad {
    /// The §7.3.8 values `v_n = 2(μ_n − 1) + s_n` of its samples in the
    /// order `j = 0..4` (top-left, bottom-left, top-right,
    /// bottom-right); zero where the sample is insignificant.
    values: [u32; 4],
    /// Significance pattern `ρ_q`.
    rho: u32,
    /// The largest magnitude exponent `E_n` of its samples.
    widest: u32,
}

/// One sample: its value `v_n` (zero when insignificant), its
/// significance and its magnitude exponent `E_n`.
#[inline(always)]
fn sample(mu: u32, negative: bool) -> (u32, u32, u32) {
    let significant = u32::from(mu != 0);
    let mask = significant.wrapping_neg();
    // v_n = 2(μ_n − 1) + s_n, and E_n is the bit length of
    // v_n | 1 = 2μ_n − 1.
    let value = ((mu.wrapping_sub(1) << 1) | u32::from(negative)) & mask;
    (
        value,
        significant,
        (32 - (value | 1).leading_zeros()) & mask,
    )
}

/// The quad of two sample columns: `top` and `bottom` hold `(μ, s)` of
/// the left and right sample of each row. Returns it with the
/// exponents of its bottom samples.
#[inline(always)]
fn quad_of(top: [(u32, bool); 2], bottom: [(u32, bool); 2]) -> (Quad, [u8; 2]) {
    let (v0, s0, e0) = sample(top[0].0, top[0].1);
    let (v1, s1, e1) = sample(bottom[0].0, bottom[0].1);
    let (v2, s2, e2) = sample(top[1].0, top[1].1);
    let (v3, s3, e3) = sample(bottom[1].0, bottom[1].1);
    (
        Quad {
            values: [v0, v1, v2, v3],
            rho: s0 | (s1 << 1) | (s2 << 2) | (s3 << 3),
            widest: e0.max(e1).max(e2.max(e3)),
        },
        [e1 as u8, e3 as u8],
    )
}

/// Table 3: `u ≥ 1` as `(u_pfx, u_sfx, u_ext)` with
/// `u = u_pfx + u_sfx + 4·u_ext`.
const fn u_parts(u: u32) -> (u32, u32, u32) {
    match u {
        1 => (1, 0, 0),
        2 => (2, 0, 0),
        3 | 4 => (3, u - 3, 0),
        _ => {
            let rem = u - 5;
            if rem < 28 {
                (5, rem, 0)
            } else {
                let sfx = 28 + (rem - 28) % 4;
                (5, sfx, (rem - sfx) / 4)
            }
        }
    }
}

/// Bit layout of a [`U_CODE`] entry: the prefix bits (first bit
/// lowest) in bits 0..3 and their count in bits 3..5; the suffix in
/// bits 5..10 and its length in bits 10..13; the extension in bits
/// 13..17 and its length in bits 17..20.
const U_PREFIX_LEN_SHIFT: u32 = 3;
const U_SUFFIX_SHIFT: u32 = 5;
const U_SUFFIX_LEN_SHIFT: u32 = 10;
const U_EXTENSION_SHIFT: u32 = 13;
const U_EXTENSION_LEN_SHIFT: u32 = 17;

/// Table 3 by `u` (0 for `u = 0`, which takes no bits): the U-VLC
/// prefix "1" / "01" / "001" / "000" (read left to right), the suffix
/// and the extension of [`u_parts`], each with its length.
static U_CODE: [u32; 128] = {
    let mut table = [0u32; 128];
    let mut u = 1;
    while u < 128 {
        let (pfx, sfx, ext) = u_parts(u as u32);
        let (prefix, prefix_len) = match pfx {
            1 => (0b1, 1),
            2 => (0b10, 2),
            3 => (0b100, 3),
            _ => (0, 3),
        };
        let suffix_len = match pfx {
            3 => 1,
            5 => 5,
            _ => 0,
        };
        let extension_len = if sfx >= 28 { 4 } else { 0 };
        table[u] = prefix
            | (prefix_len << U_PREFIX_LEN_SHIFT)
            | (sfx << U_SUFFIX_SHIFT)
            | (suffix_len << U_SUFFIX_LEN_SHIFT)
            | ((ext & 15) << U_EXTENSION_SHIFT)
            | (extension_len << U_EXTENSION_LEN_SHIFT);
        u += 1;
    }
    table
};

/// The `(bits, length)` of a [`U_CODE`] entry's prefix, suffix and
/// extension.
#[inline(always)]
fn u_fields(code: u32) -> [(u32, u32); 3] {
    [
        (code & 7, (code >> U_PREFIX_LEN_SHIFT) & 3),
        (
            (code >> U_SUFFIX_SHIFT) & 31,
            (code >> U_SUFFIX_LEN_SHIFT) & 7,
        ),
        (
            (code >> U_EXTENSION_SHIFT) & 15,
            (code >> U_EXTENSION_LEN_SHIFT) & 7,
        ),
    ]
}

/// §7.3.4 / §7.3.6 run forward for a quad pair with residuals `u1` and
/// `u2` (zero: the quad has `u_off = 0` and takes no bits): prefixes,
/// suffixes, extensions, each for the first quad then the second.
#[inline(always)]
fn put_u_pair(vlc: &mut VlcPacker, u1: u32, u2: u32) {
    let a = u_fields(U_CODE[(u1 & 127) as usize]);
    let b = u_fields(U_CODE[(u2 & 127) as usize]);
    let mut bits = 0u32;
    let mut len = 0u32;
    for (field, field_len) in [a[0], b[0], a[1], b[1], a[2], b[2]] {
        bits |= field << len;
        len += field_len;
    }
    vlc.put(bits, len);
}

/// The codeword `(bits, length)` of a quad, its [`CXT_VLC_CHOICE`]
/// entry, its exponent bound `U_q` and its unsigned residual `u_q`.
type QuadCode = ((u32, u32), u32, u32, u32);

/// One quad's CxtVLC step (§7.3.5 `decodeSigEMB` run forward): its MEL
/// symbol when the context `c` is all-zero, its codeword unless that
/// symbol said everything; with §7.3.7 for `U_q` and `u_q`. `up` holds
/// the four exponents above the quad, `first` says it is in the first
/// quad row, `choices` is that row's table.
#[inline(always)]
fn sig_emb(
    quad: &Quad,
    c: u32,
    up: u32,
    first: bool,
    choices: &[u32; 8192],
    mel: &mut MelEncoder,
    unusable: &mut bool,
) -> QuadCode {
    let rho = quad.rho;
    if rho == 0 {
        if c == 0 {
            mel.sym(0);
            return ((0, 0), 0, 0, 0);
        }
        let choice = choices[(c << 9) as usize & 8191];
        let len = (choice >> CHOICE_LEN_SHIFT) & 7;
        *unusable |= len == 0;
        return ((choice & 0x7F, len), choice, 0, 0);
    }
    // §7.3.7: κ_q, then the smallest U_q ≥ κ_q that bounds the quad's
    // exponents.
    let kappa = if first {
        1
    } else {
        let max = (up & 0xFF)
            .max((up >> 8) & 0xFF)
            .max(((up >> 16) & 0xFF).max(up >> 24));
        if rho & (rho - 1) != 0 {
            max.saturating_sub(1).max(1)
        } else {
            1
        }
    };
    let bound = kappa.max(quad.widest);
    let residual = bound - kappa;
    // Bit U_q − 1 of each sample's value (zero where the sample is
    // insignificant).
    let at = (bound - 1) & 31;
    let known = ((quad.values[0] >> at) & 1)
        | (((quad.values[1] >> at) & 1) << 1)
        | (((quad.values[2] >> at) & 1) << 2)
        | (((quad.values[3] >> at) & 1) << 3);
    let key = (c << 9) | (rho << 5) | (u32::from(residual != 0) << 4) | known;
    let choice = choices[key as usize & 8191];
    let len = (choice >> CHOICE_LEN_SHIFT) & 7;
    *unusable |= len == 0;
    if c == 0 {
        mel.sym(1);
    }
    ((choice & 0x7F, len), choice, bound, residual)
}

/// Encode the HT cleanup pass (§7.3) of a `width × height` block of
/// magnitudes `mu` and signs `sign` (raster order) into an HT cleanup
/// segment (§7.1.1). Magnitudes of 2³¹ and above are outside the
/// 32-bit value lane and rejected, as is a block whose MEL and VLC
/// streams exceed the `Scup ≤ 4079` bound.
pub(crate) fn encode_cleanup(
    mu: &[u32],
    sign: &[bool],
    width: usize,
    height: usize,
) -> Result<Vec<u8>, Error> {
    let qw = width.div_ceil(2);
    let stride = 2 * qw;
    let mut magsgn = MagSgnPacker::with_capacity(width * height + 8);
    let mut mel = MelEncoder::new();
    let mut vlc = VlcPacker::with_capacity(width * height / 4 + 8);
    // E_n of the bottom sample row of the previous and the current quad
    // row; sample column x is slot x + 1, the slots either side stay 0.
    let mut above = vec![0u8; stride + 2];
    let mut below = vec![0u8; stride + 2];
    let mut quads = vec![Quad::default(); qw];
    let mut too_wide = 0u32;
    let mut unusable = false;

    for (qy, (rows, signs)) in mu.chunks(2 * width).zip(sign.chunks(2 * width)).enumerate() {
        let first = qy == 0;
        let choices = &CXT_VLC_CHOICE[usize::from(!first)];

        // The quads of the row. An odd height leaves the last row
        // without bottom samples, an odd width the last quad without
        // right-hand ones: those read zero.
        let (top, bottom) = rows.split_at(width);
        let (top_sign, bottom_sign) = signs.split_at(width);
        let exps = below[1..].as_chunks_mut::<2>().0.iter_mut();
        if bottom.is_empty() {
            for ((quad, exps), (m, s)) in quads
                .iter_mut()
                .zip(exps)
                .zip(top.chunks(2).zip(top_sign.chunks(2)))
            {
                let right = (
                    m.get(1).copied().unwrap_or(0),
                    s.get(1).copied().unwrap_or(false),
                );
                too_wide |= m[0] | right.0;
                let (q, e) = quad_of([(m[0], s[0]), right], [(0, false); 2]);
                *quad = q;
                *exps = e;
            }
        } else {
            let top_pairs = top
                .as_chunks::<2>()
                .0
                .iter()
                .zip(top_sign.as_chunks::<2>().0);
            let bottom_pairs = bottom
                .as_chunks::<2>()
                .0
                .iter()
                .zip(bottom_sign.as_chunks::<2>().0);
            let whole = top_pairs.zip(bottom_pairs);
            for ((quad, exps), ((tm, ts), (bm, bs))) in quads.iter_mut().zip(exps).zip(whole) {
                too_wide |= tm[0] | tm[1] | bm[0] | bm[1];
                let (q, e) = quad_of(
                    [(tm[0], ts[0]), (tm[1], ts[1])],
                    [(bm[0], bs[0]), (bm[1], bs[1])],
                );
                *quad = q;
                *exps = e;
            }
            if width % 2 == 1 {
                let x = width - 1;
                too_wide |= top[x] | bottom[x];
                let (q, e) = quad_of(
                    [(top[x], top_sign[x]), (0, false)],
                    [(bottom[x], bottom_sign[x]), (0, false)],
                );
                quads[qw - 1] = q;
                below[stride - 1..stride + 1].copy_from_slice(&e);
            }
        }

        // §7.3.5 Formulae (1) and (2), as in the decoder.
        let context = |left: u32, up: u32| -> u32 {
            if first {
                u32::from(left & 3 != 0) | ((left >> 1) & 6)
            } else {
                u32::from(up & 0xFFFF != 0)
                    | (((left >> 2) | (left >> 3)) & 1) << 1
                    | u32::from(up >> 16 != 0) << 2
            }
        };
        let mut left = 0u32;
        for (p, pair) in quads.chunks(2).enumerate() {
            // The exponents above a quad: the sample columns from one
            // left of it to one right of it.
            let ups = &above[4 * p..];
            let q1 = &pair[0];
            let up1 = u32::from_le_bytes(ups[..4].try_into().unwrap());
            let (cw1, choice1, bound1, u1) = sig_emb(
                q1,
                context(left, up1),
                up1,
                first,
                choices,
                &mut mel,
                &mut unusable,
            );
            left = q1.rho;
            let second = pair.get(1);
            let (cw2, choice2, bound2, u2) = match second {
                Some(q2) => {
                    let up2 = u32::from_le_bytes(ups[2..6].try_into().unwrap());
                    let result = sig_emb(
                        q2,
                        context(left, up2),
                        up2,
                        first,
                        choices,
                        &mut mel,
                        &mut unusable,
                    );
                    left = q2.rho;
                    result
                }
                None => ((0, 0), 0, 0, 0),
            };
            vlc.put(cw1.0 | (cw2.0 << cw1.1), cw1.1 + cw2.1);

            // §7.3.4 / §7.3.6: the residuals of the pair.
            if first && u1 != 0 && u2 != 0 {
                if u1 >= 3 && u2 >= 3 {
                    // Formula (4) for both.
                    mel.sym(1);
                    put_u_pair(&mut vlc, u1 - 2, u2 - 2);
                } else {
                    mel.sym(0);
                    if u1 > 2 {
                        // u_q2 is 1 or 2 here: one bit in place of its
                        // prefix step, ahead of the first quad's suffix.
                        let [prefix, suffix, extension] = u_fields(U_CODE[(u1 & 127) as usize]);
                        let mut bits = prefix.0 | ((u2 - 1) << prefix.1);
                        let mut len = prefix.1 + 1;
                        bits |= suffix.0 << len;
                        len += suffix.1;
                        bits |= extension.0 << len;
                        len += extension.1;
                        vlc.put(bits, len);
                    } else {
                        put_u_pair(&mut vlc, u1, u2);
                    }
                }
            } else {
                put_u_pair(&mut vlc, u1, u2);
            }

            // §7.3.8: m_n = U_q − k_n bits of each significant value.
            for (quad, choice, bound) in [(Some(q1), choice1, bound1), (second, choice2, bound2)] {
                let Some(quad) = quad else { continue };
                if quad.rho == 0 {
                    continue;
                }
                let e_k = (choice >> CHOICE_EK_SHIFT) & 15;
                // A sample the entry marks has its top bit (bit
                // U_q − 1, which is what the entry was chosen by) in
                // ε̄¹ and writes the U_q − 1 bits below it; an unmarked
                // one writes all U_q bits of its value, which is below
                // 2^U_q because E_n ≤ U_q. Only m_n = U_q = 32 does not
                // fit the 32-bit lane.
                unusable |= bound > 31 && quad.rho & !e_k != 0;
                for (j, &value) in quad.values.iter().enumerate() {
                    let significant = ((quad.rho >> j) & 1).wrapping_neg();
                    let m = ((bound - ((e_k >> j) & 1)) & significant).min(31);
                    magsgn.put(value & ((1u32 << m) - 1), m);
                }
            }
        }
        core::mem::swap(&mut above, &mut below);
        if unusable || too_wide >> 31 != 0 {
            return Err(Error::NotImplemented);
        }
    }

    // §7.1.1: MagSgn, MEL, VLC (backward), then Scup in the last twelve
    // bits. Scup counts the MEL and VLC bytes and the two bytes that
    // hold it.
    let mut seg = magsgn.finish();
    let mel_bytes = mel.finish();
    let (vlc_nibble, vlc_body) = vlc.finish();
    let scup = mel_bytes.len() + vlc_body.len() + 2;
    if !(2..=4079).contains(&scup) {
        return Err(Error::NotImplemented);
    }
    seg.reserve(scup);
    seg.extend_from_slice(&mel_bytes);
    seg.extend(vlc_body.iter().rev());
    seg.push((vlc_nibble << 4) | ((scup & 0x0F) as u8));
    seg.push((scup >> 4) as u8);
    Ok(seg)
}

/// Build the HT refinement segment (§7.4 SigProp, then §7.5 MagRef)
/// carrying bit-plane 0 of `mag` for a block whose cleanup pass coded
/// `mag >> 1`. `None` when a sample equal to 1 is not reached by the
/// SigProp pass (it could then not be coded at all).
///
/// The scan works on one nibble per stripe column, as the decoder's
/// does: the propagation neighbourhood of a column is three six-bit
/// words.
pub(crate) fn encode_refinement(
    mag: &[u32],
    sign: &[bool],
    width: usize,
    height: usize,
) -> Option<Vec<u8>> {
    let stripes = height.div_ceil(4);
    let cw = width + 2;
    // Per stripe column: cleanup significance (mag ≥ 2), bit-plane 0,
    // and the signs.
    let mut sigma = vec![0u8; (stripes + 2) * cw];
    let mut low = vec![0u8; (stripes + 2) * cw];
    let mut negative = vec![0u8; (stripes + 2) * cw];
    for (y, (row, signs)) in mag
        .chunks_exact(width)
        .zip(sign.chunks_exact(width))
        .enumerate()
    {
        let base = (y / 4 + 1) * cw + 1;
        let bit = (y % 4) as u32;
        for (x, (&m, &s)) in row.iter().zip(signs).enumerate() {
            sigma[base + x] |= u8::from(m >= 2) << bit;
            low[base + x] |= ((m & 1) as u8) << bit;
            negative[base + x] |= u8::from(s) << bit;
        }
    }
    let mut refined = vec![0u8; (stripes + 2) * cw];

    let mut sp = SigPropWriter::new();
    for stripe in 0..stripes {
        let rows = (height - 4 * stripe).min(4) as u32;
        let rows_mask = (1u32 << rows) - 1;
        let base = (stripe + 1) * cw;
        // σ | r of a column with the row above the stripe in bit 0, the
        // stripe rows in bits 1..5 and the row below in bit 5.
        let column = |refined: &[u8], i: usize| -> u32 {
            let up = u32::from(sigma[base - cw + i] | refined[base - cw + i]) >> 3;
            let own = u32::from(sigma[base + i] | refined[base + i]);
            let down = u32::from(sigma[base + cw + i]) & 1;
            up | (own << 1) | (down << 5)
        };
        let mut x0 = 0;
        while x0 < width {
            let end = (x0 + 4).min(width);
            for x in x0..end {
                let left = column(&refined, x);
                let mid = column(&refined, x + 1);
                let right = column(&refined, x + 2);
                let sides = left | right;
                let all = sides | mid;
                let fixed = (all | (all >> 2) | (sides >> 1)) & 15;
                let open = !u32::from(sigma[base + x + 1]) & rows_mask;
                let bits = u32::from(low[base + x + 1]);
                let mut r_bits = 0u32;
                let mut reached = 0u32;
                for row in 0..rows {
                    if ((fixed | (r_bits << 1)) & open) >> row & 1 != 0 {
                        reached |= 1 << row;
                        let bit = (bits >> row) & 1;
                        r_bits |= bit << row;
                        sp.bit(bit);
                    }
                }
                // A sample equal to 1 the pass does not code.
                if bits & open & !reached != 0 {
                    return None;
                }
                refined[base + x + 1] = r_bits as u8;
            }
            for x in x0..end {
                let mut pending = u32::from(refined[base + x + 1]);
                let signs = u32::from(negative[base + x + 1]);
                while pending != 0 {
                    let row = pending.trailing_zeros();
                    pending &= pending - 1;
                    sp.bit((signs >> row) & 1);
                }
            }
            x0 = end;
        }
    }

    let mut mr = MagRefWriter::new();
    for stripe in 0..stripes {
        let base = (stripe + 1) * cw + 1;
        for x in 0..width {
            let mut pending = u32::from(sigma[base + x]);
            let bits = u32::from(low[base + x]);
            while pending != 0 {
                let row = pending.trailing_zeros();
                pending &= pending - 1;
                mr.bit((bits >> row) & 1);
            }
        }
    }

    // §7.1.5 / §7.1.6: SigProp bytes forward from byte 0, MagRef bytes
    // backward from the last byte.
    let mut seg = sp.finish();
    let mr_bytes = mr.finish();
    seg.extend(mr_bytes.iter().rev());
    Some(seg)
}
