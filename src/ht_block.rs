//! The HT block decoder's working form (ITU-T T.814 | ISO/IEC 15444-15
//! clause 7): the three passes of an HT set decoded into a padded
//! raster of packed `μ | s` words, with the refinement state in one
//! nibble per stripe column.
//!
//! [`crate::ht::decode_ht_codeblock`] is the public face; this module
//! is what it (and the tile decoder, which reconstructs straight from
//! the packed words) runs.
//!
//! How the cleanup pass (§7.3) is laid out here:
//!
//! * The MagSgn (§7.1.2) and VLC (§7.1.4) bit-streams are read through
//!   64-bit windows that take up to eight bytes at a time when none of
//!   them can carry a stuffing bit, and fall back to the byte-wise
//!   procedure otherwise.
//! * A CxtVLC codeword (§7.3.5) is one read of a 1024-entry table keyed
//!   by the context and the next seven VLC bits; the entry carries the
//!   codeword length and the `(ρ, u_off, ε̄ᵏ, ε̄¹)` tuple.
//! * The U-VLC steps of a quad pair (§7.3.4 / §7.3.6) are shifts of the
//!   VLC window with lengths taken from two small tables — no bit-wise
//!   import.
//! * The only state carried from one quad row to the next is the
//!   magnitude exponent `E_n` of the bottom sample row (§7.3.7 uses
//!   nothing else, and `σ_n = (E_n ≠ 0)` gives Formula (2) its
//!   neighbours); the four exponents a quad needs are one 32-bit load.
//! * A stream error is recorded and the row finished on whatever the
//!   readers return; the flag is tested once per quad row.
//!
//! All truth in this module comes from `docs/image/jpeg2000/` (T.814 |
//! 15444-15).

use crate::Error;
use crate::ht_tables::{CXT_VLC_TABLE_0, CXT_VLC_TABLE_1, CxtVlcEntry};

/// One byte equal to `0xFF` in each lane where `x` has one.
#[inline(always)]
fn any_byte_all_ones(x: u64) -> bool {
    let inverted = !x;
    inverted.wrapping_sub(0x0101_0101_0101_0101) & !inverted & 0x8080_8080_8080_8080 != 0
}

/// What a forward bit-stream yields once its bytes are used up.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ForwardTail {
    /// §7.1.2: one synthesised `0xFF`, then `error()`.
    OneByteOfOnes,
    /// §7.1.5: zero bytes without end.
    Zeros,
}

/// A forward, little-endian, bit-stuffed bit-stream: the MagSgn stream
/// of §7.1.2 (`importMagSgnBit`) and the SigProp stream of §7.1.5
/// (`importSigPropBit`). A byte that follows `0xFF` contributes seven
/// bits and must have its top bit clear.
///
/// A byte the procedure would reject is not imported and ends the
/// import for good; `failed` is set when a bit of it is first asked
/// for, which is when the procedure raises `error()`.
#[derive(Clone, Copy)]
struct ForwardBits<'a> {
    data: &'a [u8],
    tail: ForwardTail,
    pos: usize,
    last_is_ones: bool,
    window: u64,
    avail: u32,
    blocked: bool,
    failed: bool,
}

impl<'a> ForwardBits<'a> {
    fn new(data: &'a [u8], tail: ForwardTail) -> Self {
        Self {
            data,
            tail,
            pos: 0,
            last_is_ones: false,
            window: 0,
            avail: 0,
            blocked: false,
            failed: false,
        }
    }

    /// Import as many bytes as the window has room for. Takes and
    /// returns the reader by value, so the caller's copy never has its
    /// address taken and its window stays in registers between calls.
    #[cold]
    #[inline(never)]
    fn import(mut self) -> Self {
        while self.avail <= 56 && !self.blocked {
            if !self.last_is_ones
                && let Some(chunk) = self.data.get(self.pos..self.pos + 8)
            {
                let x = u64::from_le_bytes(chunk.try_into().unwrap());
                if !any_byte_all_ones(x) {
                    // No stuffing among these bytes: whole bytes, as
                    // many as fit.
                    let room = (64 - self.avail) / 8;
                    let taken = if room == 8 {
                        x
                    } else {
                        x & ((1u64 << (8 * room)) - 1)
                    };
                    self.window |= taken << self.avail;
                    self.avail += 8 * room;
                    self.pos += room as usize;
                    continue;
                }
            }
            let bits = if self.last_is_ones { 7 } else { 8 };
            let byte = match self.data.get(self.pos) {
                Some(&byte) => {
                    if u32::from(byte) & (1 << bits) != 0 {
                        // A set stuffing bit.
                        self.blocked = true;
                        break;
                    }
                    u32::from(byte)
                }
                None => match self.tail {
                    ForwardTail::OneByteOfOnes if self.pos == self.data.len() => 0xFF,
                    ForwardTail::OneByteOfOnes => {
                        self.blocked = true;
                        break;
                    }
                    ForwardTail::Zeros => 0,
                },
            };
            self.window |= u64::from(byte & ((1 << bits) - 1)) << self.avail;
            self.avail += bits;
            self.last_is_ones = byte == 0xFF;
            self.pos += 1;
        }
        self
    }

    /// Top the window up to more than 56 bits where the stream has
    /// them: eight bytes read at once when none of them is `0xFF`, the
    /// byte-wise import otherwise.
    #[inline(always)]
    fn fill(&mut self) {
        if self.avail <= 56 {
            if !self.last_is_ones
                && let Some(chunk) = self.data.get(self.pos..self.pos + 8)
            {
                let x = u64::from_le_bytes(chunk.try_into().unwrap());
                if !any_byte_all_ones(x) {
                    let room = (64 - self.avail) / 8;
                    // `room` is 1..=8: shift in two steps.
                    let taken = x & ((1u64 << (8 * room - 1) << 1).wrapping_sub(1));
                    self.window |= taken << self.avail;
                    self.avail += 8 * room;
                    self.pos += room as usize;
                    return;
                }
            }
            *self = Self { ..*self }.import();
        }
    }

    /// The next `m` bits, which the window is known to hold.
    #[inline(always)]
    fn take(&mut self, m: u32) -> u32 {
        let value = (self.window & ((1u64 << m) - 1)) as u32;
        self.window >>= m;
        self.avail -= m;
        value
    }

    /// The next `m` bits (`m ≤ 32`) as a little-endian integer; `0`,
    /// with `failed` set, when the stream cannot supply them.
    #[inline(always)]
    fn bits(&mut self, m: u32) -> u32 {
        if m > self.avail {
            *self = Self { ..*self }.import();
            if m > self.avail {
                self.failed = true;
                return 0;
            }
        }
        let value = (self.window & ((1u64 << m) - 1)) as u32;
        self.window >>= m;
        self.avail -= m;
        value
    }
}

/// A backward, little-endian, bit-stuffed bit-stream: the VLC stream of
/// §7.1.4 (`importVLCBit`) and the MagRef stream of §7.1.6
/// (`importMagRefBit`). Bytes are taken from `pos` down to `floor`; a
/// byte whose seven low bits are all ones contributes seven bits when
/// the byte taken before it was larger than `0x8F`.
///
/// `avail` is signed: taking bits the stream does not hold drives it
/// negative (the bits read as zero), which the VLC user tests once per
/// quad pair. The MagRef stream instead continues with zero bytes.
#[derive(Clone, Copy)]
struct BackwardBits<'a> {
    data: &'a [u8],
    floor: isize,
    pos: isize,
    last: u32,
    window: u64,
    avail: i32,
    zeros_past_floor: bool,
}

impl<'a> BackwardBits<'a> {
    /// §7.1.4 `initVLC` over the cleanup segment `seg` with prefix
    /// length `pcup`: the four (or three) bits left in the second-last
    /// byte once the `Scup` nibble is taken out.
    fn vlc(seg: &'a [u8], pcup: usize) -> Self {
        let lcup = seg.len();
        let last = u32::from(seg[lcup - 2] | 0x0F);
        let tmp = last >> 4;
        let avail = if (tmp & 7) < 7 { 4 } else { 3 };
        Self {
            data: seg,
            floor: pcup as isize,
            pos: lcup as isize - 3,
            last,
            window: u64::from(tmp & ((1 << avail) - 1)),
            avail,
            zeros_past_floor: false,
        }
    }

    /// §7.1.6 `initMR` over the refinement segment.
    fn magref(dref: &'a [u8]) -> Self {
        Self {
            data: dref,
            floor: 0,
            pos: dref.len() as isize - 1,
            last: 0xFF,
            window: 0,
            avail: 0,
            zeros_past_floor: true,
        }
    }

    /// Import as many bytes as the window has room for; by value, as
    /// [`ForwardBits::import`].
    #[cold]
    #[inline(never)]
    fn import(mut self) -> Self {
        // (A stream already overdrawn stays as it is.)
        while (0..=56).contains(&self.avail) {
            if self.pos < self.floor {
                if self.zeros_past_floor {
                    // Zero bytes without end: the window already reads
                    // as zero above `avail`.
                    self.avail = 64;
                    self.last = 0;
                }
                break;
            }
            if self.pos - 7 >= self.floor {
                let at = self.pos as usize;
                let x = u64::from_be_bytes(self.data[at - 7..=at].try_into().unwrap());
                if !any_byte_all_ones(x | 0x8080_8080_8080_8080) {
                    // No byte with seven low ones: no stuffing here.
                    let room = ((64 - self.avail) / 8) as u32;
                    let taken = if room == 8 {
                        x
                    } else {
                        x & ((1u64 << (8 * room)) - 1)
                    };
                    self.window |= taken << self.avail;
                    self.avail += 8 * room as i32;
                    self.pos -= room as isize;
                    self.last = ((x >> (8 * (room - 1))) & 0xFF) as u32;
                    continue;
                }
            }
            let byte = u32::from(self.data[self.pos as usize]);
            let bits = if self.last > 0x8F && (byte & 0x7F) == 0x7F {
                7
            } else {
                8
            };
            self.window |= u64::from(byte & ((1 << bits) - 1)) << self.avail;
            self.avail += bits;
            self.last = byte;
            self.pos -= 1;
        }
        self
    }

    /// Top the window up to more than 56 bits where the stream has
    /// them: eight bytes read at once when none of them can carry a
    /// stuffing bit, the byte-wise import otherwise.
    #[inline(always)]
    fn fill(&mut self) {
        if (0..=56).contains(&self.avail) {
            if self.pos - 7 >= self.floor
                && let Some(chunk) = self
                    .data
                    .get((self.pos - 7) as usize..(self.pos + 1) as usize)
            {
                let x = u64::from_be_bytes(chunk.try_into().unwrap());
                if !any_byte_all_ones(x | 0x8080_8080_8080_8080) {
                    let room = ((64 - self.avail) / 8) as u32;
                    let taken = x & ((1u64 << (8 * room - 1) << 1).wrapping_sub(1));
                    self.window |= taken << self.avail;
                    self.avail += 8 * room as i32;
                    self.pos -= room as isize;
                    self.last = ((x >> (8 * (room - 1))) & 0xFF) as u32;
                    return;
                }
            }
            *self = Self { ..*self }.import();
        }
    }

    /// Take the next `n` bits (`n ≤ 7`) as a little-endian integer.
    #[inline(always)]
    fn take(&mut self, n: u32) -> u32 {
        let value = (self.window & ((1u64 << n) - 1)) as u32;
        self.window >>= n;
        self.avail -= n as i32;
        value
    }

    /// One bit of a stream that never runs dry (MagRef).
    #[inline(always)]
    fn bit(&mut self) -> u32 {
        if self.avail < 1 {
            *self = Self { ..*self }.import();
        }
        self.take(1)
    }
}

/// The MEL symbol decoder of §7.3.3 (`decodeMELSym`) over the MEL
/// bit-stream of §7.1.3 (`importMELBit`): big-endian bits forward from
/// byte `Pcup`, a byte after `0xFF` contributing seven, `0xFF` bytes
/// once the segment is used up, with the §7.1.1 `modDcup` rewrite of
/// the last two bytes applied.
#[derive(Clone, Copy)]
struct MelDecoder<'a> {
    seg: &'a [u8],
    pos: usize,
    bits: u32,
    tmp: u32,
    /// `MEL_k`.
    k: usize,
    /// `MEL_run`: zero symbols still to hand out.
    run: u32,
    /// `MEL_one`: a one symbol follows the run.
    one: bool,
}

impl<'a> MelDecoder<'a> {
    fn new(seg: &'a [u8], pcup: usize) -> Self {
        Self {
            seg,
            pos: pcup,
            bits: 0,
            tmp: 0,
            k: 0,
            run: 0,
            one: false,
        }
    }

    #[inline]
    fn bit(&mut self) -> u32 {
        if self.bits == 0 {
            self.bits = if self.tmp == 0xFF { 7 } else { 8 };
            let lcup = self.seg.len();
            self.tmp = if self.pos < lcup {
                let byte = u32::from(self.seg[self.pos]);
                let byte = if self.pos == lcup - 1 {
                    0xFF
                } else if self.pos == lcup - 2 {
                    byte | 0x0F
                } else {
                    byte
                };
                self.pos += 1;
                byte
            } else {
                0xFF
            };
        }
        self.bits -= 1;
        (self.tmp >> self.bits) & 1
    }

    /// The first half of `decodeMELSym`: a new run.
    #[inline(never)]
    fn next_run(mut self) -> Self {
        let eval = u32::from(crate::ht::MEL_E[self.k]);
        if self.bit() == 1 {
            self.run = 1 << eval;
            self.k = (self.k + 1).min(12);
        } else {
            let mut run = 0;
            for _ in 0..eval {
                run = 2 * run + self.bit();
            }
            self.run = run;
            self.k = self.k.saturating_sub(1);
            self.one = true;
        }
        self
    }

    /// `decodeMELSym`.
    #[inline(always)]
    fn sym(&mut self) -> u32 {
        if self.run == 0 && !self.one {
            *self = Self { ..*self }.next_run();
        }
        if self.run > 0 {
            self.run -= 1;
            0
        } else {
            self.one = false;
            1
        }
    }
}

/// Bit layout of a [`CXT_VLC_DECODE`] entry.
const TUPLE_LEN: u32 = 7;
const TUPLE_RHO_SHIFT: u32 = 3;
const TUPLE_U_OFF_SHIFT: u32 = 7;
const TUPLE_EK_SHIFT: u32 = 8;
const TUPLE_E1_SHIFT: u32 = 12;

/// One Annex C CxtVLC table in decoding form: slot `(cq << 7) | bits` —
/// the context and the next seven VLC bits, first bit lowest — holds
/// the codeword §7.3.5 `decodeCxtVLC` matches (the shortest prefix of
/// the seven bits that is a codeword of the context) as `lw` in bits
/// 0..3, `ρ` in bits 3..7, `u_off` in bit 7, `ε̄ᵏ` in bits 8..12 and
/// `ε̄¹` in bits 12..16; `0` when no codeword matches.
const fn cxt_vlc_decode_table<const N: usize>(table: &[CxtVlcEntry; N]) -> [u16; 1024] {
    let mut slots = [0u16; 1024];
    let mut key = 0;
    while key < 1024 {
        let cq = (key >> 7) as u8;
        let bits = (key & 0x7F) as u8;
        let mut best_len = 8u8;
        let mut i = 0;
        while i < N {
            let e = &table[i];
            // §7.3.2: i_n ≤ k_n ≤ σ_n.
            assert!(e.e_1 & !e.e_k == 0 && e.e_k & !e.rho == 0);
            assert!(e.len >= 1 && e.len <= 7 && e.rho < 16 && e.u_off < 2);
            // The earliest entry of the shortest matching length, the
            // one a bit-by-bit search over the table reaches first.
            if e.cq == cq && e.len < best_len && e.cwd == bits & ((1 << e.len) - 1) {
                best_len = e.len;
                slots[key] = e.len as u16
                    | ((e.rho as u16) << TUPLE_RHO_SHIFT)
                    | ((e.u_off as u16) << TUPLE_U_OFF_SHIFT)
                    | ((e.e_k as u16) << TUPLE_EK_SHIFT)
                    | ((e.e_1 as u16) << TUPLE_E1_SHIFT);
            }
            i += 1;
        }
        key += 1;
    }
    slots
}

/// [`cxt_vlc_decode_table`] of `CxtVLC_table_0` (first quad row) and
/// `CxtVLC_table_1` (the others).
static CXT_VLC_DECODE: [[u16; 1024]; 2] = [
    cxt_vlc_decode_table(&CXT_VLC_TABLE_0),
    cxt_vlc_decode_table(&CXT_VLC_TABLE_1),
];

/// §7.3.6 `decodeUPrefix` by the next three VLC bits (first bit
/// lowest): `u_pfx` in the low nibble, the prefix length above it.
static U_PREFIX: [u8; 8] = {
    let mut table = [0u8; 8];
    let mut bits = 0;
    while bits < 8 {
        table[bits] = if bits & 1 != 0 {
            1 | (1 << 4)
        } else if bits & 2 != 0 {
            2 | (2 << 4)
        } else if bits & 4 != 0 {
            3 | (3 << 4)
        } else {
            5 | (3 << 4)
        };
        bits += 1;
    }
    table
};

/// Table 3: the number of U-VLC suffix bits `ls` by `u_pfx`.
static U_SUFFIX_BITS: [u8; 8] = [0, 0, 0, 1, 0, 5, 0, 0];

/// The U-VLC prefix step of a quad pair (§7.3.4: first quad, then
/// second) in one read: slot `u_off1 | u_off2 << 1 | bits << 2`, with
/// `bits` the next six VLC bits (first bit lowest), holds `u_pfx` of
/// the first quad in bits 0..3 and of the second in bits 3..6 (zero
/// for a quad with `u_off = 0`), the bits both prefixes take in bits
/// 6..9, and the Table 3 suffix lengths `ls` in bits 9..12 and 12..15.
static U_PREFIX_PAIR: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut key = 0;
    while key < 256 {
        let mut bits = key >> 2;
        let mut taken = 0;
        let mut pfx = [0usize; 2];
        let mut quad = 0;
        while quad < 2 {
            if (key >> quad) & 1 != 0 {
                let entry = U_PREFIX[bits & 7] as usize;
                pfx[quad] = entry & 15;
                bits >>= entry >> 4;
                taken += entry >> 4;
            }
            quad += 1;
        }
        table[key] = (pfx[0]
            | (pfx[1] << 3)
            | (taken << 6)
            | ((U_SUFFIX_BITS[pfx[0]] as usize) << 9)
            | ((U_SUFFIX_BITS[pfx[1]] as usize) << 12)) as u16;
        key += 1;
    }
    table
};

/// §7.3.4 / §7.3.6 Formula (3) for a quad pair with the given `u_off`
/// values: `(u_pfx + u_sfx + 4·u_ext)` of each quad, prefixes, then
/// suffixes, then extensions.
#[inline(always)]
fn u_pair(vlc: &mut BackwardBits<'_>, off1: u32, off2: u32) -> (u32, u32) {
    let key = (off1 | (off2 << 1)) as usize | ((vlc.window & 0x3F) as usize) << 2;
    let entry = u32::from(U_PREFIX_PAIR[key & 255]);
    vlc.take((entry >> 6) & 7);
    let s1 = vlc.take((entry >> 9) & 7);
    let s2 = vlc.take((entry >> 12) & 7);
    let e1 = u_extension(vlc, s1);
    let e2 = u_extension(vlc, s2);
    ((entry & 7) + s1 + 4 * e1, ((entry >> 3) & 7) + s2 + 4 * e2)
}

/// §7.3.6 for a quad that has `u_off = 1`: prefix now, as `(u_pfx,
/// suffix bits)`.
#[inline(always)]
fn u_prefix(vlc: &mut BackwardBits<'_>, present: u32) -> u32 {
    let entry = u32::from(U_PREFIX[(vlc.window & 7) as usize]) * present;
    vlc.take(entry >> 4);
    entry & 15
}

/// §7.3.6 `decodeUSuffix`.
#[inline(always)]
fn u_suffix(vlc: &mut BackwardBits<'_>, pfx: u32) -> u32 {
    vlc.take(u32::from(U_SUFFIX_BITS[(pfx & 7) as usize]))
}

/// §7.3.6 `decodeUExtension`.
#[inline(always)]
fn u_extension(vlc: &mut BackwardBits<'_>, sfx: u32) -> u32 {
    vlc.take(4 * u32::from(sfx >= 28))
}

/// The cleanup pass of one HT code-block.
pub(crate) struct CleanupSamples {
    /// Row length of `vals`: `2·QW`.
    pub(crate) stride: usize,
    /// `2·QH` rows of `stride` words: `μ_n` in bits 0..31, `s_n` in bit
    /// 31. The padding column / row of an odd-sized block reads zero.
    pub(crate) vals: Vec<u32>,
}

/// The significance pattern of a decode-table entry.
#[inline(always)]
fn tuple_rho(tuple: u32) -> u32 {
    (tuple >> TUPLE_RHO_SHIFT) & 15
}

/// §7.3.5 `decodeSigEMB`: the decode-table entry of the quad (zero for
/// an all-zero-context quad whose MEL symbol is 0).
#[inline(always)]
fn sig_emb(
    context: u32,
    table: &[u16; 1024],
    mel: &mut MelDecoder<'_>,
    vlc: &mut BackwardBits<'_>,
    failed: &mut bool,
) -> u32 {
    if context == 0 && mel.sym() == 0 {
        return 0;
    }
    let tuple = u32::from(table[((context << 7) as usize | (vlc.window & 0x7F) as usize) & 1023]);
    *failed |= tuple == 0;
    vlc.take(tuple & TUPLE_LEN);
    tuple
}

/// §7.3.8 for sample `j` of a quad with exponent bound `bound`: its
/// packed `μ | s` word and its `v_n | 1` (whose bit length is `E_n`);
/// both zero for an insignificant sample. `any` collects the
/// magnitudes. With `CHECKED` unset the window is known to hold the
/// bits.
#[inline(always)]
fn magsgn_sample<const CHECKED: bool>(
    magsgn: &mut ForwardBits<'_>,
    rho: u32,
    e_k: u32,
    e_1: u32,
    bound: u32,
    j: u32,
    any: &mut u32,
) -> (u32, u32) {
    let significant = ((rho >> j) & 1).wrapping_neg();
    let m = (bound - ((e_k >> j) & 1)) & significant;
    let bits = if CHECKED {
        magsgn.bits(m)
    } else {
        magsgn.take(m)
    };
    let value = bits | (((e_1 >> j) & 1) << m);
    let mu = (value >> 1).wrapping_add(1) & significant;
    *any |= mu;
    let sign = value & u32::from(m != 0);
    (mu | (sign << 31), (value | 1) & significant)
}

/// §7.3.7 / §7.3.8 for one quad: the exponent bound `U_q = κ_q + u_q`,
/// then the MagSgn values of its samples. `top` and `bottom` are the
/// quad's two samples in each row, `exps` the exponent slots of its
/// bottom row.
#[inline(always)]
fn quad_samples(
    tuple: u32,
    kappa: u32,
    u_q: u32,
    magsgn: &mut ForwardBits<'_>,
    top: &mut [u32],
    bottom: &mut [u32],
    exps: &mut [u8],
) {
    let rho = tuple_rho(tuple);
    if rho == 0 {
        exps[0] = 0;
        exps[1] = 0;
        return;
    }
    let e_k = (tuple >> TUPLE_EK_SHIFT) & 15;
    let e_1 = (tuple >> TUPLE_E1_SHIFT) & 15;
    let bound = kappa + u_q;
    if bound > 31 {
        // m_n = U_q − k_n has to stay inside the 32-bit lane (≤ 31),
        // and so does the magnitude it yields.
        if bound > 32 || rho & !e_k != 0 {
            magsgn.failed = true;
            exps[0] = 0;
            exps[1] = 0;
            return;
        }
    }
    let mut any = 0u32;
    magsgn.fill();
    // The usual quad: all four values are in the window already.
    let [(v0, _), (v1, w1), (v2, _), (v3, w3)] = if 4 * bound <= magsgn.avail {
        [
            magsgn_sample::<false>(magsgn, rho, e_k, e_1, bound, 0, &mut any),
            magsgn_sample::<false>(magsgn, rho, e_k, e_1, bound, 1, &mut any),
            magsgn_sample::<false>(magsgn, rho, e_k, e_1, bound, 2, &mut any),
            magsgn_sample::<false>(magsgn, rho, e_k, e_1, bound, 3, &mut any),
        ]
    } else {
        [
            magsgn_sample::<true>(magsgn, rho, e_k, e_1, bound, 0, &mut any),
            magsgn_sample::<true>(magsgn, rho, e_k, e_1, bound, 1, &mut any),
            magsgn_sample::<true>(magsgn, rho, e_k, e_1, bound, 2, &mut any),
            magsgn_sample::<true>(magsgn, rho, e_k, e_1, bound, 3, &mut any),
        ]
    };
    top[0] = v0;
    bottom[0] = v1;
    top[1] = v2;
    bottom[1] = v3;
    exps[0] = (32 - w1.leading_zeros()) as u8;
    exps[1] = (32 - w3.leading_zeros()) as u8;
    // A magnitude of 2^31 fits no bit-plane budget.
    magsgn.failed |= any >> 31 != 0;
}

/// §7.3.7 Formulae (5) / (6): the exponent predictor of a quad of a
/// non-initial row from the four exponents above it (one per byte of
/// `above`) and its significance pattern.
#[inline(always)]
fn exponent_predictor(above: u32, rho: u32) -> u32 {
    let a = above & 0xFF;
    let b = (above >> 8) & 0xFF;
    let c = (above >> 16) & 0xFF;
    let d = above >> 24;
    let max = a.max(b).max(c.max(d));
    // γ_q: more than one significant sample.
    if rho & rho.wrapping_sub(1) != 0 {
        max.saturating_sub(1).max(1)
    } else {
        1
    }
}

/// Decode the HT cleanup pass (§7.3) of a `width × height` block from
/// its HT cleanup segment.
pub(crate) fn decode_cleanup(
    width: usize,
    height: usize,
    seg: &[u8],
) -> Result<CleanupSamples, Error> {
    // §7.1.1: Scup from the last two bytes, 2 ≤ Scup ≤ min(Lcup, 4079).
    let lcup = seg.len();
    if lcup < 2 {
        return Err(Error::HtCorruptSegment);
    }
    let scup = 16 * usize::from(seg[lcup - 1]) + usize::from(seg[lcup - 2] & 0x0F);
    if !(2..=lcup.min(4079)).contains(&scup) {
        return Err(Error::HtCorruptSegment);
    }
    let pcup = lcup - scup;

    let mut magsgn = ForwardBits::new(&seg[..pcup], ForwardTail::OneByteOfOnes);
    let mut mel = MelDecoder::new(seg, pcup);
    let mut vlc = BackwardBits::vlc(seg, pcup);
    let mut failed = false;

    let qw = width.div_ceil(2);
    let qh = height.div_ceil(2);
    let stride = 2 * qw;
    let mut vals = vec![0u32; stride * 2 * qh];
    // E_n of the bottom sample row of the previous and the current quad
    // row; sample column x is slot x + 1, the slots either side stay 0.
    let mut above = vec![0u8; stride + 2];
    let mut below = vec![0u8; stride + 2];

    for (qy, rows) in vals.chunks_exact_mut(2 * stride).enumerate() {
        let (top, bottom) = rows.split_at_mut(stride);
        let first = qy == 0;
        let table = &CXT_VLC_DECODE[usize::from(!first)];
        // The significance bits of a quad its right-hand neighbour may
        // look at: not those of a padding row.
        let visible = if height % 2 == 1 && qy + 1 == qh {
            0b0101
        } else {
            0b1111
        };
        // §7.3.5 Formulae (1) and (2) from the pattern of the quad to
        // the left and the exponents above.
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
        let mut qx = 0;
        while qx < qw {
            // A quad pair takes at most 2 × (7 + 3 + 5 + 4) VLC bits.
            vlc.fill();
            let x = 2 * qx;
            let pair = qx + 1 < qw;
            let up1 = u32::from_le_bytes(above[x..x + 4].try_into().unwrap());
            let t1 = sig_emb(context(left, up1), table, &mut mel, &mut vlc, &mut failed);
            let (t2, up2) = if pair {
                let up2 = u32::from_le_bytes(above[x + 2..x + 6].try_into().unwrap());
                let c2 = context(tuple_rho(t1) & visible, up2);
                (sig_emb(c2, table, &mut mel, &mut vlc, &mut failed), up2)
            } else {
                (0, 0)
            };

            // §7.3.4 / §7.3.6: prefixes, suffixes, extensions, each for
            // the first quad then the second.
            let off1 = (t1 >> TUPLE_U_OFF_SHIFT) & 1;
            let off2 = (t2 >> TUPLE_U_OFF_SHIFT) & 1;
            let (u1, u2) = if first && off1 & off2 == 1 {
                if mel.sym() == 1 {
                    // Formula (4) for both quads.
                    let (u1, u2) = u_pair(&mut vlc, 1, 1);
                    (2 + u1, 2 + u2)
                } else {
                    let p1 = u_prefix(&mut vlc, 1);
                    if p1 > 2 {
                        // u_q1 > 2: one bit stands in for the second
                        // quad's prefix step.
                        let u_bit = vlc.take(1);
                        let s1 = u_suffix(&mut vlc, p1);
                        let e1 = u_extension(&mut vlc, s1);
                        (p1 + s1 + 4 * e1, u_bit + 1)
                    } else {
                        let p2 = u_prefix(&mut vlc, 1);
                        let s1 = u_suffix(&mut vlc, p1);
                        let s2 = u_suffix(&mut vlc, p2);
                        let e1 = u_extension(&mut vlc, s1);
                        let e2 = u_extension(&mut vlc, s2);
                        (p1 + s1 + 4 * e1, p2 + s2 + 4 * e2)
                    }
                }
            } else {
                // Formula (3); a quad with u_off = 0 takes no bits.
                u_pair(&mut vlc, off1, off2)
            };
            // Bits taken from before the start of the VLC stream.
            failed |= vlc.avail < 0;

            let kappa1 = if first {
                1
            } else {
                exponent_predictor(up1, tuple_rho(t1))
            };
            quad_samples(
                t1,
                kappa1,
                u1,
                &mut magsgn,
                &mut top[x..x + 2],
                &mut bottom[x..x + 2],
                &mut below[x + 1..x + 3],
            );
            left = tuple_rho(t1) & visible;
            if pair {
                let kappa2 = if first {
                    1
                } else {
                    exponent_predictor(up2, tuple_rho(t2))
                };
                quad_samples(
                    t2,
                    kappa2,
                    u2,
                    &mut magsgn,
                    &mut top[x + 2..x + 4],
                    &mut bottom[x + 2..x + 4],
                    &mut below[x + 3..x + 5],
                );
                left = tuple_rho(t2) & visible;
            }
            qx += 2;
        }
        if failed || magsgn.failed {
            return Err(Error::HtCorruptSegment);
        }
        if width % 2 == 1 {
            // The padding column is not a neighbour of anything.
            below[stride] = 0;
        }
        core::mem::swap(&mut above, &mut below);
    }

    // §7.2: padded samples are zero.
    if width % 2 == 1 {
        for row in vals.chunks_exact_mut(stride) {
            row[stride - 1] = 0;
        }
    }
    if height % 2 == 1 {
        let last = vals.len() - stride;
        vals[last..].fill(0);
    }
    Ok(CleanupSamples { stride, vals })
}

/// Bits of a per-sample refinement flag byte.
pub(crate) const FLAG_R: u8 = 1;
/// `z_n`: the sample has a refinement bit.
pub(crate) const FLAG_Z: u8 = 2;
/// The sign decoded by the SigProp pass (meaningful when `r_n = 1` and
/// the sample was insignificant in the cleanup pass).
pub(crate) const FLAG_SIGN: u8 = 4;

/// Decode the HT SigProp pass (§7.4) and, for `z_blk = 3`, the HT
/// MagRef pass (§7.5) from the HT refinement segment, given the
/// cleanup samples. Returns one flag byte per sample in raster order
/// (`width × height`): [`FLAG_R`], [`FLAG_Z`], [`FLAG_SIGN`].
///
/// The passes work on one nibble per stripe column (bit `r` = stripe
/// row `r`) for each of σ, `r`, `z` and the sign, in arrays padded by a
/// column either side and a stripe above and below. The propagation
/// neighbourhood of a whole column is then three six-bit words (the
/// column and its two neighbours, each with the row above and the row
/// below the stripe); only the dependence of a sample on the one just
/// above it in its own column is resolved bit by bit. `causal` is the
/// `SPcod` / `SPcoc` bit 3 reading of §7.4: the row below the stripe is
/// then not in the propagation neighbourhood.
pub(crate) fn decode_refinement(
    width: usize,
    height: usize,
    cleanup: &CleanupSamples,
    refinement: &[u8],
    z_blk: u8,
    causal: bool,
) -> Result<Vec<u8>, Error> {
    let stripes = height.div_ceil(4);
    let cw = width + 2;
    let mut sigma = vec![0u8; (stripes + 2) * cw];
    for (y, row) in cleanup
        .vals
        .chunks_exact(cleanup.stride)
        .take(height)
        .enumerate()
    {
        let base = (y / 4 + 1) * cw + 1;
        let bit = (y % 4) as u32;
        for (slot, &value) in sigma[base..base + width].iter_mut().zip(row) {
            *slot |= u8::from(value != 0) << bit;
        }
    }
    let mut refined = vec![0u8; (stripes + 2) * cw];
    let mut indicator = vec![0u8; (stripes + 2) * cw];
    let mut signs = vec![0u8; (stripes + 2) * cw];

    // §7.4.
    let mut sp = ForwardBits::new(refinement, ForwardTail::Zeros);
    for stripe in 0..stripes {
        let rows = (height - 4 * stripe).min(4) as u32;
        let rows_mask = (1u32 << rows) - 1;
        let base = (stripe + 1) * cw;
        // σ | r of a column of this stripe with the row above in bit 0,
        // the stripe rows in bits 1..5 and the row below in bit 5.
        let column = |refined: &[u8], i: usize| -> u32 {
            let up = u32::from(sigma[base - cw + i] | refined[base - cw + i]) >> 3;
            let own = u32::from(sigma[base + i] | refined[base + i]);
            let down = if causal {
                0
            } else {
                u32::from(sigma[base + cw + i]) & 1
            };
            up | (own << 1) | (down << 5)
        };
        let mut x0 = 0;
        while x0 < width {
            let end = (x0 + 4).min(width);
            // Magnitude step of the column group.
            for x in x0..end {
                let left = column(&refined, x);
                let mid = column(&refined, x + 1);
                let right = column(&refined, x + 2);
                let sides = left | right;
                let all = sides | mid;
                // Row r: the three above (bit r), the three below (bit
                // r + 2), left and right (bit r + 1).
                let fixed = (all | (all >> 2) | (sides >> 1)) & 15;
                let open = !u32::from(sigma[base + x + 1]) & rows_mask;
                let mut r_bits = 0u32;
                let mut z_bits = 0u32;
                for row in 0..rows {
                    // The sample above in this column may just have
                    // been refined to 1.
                    if ((fixed | (r_bits << 1)) & open) >> row & 1 != 0 {
                        z_bits |= 1 << row;
                        r_bits |= sp.bits(1) << row;
                    }
                }
                refined[base + x + 1] = r_bits as u8;
                indicator[base + x + 1] = z_bits as u8;
            }
            // Sign step of the same columns.
            for x in x0..end {
                let mut pending = u32::from(refined[base + x + 1]);
                let mut sign_bits = 0u32;
                while pending != 0 {
                    let row = pending.trailing_zeros();
                    pending &= pending - 1;
                    sign_bits |= sp.bits(1) << row;
                }
                signs[base + x + 1] = sign_bits as u8;
            }
            x0 = end;
        }
        if sp.failed {
            return Err(Error::HtCorruptSegment);
        }
    }

    // §7.5.
    if z_blk >= 3 {
        let mut mr = BackwardBits::magref(refinement);
        for stripe in 0..stripes {
            let base = (stripe + 1) * cw + 1;
            for x in 0..width {
                let significant = u32::from(sigma[base + x]);
                let mut pending = significant;
                let mut r_bits = 0u32;
                while pending != 0 {
                    let row = pending.trailing_zeros();
                    pending &= pending - 1;
                    r_bits |= mr.bit() << row;
                }
                refined[base + x] |= r_bits as u8;
                indicator[base + x] |= significant as u8;
            }
        }
    }

    let mut flags = vec![0u8; width * height];
    for (y, row) in flags.chunks_exact_mut(width).enumerate() {
        let base = (y / 4 + 1) * cw + 1;
        let bit = (y % 4) as u32;
        for (x, flag) in row.iter_mut().enumerate() {
            let i = base + x;
            *flag = (((refined[i] >> bit) & 1) * FLAG_R)
                | (((indicator[i] >> bit) & 1) * FLAG_Z)
                | (((signs[i] >> bit) & 1) * FLAG_SIGN);
        }
    }
    Ok(flags)
}

/// One decoded HT set: the cleanup samples and, when refinement passes
/// were decoded, the per-sample refinement flags.
pub(crate) struct HtSamples {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) cleanup: CleanupSamples,
    /// `width × height` flag bytes; `None` for `Z_blk = 1`.
    pub(crate) flags: Option<Vec<u8>>,
    /// `S_blk` (§B.3).
    pub(crate) s_blk: u32,
}

/// Decode the `z_blk` passes of an HT set (`z_blk ≥ 1`, a non-empty
/// cleanup segment) and check the §7.6 magnitude bound: a cleanup
/// magnitude has at most `S_blk + 1` bit-planes.
pub(crate) fn decode_ht_samples(
    width: usize,
    height: usize,
    cleanup: &[u8],
    refinement: &[u8],
    z_blk: u8,
    s_blk: u32,
    causal: bool,
) -> Result<HtSamples, Error> {
    let samples = decode_cleanup(width, height, cleanup)?;
    let mu_bits = s_blk.saturating_add(1).min(31);
    let any = samples.vals.iter().fold(0u32, |acc, &v| acc | v) & 0x7FFF_FFFF;
    if any >> mu_bits != 0 {
        return Err(Error::HtCorruptSegment);
    }
    let flags = if z_blk >= 2 {
        Some(decode_refinement(
            width, height, &samples, refinement, z_blk, causal,
        )?)
    } else {
        None
    };
    Ok(HtSamples {
        width,
        height,
        cleanup: samples,
        flags,
        s_blk,
    })
}

impl HtSamples {
    /// Feed every sample, in raster order, to `emit` as `(bits, sign,
    /// Nb)`: the §7.6 magnitude bits `MSB_1 … MSB_Nb` as an integer
    /// (`μ_n`, with `r_n` appended where `z_n = 1`), the sign, and
    /// `Nb = S_blk + 1 + z_n`.
    #[inline(always)]
    pub(crate) fn for_each(&self, mut emit: impl FnMut(u32, bool, u32)) {
        let base = self.s_blk + 1;
        let rows = self.cleanup.vals.chunks_exact(self.cleanup.stride);
        match &self.flags {
            None => {
                for row in rows.take(self.height) {
                    for &value in &row[..self.width] {
                        emit(value & 0x7FFF_FFFF, value >> 31 != 0, base);
                    }
                }
            }
            Some(flags) => {
                for (row, flags) in rows.zip(flags.chunks_exact(self.width)) {
                    for (&value, &flag) in row.iter().zip(flags) {
                        let mu = value & 0x7FFF_FFFF;
                        let (bits, nb) = if flag & FLAG_Z != 0 {
                            ((mu << 1) | u32::from(flag & FLAG_R), base + 1)
                        } else {
                            (mu, base)
                        };
                        // A sample the SigProp pass made significant
                        // carries the sign that pass decoded.
                        let sign = if mu != 0 {
                            value >> 31 != 0
                        } else {
                            flag & FLAG_SIGN != 0
                        };
                        emit(bits, sign, nb);
                    }
                }
            }
        }
    }

    /// The packed `μ | s` words of the cleanup pass, one slice of
    /// `width` samples per row.
    pub(crate) fn cleanup_rows(&self) -> impl Iterator<Item = &[u32]> {
        self.cleanup
            .vals
            .chunks_exact(self.cleanup.stride)
            .take(self.height)
            .map(|row| &row[..self.width])
    }

    /// Whether every sample has `Nb = S_blk + 1` (no refinement pass
    /// was decoded).
    pub(crate) fn cleanup_only(&self) -> bool {
        self.flags.is_none()
    }
}
