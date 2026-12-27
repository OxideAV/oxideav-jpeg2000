//! Inverse discrete wavelet transform — T.800 Annex F (§F.3).
//!
//! This module implements the **decoder-side** sub-band reconstruction
//! procedure that lifts the de-quantised wavelet coefficients
//! (`Rqb(u, v)`, the output of [`crate::dequant`]) back into image-
//! domain samples for a tile-component. It covers exactly the
//! normative §F.3 path:
//!
//! * **§F.3.1 — The IDWT procedure.** Iterate `2D_SR` over the
//!   `lev = NL .. 1` decomposition levels, each step folding the four
//!   sub-bands `(levLL, levHL, levLH, levHH)` into the next level's
//!   `(lev - 1)LL` band, until `0LL` (the reconstructed tile
//!   component) is obtained.
//! * **§F.3.2 — The 2D_SR procedure.** `2D_INTERLEAVE` followed by
//!   `HOR_SR` followed by `VER_SR`, producing the reconstructed
//!   `(lev - 1)LL` two-dimensional array.
//! * **§F.3.3 — The 2D_INTERLEAVE procedure.** Place the four sub-
//!   band coefficients on the even/odd sample-grid lattice so that
//!   `a(2u,   2v)   = aLL(u, v)`,
//!   `a(2u+1, 2v)   = aHL(u, v)`,
//!   `a(2u,   2v+1) = aLH(u, v)`,
//!   `a(2u+1, 2v+1) = aHH(u, v)`.
//! * **§F.3.4 + §F.3.5 — The HOR_SR / VER_SR procedures.** Apply the
//!   1D sub-band reconstruction along every row / every column of
//!   the interleaved array.
//! * **§F.3.6 — The 1D_SR procedure.** Length-one short-circuit
//!   (`X(i0) = Y(i0)` if `i0` is even, `X(i0) = Y(i0)/2` if odd) plus
//!   the length-≥-2 `1D_EXTR` → `1D_FILTR` pipeline.
//! * **§F.3.7 — The 1D_EXTR procedure (periodic symmetric
//!   extension).** Equation F-3 `Yext(i) = Y(PSEO(i, i0, il))` with
//!   the closed-form PSEO of Equation F-4, plus the minimum
//!   extension parameters of Tables F.2 and F.3 (`ileft5-3`,
//!   `iright5-3`, `ileft9-7`, `iright9-7` keyed on the parity of
//!   `i0` and `il`).
//! * **§F.3.8.1 — The 1D_FILTR5-3R (reversible) procedure.** The two-
//!   step lifting of Equations F-5 and F-6 with the integer-rounding
//!   `⌊·/4⌋` / `⌊·/2⌋` divisions (`>> 2` / `>> 1` on floored ints
//!   per the §F prologue's "all divisions round toward minus
//!   infinity" convention).
//! * **§F.3.8.2 — The 1D_FILTR9-7I (irreversible) procedure.** The
//!   six-step lifting of Equation F-7 with the parameters
//!   `(α, β, γ, δ, K)` of Table F.4.
//!
//! The §F.4 **forward (analysis) DWT** is now covered too — the
//! `fdwt_1d_5x3` / `fdwt_1d_9x7` 1-D filters, the `hor_sd` / `ver_sd`
//! row / column drivers, and the `sd_2d_5x3` / `sd_2d_9x7` single-level
//! 2-D analysis, each the exact algebraic inverse of its §F.3 synthesis
//! sibling (bit-exact for 5-3, to floating-point round-off for 9-7).
//!
//! ## What this module does NOT cover
//!
//! * **MCT.** The multi-component transform (Annex G) is a separate
//!   later round.
//! * **Bit-depth de-scaling.** Annex G's reverse DC-level shift
//!   takes the reconstructed coefficients of the LL band at
//!   `lev = 0` and adds `2^(RI - 1)` for unsigned components; that
//!   step is the dequant / MCT round's responsibility, not the
//!   DWT's.
//! * **Codeblock → sub-band reassembly.** The reconstructed
//!   coefficients delivered to this module are assumed to already
//!   be tier-2-assembled into `(u, v)` rectangular sub-band arrays
//!   keyed by [`crate::geometry::SubBandOrientation`]. The bridge
//!   from `t1::CodeBlock` outputs to these `SubBand` arrays is a
//!   separate later round.
//!
//! ## Clean-room provenance
//!
//! Implemented solely from
//! `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` Annex F (§F.3
//! prologue; §F.3.1 IDWT; §F.3.2 2D_SR; §F.3.3 2D_INTERLEAVE; §F.3.4
//! HOR_SR; §F.3.5 VER_SR; §F.3.6 1D_SR + length-one parity rule;
//! §F.3.7 1D_EXTR + Equations F-3 / F-4 + Tables F.2 / F.3; §F.3.8.1
//! 1D_FILTR5-3R + Equations F-5 / F-6; §F.3.8.2 1D_FILTR9-7I +
//! Equation F-7 + Table F.4 lifting parameters).
//!
//! ## Numerical model
//!
//! The 5-3 reversible path is an integer-in / integer-out lifting
//! filter; this module operates on `i32` arrays directly.
//!
//! The 9-7 irreversible path is a real-valued lifting filter; this
//! module operates on `f64` arrays. The Table F.4 parameters are
//! the **approximate-value** decimal expansions transcribed
//! verbatim from the spec; that's the precision the standard prints
//! and matches the §F prologue's "approximate value" column.

#![allow(clippy::needless_range_loop)]
#![allow(clippy::manual_div_ceil)]

use crate::Error;
use crate::geometry::SubBandOrientation;

// =====================================================================
// §F.3.8.2.1 — Lifting parameters for the 9-7 irreversible filter.
// =====================================================================

/// Table F.4 — `α` for the 9-7 irreversible filter (`-g4 / g3`,
/// approximate value `-1.586 134 342 059 924`).
pub const ALPHA_9X7: f64 = -1.586_134_342_059_924;

/// Table F.4 — `β` for the 9-7 irreversible filter (`g3 / r1`,
/// approximate value `-0.052 980 118 572 961`).
pub const BETA_9X7: f64 = -0.052_980_118_572_961;

/// Table F.4 — `γ` for the 9-7 irreversible filter (`r1 / s0`,
/// approximate value `0.882 911 075 530 934`).
pub const GAMMA_9X7: f64 = 0.882_911_075_530_934;

/// Table F.4 — `δ` for the 9-7 irreversible filter (`s0 / t0`,
/// approximate value `0.443 506 852 043 971`).
pub const DELTA_9X7: f64 = 0.443_506_852_043_971;

/// Table F.4 — `K` scaling parameter for the 9-7 irreversible
/// filter (`1 / t0`, approximate value `1.230 174 104 914 001`).
pub const K_9X7: f64 = 1.230_174_104_914_001;

// =====================================================================
// §F.3.7 — Periodic symmetric extension.
// =====================================================================

/// §F.3.7 Equation F-4 — `PSEO(i, i0, il)`.
///
/// The closed-form periodic-symmetric-extension index of T.800
/// Equation F-4:
///
/// ```text
///   PSEO(i, i0, il) = i0 + min( mod(i - i0, 2*(il - i0 - 1)),
///                               2*(il - i0 - 1) - mod(i - i0,
///                                                     2*(il - i0 - 1)) )
/// ```
///
/// `i0` is the index of the first signal coefficient and `il` is
/// the index immediately following the last (so the signal has
/// `il - i0` coefficients).
///
/// The function returns a valid in-bounds index in `i0..il` for
/// any `i: i32`; this is the §F.3.7 "extension of the signal with
/// the signal coefficients obtained by a reflection" mapping
/// generalised to indices arbitrarily far outside the signal
/// (Annex F notes that this is required when higher decomposition
/// levels are involved).
///
/// # Panics
///
/// Panics if `i0 >= il` (an empty or inverted signal range is a
/// programmer error — the §F.3.6 length-one short-circuit
/// guarantees the filter never sees this).
pub fn pseo(i: i32, i0: i32, il: i32) -> i32 {
    assert!(
        i0 < il,
        "pseo: signal range i0={} il={} must satisfy i0 < il",
        i0,
        il
    );
    let len = il - i0;
    if len == 1 {
        // Degenerate single-coefficient signal; the §F.3.6 1D_SR
        // length-one rule short-circuits before extension is
        // applied, so any sensible answer suffices. Return i0.
        return i0;
    }
    let period = 2 * (len - 1);
    // Euclidean mod into [0, period).
    let raw = (i - i0).rem_euclid(period);
    let folded = raw.min(period - raw);
    i0 + folded
}

/// §F.3.7 Tables F.2 and F.3 — minimum extension parameters for
/// the 5-3 reversible filter, keyed on the parity of `i0` and `il`.
///
/// Returns `(ileft, iright)`.
pub fn extension_amounts_5x3(i0: i32, il: i32) -> (i32, i32) {
    let ileft = if i0.rem_euclid(2) == 0 { 1 } else { 2 };
    let iright = if il.rem_euclid(2) == 1 { 1 } else { 2 };
    (ileft, iright)
}

/// §F.3.7 Tables F.2 and F.3 — minimum extension parameters for
/// the 9-7 irreversible filter, keyed on the parity of `i0` and
/// `il`.
///
/// Returns `(ileft, iright)`.
pub fn extension_amounts_9x7(i0: i32, il: i32) -> (i32, i32) {
    let ileft = if i0.rem_euclid(2) == 0 { 3 } else { 4 };
    let iright = if il.rem_euclid(2) == 1 { 3 } else { 4 };
    (ileft, iright)
}

// =====================================================================
// §F.3.8.1 — The 1D_FILTR5-3R procedure.
// =====================================================================

/// §F.3.6 1D_SR — length-one short-circuit, 5-3 reversible.
///
/// For `i0 == il - 1` (single coefficient): `X(i0) = Y(i0)` if `i0`
/// is even (the lone coefficient is an `LL` sample), and
/// `X(i0) = Y(i0) / 2` if `i0` is odd (the lone coefficient is an
/// `HL` / `LH` / `HH` sample whose lifting partner is absent). The
/// division is floor-rounded per the §F prologue convention.
fn length_one_5x3(y_i0: i32, i0: i32) -> i32 {
    if i0.rem_euclid(2) == 0 {
        y_i0
    } else {
        // Spec: "X(i0) to Y(i0)/2"; we use floor division which
        // matches the §F prologue's round-toward-minus-infinity
        // convention. `i32::div_euclid` for x >= 0 == standard
        // floor; for negatives it still floors.
        y_i0.div_euclid(2)
    }
}

/// §F.3.6 + §F.3.7 + §F.3.8.1 — full 1D_SR for the 5-3 reversible
/// filter.
///
/// Takes the signal `y[i0..il]` (i.e. coefficient index `i0 + k`
/// lives in `y[k]` for `k = 0 .. il - i0`) and writes the inverse-
/// filtered output to `x[i0..il]` (same layout).
///
/// Each lifting step reads only the immediate neighbours. Interior
/// samples are indexed directly; at either endpoint Equation F-4
/// reflects the missing neighbour to the adjacent sample.
///
/// # Errors
///
/// Returns [`Error::InvalidMarkerLength`] if `y.len() != il - i0`
/// or `x.len() != il - i0` (length-mismatch is a caller bug, but
/// surfacing it as a typed Error keeps the §F.3.6 boundary tidy).
pub fn idwt_1d_5x3(y: &[i32], x: &mut [i32], i0: i32, il: i32) -> Result<(), Error> {
    let (i0, _, len) = signal_span(i0, il)?;
    if y.len() != len || x.len() != len {
        return Err(Error::InvalidMarkerLength);
    }
    // §F.3.6 length-one branch.
    if len == 1 {
        x[0] = length_one_5x3(y[0], i0);
        return Ok(());
    }
    // §F.3.8.1 Equation F-5 — even-index outputs:
    //     X(2n) = Yext(2n) - ⌊ (Yext(2n - 1) + Yext(2n + 1) + 2) / 4 ⌋
    //                                                     for ⌈i0/2⌉ ≤ n < ⌈il/2⌉
    let mut k = i0.rem_euclid(2) as usize;
    while k < len {
        let left = if k == 0 { y[1] } else { y[k - 1] };
        let right = if k + 1 == len { y[len - 2] } else { y[k + 1] };
        x[k] = y[k] - div_floor(left + right + 2, 4);
        k += 2;
    }
    // §F.3.8.1 Equation F-6 — odd-index outputs:
    //     X(2n + 1) = Yext(2n + 1) + ⌊ (X(2n) + X(2n + 2)) / 2 ⌋
    //                                                     for ⌊i0/2⌋ ≤ n < ⌊il/2⌋
    let mut k = 1 - i0.rem_euclid(2) as usize;
    while k < len {
        // Both neighbours have even absolute indices and were written
        // by the first lifting step, including reflected endpoints.
        let left = if k == 0 { x[1] } else { x[k - 1] };
        let right = if k + 1 == len { x[len - 2] } else { x[k + 1] };
        x[k] = y[k] + div_floor(left + right, 2);
        k += 2;
    }
    Ok(())
}

// =====================================================================
// §F.3.8.2 — The 1D_FILTR9-7I procedure.
// =====================================================================

/// §F.3.6 length-one short-circuit, 9-7 irreversible (real-valued).
fn length_one_9x7(y_i0: f64, i0: i32) -> f64 {
    if i0.rem_euclid(2) == 0 {
        y_i0
    } else {
        y_i0 / 2.0
    }
}

/// §F.3.6 + §F.3.7 + §F.3.8.2 — full 1D_SR for the 9-7 irreversible
/// filter.
///
/// Takes the signal `y[i0..il]` and writes the inverse-filtered
/// output to `x[i0..il]`.
///
/// The lifting steps of Equation F-7 are applied in the spec-
/// mandated order STEP1 → STEP2 → STEP3 → STEP4 → STEP5 → STEP6,
/// each over its own index range. The implementation materialises
/// a working buffer of length `(il - i0) + ileft + iright`, where
/// `(ileft, iright)` come from Table F.3 (`9-7` row). Index
/// arithmetic on this buffer is done in extended-index space `j =
/// i + ileft - i0`, so `buf[j]` corresponds to coefficient index
/// `i = j + i0 - ileft`. All in-range writes are then copied out
/// to `x`.
///
/// # Errors
///
/// Returns [`Error::InvalidMarkerLength`] if `y.len() != il - i0`
/// or `x.len() != il - i0` or `i0 >= il`.
pub fn idwt_1d_9x7(y: &[f64], x: &mut [f64], i0: i32, il: i32) -> Result<(), Error> {
    idwt_1d_9x7_with_scratch(y, x, i0, il, &mut Vec::new())
}

fn idwt_1d_9x7_with_scratch(
    y: &[f64],
    x: &mut [f64],
    i0: i32,
    il: i32,
    buf: &mut Vec<f64>,
) -> Result<(), Error> {
    let (i0, il, len) = signal_span(i0, il)?;
    if y.len() != len || x.len() != len {
        return Err(Error::InvalidMarkerLength);
    }
    if len == 1 {
        x[0] = length_one_9x7(y[0], i0);
        return Ok(());
    }
    // Table F.3 minimum extensions guarantee the OUTPUT X(k) for
    // `i0 ≤ k < il` is correct, but the §F.3.8.2 prose's
    // intermediate ranges access indices up to `2*⌈il/2⌉ + 3` on
    // the right and as low as `2*(⌊i0/2⌋ - 2) - 1` on the left.
    // We size the working buffer to those bounds, which always
    // exceed Table F.3's `iright = 3` / `ileft = 3` minimums and
    // pass the §F.3.7 "Values equal to or greater than … will
    // produce the same array X" rider.
    let n_floor_i0 = div_floor(i0, 2);
    let n_ceil_il = div_floor(il + 1, 2);
    let access_lo: i32 = 2 * (n_floor_i0 - 2) - 1;
    let access_hi: i32 = 2 * (n_ceil_il + 1) + 1;
    let ileft = (i0 - access_lo).max(3);
    let iright = (access_hi - (il - 1)).max(3);
    let ext_len = (len as i32 + ileft + iright) as usize;
    // Reuse capacity across rows/columns; the fill below overwrites every
    // active slot before any lifting step reads it.
    buf.resize(ext_len, 0.0);
    // Fill buf so that coefficient index `i` lives at buf[i - i0 + ileft].
    for j in 0..ext_len {
        let i = j as i32 + i0 - ileft;
        let folded = pseo(i, i0, il);
        buf[j] = y[(folded - i0) as usize];
    }
    // Convenience: convert a coefficient index `i` to buf-slot.
    let slot = |i: i32| -> usize { (i - i0 + ileft) as usize };
    // Index ranges per §F.3.8.2 prose ("Firstly, step 1 is
    // performed for all values of n such that ⌊i0/2⌋ - 1 ≤ n
    // < ⌈il/2⌉ + 2 …").
    let n_lo = |off: i32| -> i32 { div_floor(i0, 2) + off };
    let n_hi = |off: i32| -> i32 { div_floor(il + 1, 2) + off };
    // STEP1: X(2n) = K * Yext(2n),     ⌊i0/2⌋ - 1 ≤ n < ⌈il/2⌉ + 2.
    for n in n_lo(-1)..n_hi(2) {
        let i = 2 * n;
        buf[slot(i)] = K_9X7 * buf[slot(i)];
    }
    // STEP2: X(2n + 1) = (1/K) * Yext(2n + 1),
    //                                  ⌊i0/2⌋ - 2 ≤ n < ⌈il/2⌉ + 2.
    let n_lo_b = div_floor(i0, 2);
    let n_hi_b = div_floor(il + 1, 2);
    for n in (n_lo_b - 2)..(n_hi_b + 2) {
        let i = 2 * n + 1;
        buf[slot(i)] = (1.0 / K_9X7) * buf[slot(i)];
    }
    // STEP3: X(2n) -= δ * (X(2n - 1) + X(2n + 1)),
    //                                  ⌊i0/2⌋ - 1 ≤ n < ⌈il/2⌉ + 2.
    for n in n_lo(-1)..n_hi(2) {
        let i = 2 * n;
        buf[slot(i)] += -DELTA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
    }
    // STEP4: X(2n + 1) -= γ * (X(2n) + X(2n + 2)),
    //                                  ⌊i0/2⌋ - 1 ≤ n < ⌈il/2⌉ + 1.
    for n in n_lo(-1)..n_hi(1) {
        let i = 2 * n + 1;
        buf[slot(i)] += -GAMMA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
    }
    // STEP5: X(2n) -= β * (X(2n - 1) + X(2n + 1)),
    //                                  ⌊i0/2⌋ ≤ n < ⌈il/2⌉ + 1.
    for n in n_lo(0)..n_hi(1) {
        let i = 2 * n;
        buf[slot(i)] += -BETA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
    }
    // STEP6: X(2n + 1) -= α * (X(2n) + X(2n + 2)),
    //                                  ⌊i0/2⌋ ≤ n < ⌈il/2⌉.
    for n in n_lo(0)..n_hi(0) {
        let i = 2 * n + 1;
        buf[slot(i)] += -ALPHA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
    }
    // Copy in-range outputs into x.
    for k in 0..len {
        let i = i0 + k as i32;
        x[k] = buf[slot(i)];
    }
    Ok(())
}

// =====================================================================
// §F.3.3 — The 2D_INTERLEAVE procedure.
// =====================================================================

/// §F.3.3 — interleave the four sub-bands of a single resolution-
/// level decomposition into a single 2D array on the even/odd
/// sample-grid lattice.
///
/// The input sub-bands are passed in scan order with `(width,
/// height)` dimensions; the output is a 2D `i32` (or `f64`) array of
/// dimensions `(ll.0 + hl.0, ll.1 + lh.1)`. Per §F.3.3 the low-pass
/// coefficients occupy the **even absolute** lattice positions and
/// the high-pass the odd ones, so the output array — anchored at the
/// resolution level's `(i0, j0)` origin (§B.5 / Equation B-14, the
/// same origin the §F.3.4–5 filters receive) — places `aLL(u, v)` at
/// relative `(2u + (i0 & 1), 2v + (j0 & 1))`, `aHL` at
/// `(2u + 1 − (i0 & 1), 2v + (j0 & 1))`, and so on: for an
/// even-anchored level `LL` lands on `(2u, 2v)` exactly as the
/// classical layout, while an odd anchor (a tile away from the
/// reference-grid origin) shifts the lattice by one so the absolute
/// parity is preserved.
///
/// # Errors
///
/// Returns [`Error::InvalidMarkerLength`] if any sub-band slice's
/// length disagrees with its declared `(w, h)` or if the sub-band
/// widths / heights are not consistent with §F.3.3:
/// `ll_w + hl_w == lh_w + hh_w == out_w`, similarly for heights.
#[allow(clippy::too_many_arguments)]
pub fn interleave_2d_i32(
    ll: &[i32],
    ll_dims: (usize, usize),
    hl: &[i32],
    hl_dims: (usize, usize),
    lh: &[i32],
    lh_dims: (usize, usize),
    hh: &[i32],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<i32>, Error> {
    interleave_2d(
        ll, ll_dims, hl, hl_dims, lh, lh_dims, hh, hh_dims, i0, j0, 1,
    )
}

/// §F.3.3 — `f64` variant of [`interleave_2d_i32`] for the 9-7
/// irreversible path.
#[allow(clippy::too_many_arguments)]
pub fn interleave_2d_f64(
    ll: &[f64],
    ll_dims: (usize, usize),
    hl: &[f64],
    hl_dims: (usize, usize),
    lh: &[f64],
    lh_dims: (usize, usize),
    hh: &[f64],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<f64>, Error> {
    interleave_2d(
        ll, ll_dims, hl, hl_dims, lh, lh_dims, hh, hh_dims, i0, j0, 1,
    )
}

/// §F.3.3 2D_INTERLEAVE for either sample type, output rows shared out
/// over up to `threads` workers.
///
/// Each output row draws from one low-pass and one high-pass row —
/// (`LL`, `HL`) on the rows of low-pass vertical parity, (`LH`, `HH`)
/// on the others — alternating column by column from the low-pass
/// horizontal parity.
#[allow(clippy::too_many_arguments)]
pub(crate) fn interleave_2d<T: Copy + Default + Send + Sync>(
    ll: &[T],
    ll_dims: (usize, usize),
    hl: &[T],
    hl_dims: (usize, usize),
    lh: &[T],
    lh_dims: (usize, usize),
    hh: &[T],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<Interleaved2D<T>, Error> {
    interleave_2d_rows(
        ll, ll_dims, hl, hl_dims, lh, lh_dims, hh, hh_dims, i0, j0, threads, None,
    )
    .map(|(lattice, _)| lattice)
}

/// [`interleave_2d`], with the §F.3.4 row filter `line(low_in, high_in,
/// low, high, parity)` applied on the way when one is given: each
/// output row is filtered as the two band rows it is made of (read
/// where they lie, filtered into a working row), before they are woven
/// together, so the lattice is written once and the filter runs on
/// contiguous samples. The flag returned says whether the rows were
/// filtered — they are not when the band extents fit no single lattice,
/// in which case the caller filters the lattice it gets.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn interleave_2d_rows<T: Copy + Default + Send + Sync>(
    ll: &[T],
    ll_dims: (usize, usize),
    hl: &[T],
    hl_dims: (usize, usize),
    lh: &[T],
    lh_dims: (usize, usize),
    hh: &[T],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
    threads: usize,
    line: Option<fn(&[T], &[T], &mut [T], &mut [T], usize)>,
) -> Result<(Interleaved2D<T>, bool), Error> {
    let out_w = ll_dims.0 + hl_dims.0;
    let out_h = ll_dims.1 + lh_dims.1;
    validate_subband_grid(ll_dims, hl_dims, lh_dims, hh_dims)?;
    if ll.len() != ll_dims.0 * ll_dims.1
        || hl.len() != hl_dims.0 * hl_dims.1
        || lh.len() != lh_dims.0 * lh_dims.1
        || hh.len() != hh_dims.0 * hh_dims.1
    {
        return Err(Error::InvalidMarkerLength);
    }
    // Relative offset of the first low-pass column/row: 0 for an even
    // anchor, 1 for an odd one (2·⌈i0/2⌉ − i0). The high-pass offset is
    // its complement.
    let lo_x = (i0 & 1) as usize;
    let hi_x = 1 - lo_x;
    let lo_y = (j0 & 1) as usize;
    let hi_y = 1 - lo_y;
    let mut data = vec![T::default(); out_w * out_h];
    // On a regular lattice the band that owns offset 0 has as many
    // samples as the other one, or exactly one more.
    let regular = |first: usize, second: usize| first == second || first == second + 1;
    let (lo_w, hi_w) = (ll_dims.0, hl_dims.0);
    let regular_x = if lo_x == 0 {
        regular(lo_w, hi_w)
    } else {
        regular(hi_w, lo_w)
    };
    let regular_y = if lo_y == 0 {
        regular(ll_dims.1, lh_dims.1)
    } else {
        regular(lh_dims.1, ll_dims.1)
    };
    if !(regular_x && regular_y) || out_w == 0 {
        // Band extents no single lattice produces: place sample by
        // sample at the Equation-defined positions.
        let mut place = |band: &[T], dims: (usize, usize), off_x: usize, off_y: usize| {
            for v in 0..dims.1 {
                for u in 0..dims.0 {
                    data[(2 * v + off_y) * out_w + 2 * u + off_x] = band[v * dims.0 + u];
                }
            }
        };
        place(ll, ll_dims, lo_x, lo_y);
        place(hl, hl_dims, hi_x, lo_y);
        place(lh, lh_dims, lo_x, hi_y);
        place(hh, hh_dims, hi_x, hi_y);
        return Ok((
            Interleaved2D {
                data,
                width: out_w,
                height: out_h,
            },
            false,
        ));
    }
    let budget = lattice_budget(threads, data.len());
    crate::parallel::for_each_run(budget, &mut data, out_w, |first_row, rows| {
        // The two band rows of the row being filtered.
        let mut bands = match line {
            Some(_) => vec![T::default(); out_w],
            None => Vec::new(),
        };
        for (offset, row) in rows.chunks_mut(out_w).enumerate() {
            let y = first_row + offset;
            // Rows of low-pass vertical parity sit at lo_y, lo_y + 2, …
            let (low, high, v) = if y % 2 == lo_y {
                (ll, hl, y / 2)
            } else {
                (lh, hh, y / 2)
            };
            let mut low = &low[v * lo_w..(v + 1) * lo_w];
            let mut high = &high[v * hi_w..(v + 1) * hi_w];
            if let Some(line) = line {
                let (low_work, high_work) = bands.split_at_mut(lo_w);
                line(low, high, low_work, high_work, lo_x);
                (low, high) = (low_work, high_work);
            }
            if lo_x == 0 {
                merge_line(row, low, high);
            } else {
                merge_line(row, high, low);
            }
        }
    });
    Ok((
        Interleaved2D {
            data,
            width: out_w,
            height: out_h,
        },
        line.is_some(),
    ))
}

fn validate_subband_grid(
    ll_dims: (usize, usize),
    hl_dims: (usize, usize),
    lh_dims: (usize, usize),
    hh_dims: (usize, usize),
) -> Result<(), Error> {
    // §F.3.3 sample-grid lattice requires:
    //   LL.w == LH.w, HL.w == HH.w
    //   LL.h == HL.h, LH.h == HH.h
    if ll_dims.0 != lh_dims.0
        || hl_dims.0 != hh_dims.0
        || ll_dims.1 != hl_dims.1
        || lh_dims.1 != hh_dims.1
    {
        return Err(Error::InvalidMarkerLength);
    }
    Ok(())
}

/// Output of [`interleave_2d_i32`] / [`interleave_2d_f64`] — the
/// pre-filtering interleaved 2D array described by §F.3.3.
#[derive(Debug, Clone, PartialEq)]
pub struct Interleaved2D<T> {
    /// Row-major storage of the `width * height` interleaved
    /// coefficient grid.
    pub data: Vec<T>,
    /// Horizontal extent (sum of LL.w and HL.w per §F.3.3).
    pub width: usize,
    /// Vertical extent (sum of LL.h and LH.h per §F.3.3).
    pub height: usize,
}

// =====================================================================
// §F.3.4 + §F.3.5 — HOR_SR / VER_SR.
// =====================================================================

/// §F.3.4 — apply the 1-D inverse sub-band reconstruction to every
/// row of `a` (in-place), 5-3 reversible.
///
/// The signal index range for each row is `i0 .. i0 + width`. The
/// `i0` argument is the §F.3.6 origin of the row (i.e. the
/// absolute coefficient index of the row's first sample on the
/// next-coarser LL band's coordinate system). It controls the
/// even / odd parity of the leftmost sample.
pub fn hor_sr_5x3(a: &mut Interleaved2D<i32>, i0: i32) -> Result<(), Error> {
    hor_lift(a, i0, 1, synthesize_line_5x3)
}

/// §F.3.5 — apply the 1-D inverse sub-band reconstruction to every
/// column of `a` (in-place), 5-3 reversible. `j0` plays the same
/// role for column origin that `i0` plays for rows in
/// [`hor_sr_5x3`].
pub fn ver_sr_5x3(a: &mut Interleaved2D<i32>, j0: i32) -> Result<(), Error> {
    ver_lift(a, j0, 1, synthesize_rows_5x3)
}

/// §F.3.4 — `f64` 9-7 irreversible row-wise inverse filter.
pub fn hor_sr_9x7(a: &mut Interleaved2D<f64>, i0: i32) -> Result<(), Error> {
    hor_lift(a, i0, 1, synthesize_line_9x7)
}

/// §F.3.5 — `f64` 9-7 irreversible column-wise inverse filter.
pub fn ver_sr_9x7(a: &mut Interleaved2D<f64>, j0: i32) -> Result<(), Error> {
    ver_lift(a, j0, 1, synthesize_rows_9x7)
}

// =====================================================================
// §F.3.2 — The 2D_SR procedure (single level).
// =====================================================================

/// §F.3.2 — apply one level of 2D sub-band reconstruction:
/// `2D_INTERLEAVE` then `HOR_SR` then `VER_SR`.
///
/// All sub-bands are 5-3 reversible (integer lifting).
///
/// `(i0, j0)` is the §B.5 origin of the output `(lev - 1) LL` band
/// — i.e. the per-resolution-level coordinate of the top-left
/// reconstructed coefficient. It propagates the parity of the
/// leftmost / topmost sample into the §F.3.6 length-one and
/// extension-parity rules.
#[allow(clippy::too_many_arguments)]
pub fn sr_2d_5x3(
    ll: &[i32],
    ll_dims: (usize, usize),
    hl: &[i32],
    hl_dims: (usize, usize),
    lh: &[i32],
    lh_dims: (usize, usize),
    hh: &[i32],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<i32>, Error> {
    sr_2d_5x3_threaded(
        ll, ll_dims, hl, hl_dims, lh, lh_dims, hh, hh_dims, i0, j0, 1,
    )
}

/// §F.3.2 — `f64` 9-7 variant of [`sr_2d_5x3`].
#[allow(clippy::too_many_arguments)]
pub fn sr_2d_9x7(
    ll: &[f64],
    ll_dims: (usize, usize),
    hl: &[f64],
    hl_dims: (usize, usize),
    lh: &[f64],
    lh_dims: (usize, usize),
    hh: &[f64],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<f64>, Error> {
    sr_2d_9x7_threaded(
        ll, ll_dims, hl, hl_dims, lh, lh_dims, hh, hh_dims, i0, j0, 1,
    )
}

// =====================================================================
// §F.4 — The forward (analysis) DWT.
// =====================================================================
//
// The §F.4 forward transform is the exact algebraic inverse of the §F.3
// synthesis above: it takes image samples and produces the interleaved
// sub-band coefficients that the §F.3 1D_SR / 2D_SR path reconstructs.
// Each forward 1-D filter reverses its synthesis sibling's lifting steps
// (reversed order, each step's sign / scale inverted). The symmetric
// signal extension (PSEO, Equation F-4) is identical on both sides, so
// the two are exact inverses in the interior (bit-exact for the integer
// 5-3 kernel; to floating-point round-off for the 9-7 kernel). The
// implementation materialises a PSEO-reflected working buffer wide enough
// that every in-range output sees only correct reflected inputs, applies
// the reversed lifting in place, then copies the in-range results out.

/// §F.4 length-one short-circuit, 5-3 reversible (forward direction).
///
/// The inverse of [`length_one_5x3`]: a lone even-origin sample passes
/// through, a lone odd-origin sample doubles (so the synthesis `Y / 2`
/// recovers it).
fn length_one_fwd_5x3(x_i0: i32, i0: i32) -> i32 {
    if i0.rem_euclid(2) == 0 {
        x_i0
    } else {
        2 * x_i0
    }
}

/// §F.4 forward 1-D 5-3 reversible analysis filter.
///
/// Takes the samples `x[i0..il]` and writes the interleaved sub-band
/// coefficients `y[i0..il]` (even absolute index → low-pass, odd → high-
/// pass), the exact integer inverse of [`idwt_1d_5x3`].
///
/// # Errors
///
/// Returns [`Error::InvalidMarkerLength`] on a length mismatch or an
/// empty / inverted range.
pub fn fdwt_1d_5x3(x: &[i32], y: &mut [i32], i0: i32, il: i32) -> Result<(), Error> {
    let (i0, il, len) = signal_span(i0, il)?;
    if x.len() != len || y.len() != len {
        return Err(Error::InvalidMarkerLength);
    }
    if len == 1 {
        y[0] = length_one_fwd_5x3(x[0], i0);
        return Ok(());
    }
    let margin: i32 = 4;
    let ext_len = (len as i32 + 2 * margin) as usize;
    let mut buf = vec![0_i32; ext_len];
    for (j, slot) in buf.iter_mut().enumerate() {
        let i = j as i32 + i0 - margin;
        *slot = x[(pseo(i, i0, il) - i0) as usize];
    }
    let slot = |i: i32| -> usize { (i - i0 + margin) as usize };
    // High-pass (odd absolute index): the inverse of Equation F-6.
    //   Y(2n+1) = X(2n+1) - ⌊ (X(2n) + X(2n+2)) / 2 ⌋
    for i in (i0 - margin + 1)..=(il + margin - 2) {
        if i.rem_euclid(2) == 1 {
            buf[slot(i)] -= div_floor(buf[slot(i - 1)] + buf[slot(i + 1)], 2);
        }
    }
    // Low-pass (even absolute index): the inverse of Equation F-5.
    //   Y(2n) = X(2n) + ⌊ (Y(2n-1) + Y(2n+1) + 2) / 4 ⌋
    for i in (i0 - margin + 2)..=(il + margin - 3) {
        if i.rem_euclid(2) == 0 {
            buf[slot(i)] += div_floor(buf[slot(i - 1)] + buf[slot(i + 1)] + 2, 4);
        }
    }
    for (k, out) in y.iter_mut().enumerate() {
        *out = buf[slot(i0 + k as i32)];
    }
    Ok(())
}

/// §F.4 length-one short-circuit, 9-7 irreversible (forward direction).
fn length_one_fwd_9x7(x_i0: f64, i0: i32) -> f64 {
    if i0.rem_euclid(2) == 0 {
        x_i0
    } else {
        2.0 * x_i0
    }
}

/// §F.4 forward 1-D 9-7 irreversible analysis filter (real-valued).
///
/// Takes the samples `x[i0..il]` and writes the interleaved sub-band
/// coefficients `y[i0..il]`, the inverse (to floating-point round-off) of
/// [`idwt_1d_9x7`]: the four §F.3.8.2 lifting steps are undone in reverse
/// order (α, β, γ, δ signs flipped) and the K / 1/K scaling inverted.
///
/// # Errors
///
/// Returns [`Error::InvalidMarkerLength`] on a length mismatch or an
/// empty / inverted range.
pub fn fdwt_1d_9x7(x: &[f64], y: &mut [f64], i0: i32, il: i32) -> Result<(), Error> {
    let (i0, il, len) = signal_span(i0, il)?;
    if x.len() != len || y.len() != len {
        return Err(Error::InvalidMarkerLength);
    }
    if len == 1 {
        y[0] = length_one_fwd_9x7(x[0], i0);
        return Ok(());
    }
    let margin: i32 = 8;
    let ext_len = (len as i32 + 2 * margin) as usize;
    let mut buf = vec![0.0_f64; ext_len];
    for (j, slot) in buf.iter_mut().enumerate() {
        let i = j as i32 + i0 - margin;
        *slot = x[(pseo(i, i0, il) - i0) as usize];
    }
    let slot = |i: i32| -> usize { (i - i0 + margin) as usize };
    // Reverse of STEP6 (odd -= α·(even nb)) → odd += α·(even nb).
    for i in (i0 - margin + 1)..=(il + margin - 2) {
        if i.rem_euclid(2) == 1 {
            buf[slot(i)] += ALPHA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
        }
    }
    // Reverse of STEP5 (even -= β·(odd nb)) → even += β·(odd nb).
    for i in (i0 - margin + 2)..=(il + margin - 3) {
        if i.rem_euclid(2) == 0 {
            buf[slot(i)] += BETA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
        }
    }
    // Reverse of STEP4 (odd -= γ·(even nb)) → odd += γ·(even nb).
    for i in (i0 - margin + 3)..=(il + margin - 4) {
        if i.rem_euclid(2) == 1 {
            buf[slot(i)] += GAMMA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
        }
    }
    // Reverse of STEP3 (even -= δ·(odd nb)) → even += δ·(odd nb).
    for i in (i0 - margin + 4)..=(il + margin - 5) {
        if i.rem_euclid(2) == 0 {
            buf[slot(i)] += DELTA_9X7 * (buf[slot(i - 1)] + buf[slot(i + 1)]);
        }
    }
    // Reverse of STEP2 (odd ·= 1/K) → odd ·= K, and STEP1 (even ·= K) →
    // even ·= 1/K. Pointwise, so applied over the in-range outputs only.
    for k in 0..len {
        let i = i0 + k as i32;
        if i.rem_euclid(2) == 1 {
            y[k] = K_9X7 * buf[slot(i)];
        } else {
            y[k] = buf[slot(i)] / K_9X7;
        }
    }
    Ok(())
}

/// §F.4 forward row filter (5-3): analyse every row of `a` in place.
pub fn hor_sd_5x3(a: &mut Interleaved2D<i32>, i0: i32) -> Result<(), Error> {
    reject_empty_analysis(a.width, a.height, i0)?;
    hor_lift(a, i0, 1, analyse_line_5x3)
}

/// §F.4 forward column filter (5-3): analyse every column of `a` in place.
pub fn ver_sd_5x3(a: &mut Interleaved2D<i32>, j0: i32) -> Result<(), Error> {
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(a, j0, 1, analyse_rows_5x3)
}

/// §F.4 forward row filter (9-7): analyse every row of `a` in place.
pub fn hor_sd_9x7(a: &mut Interleaved2D<f64>, i0: i32) -> Result<(), Error> {
    reject_empty_analysis(a.width, a.height, i0)?;
    hor_lift(a, i0, 1, analyse_line_9x7)
}

/// §F.4 forward column filter (9-7): analyse every column of `a` in place.
pub fn ver_sd_9x7(a: &mut Interleaved2D<f64>, j0: i32) -> Result<(), Error> {
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(a, j0, 1, analyse_rows_9x7)
}

/// §F.4 — one level of 2-D forward analysis (5-3), the inverse of
/// [`sr_2d_5x3`]. Consumes the `width * height` sample grid and returns
/// the interleaved sub-band lattice (`(2u, 2v)` low-low, `(2u+1, 2v)`
/// high-low, etc.). Apply [`hor_sr_5x3`] + [`ver_sr_5x3`] to the result
/// to reconstruct the samples.
pub fn sd_2d_5x3(
    samples: Vec<i32>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<i32>, Error> {
    sd_2d_5x3_threaded(samples, width, height, i0, j0, 1)
}

/// §F.4 — `f64` 9-7 variant of [`sd_2d_5x3`], the inverse of
/// [`sr_2d_9x7`].
pub fn sd_2d_9x7(
    samples: Vec<f64>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
) -> Result<Interleaved2D<f64>, Error> {
    sd_2d_9x7_threaded(samples, width, height, i0, j0, 1)
}

/// [`sr_2d_5x3`] with the row and column filters fanned out over up to
/// `threads` workers (identical output at every budget).
#[allow(clippy::too_many_arguments)]
pub(crate) fn sr_2d_5x3_threaded(
    ll: &[i32],
    ll_dims: (usize, usize),
    hl: &[i32],
    hl_dims: (usize, usize),
    lh: &[i32],
    lh_dims: (usize, usize),
    hh: &[i32],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<Interleaved2D<i32>, Error> {
    let (mut a, filtered) = interleave_2d_rows(
        ll,
        ll_dims,
        hl,
        hl_dims,
        lh,
        lh_dims,
        hh,
        hh_dims,
        i0,
        j0,
        threads,
        Some(synthesize_bands_5x3),
    )?;
    if filtered {
        // The row filter's own validation of the lattice.
        if a.width != 0 && a.height != 0 {
            lattice_span(i0, a.width)?;
        }
    } else {
        hor_lift(&mut a, i0, threads, synthesize_line_5x3)?;
    }
    ver_lift(&mut a, j0, threads, synthesize_rows_5x3)?;
    Ok(a)
}

/// [`sr_2d_9x7`] with the row and column filters fanned out over up to
/// `threads` workers (identical output at every budget).
#[allow(clippy::too_many_arguments)]
pub(crate) fn sr_2d_9x7_threaded(
    ll: &[f64],
    ll_dims: (usize, usize),
    hl: &[f64],
    hl_dims: (usize, usize),
    lh: &[f64],
    lh_dims: (usize, usize),
    hh: &[f64],
    hh_dims: (usize, usize),
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<Interleaved2D<f64>, Error> {
    let (mut a, filtered) = interleave_2d_rows(
        ll,
        ll_dims,
        hl,
        hl_dims,
        lh,
        lh_dims,
        hh,
        hh_dims,
        i0,
        j0,
        threads,
        Some(synthesize_bands_9x7),
    )?;
    if filtered {
        // The row filter's own validation of the lattice.
        if a.width != 0 && a.height != 0 {
            lattice_span(i0, a.width)?;
        }
    } else {
        hor_lift(&mut a, i0, threads, synthesize_line_9x7)?;
    }
    ver_lift(&mut a, j0, threads, synthesize_rows_9x7)?;
    Ok(a)
}

/// [`sd_2d_5x3`] under a worker budget (identical output at every
/// budget).
pub(crate) fn sd_2d_5x3_threaded(
    samples: Vec<i32>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<Interleaved2D<i32>, Error> {
    if samples.len() != width * height {
        return Err(Error::InvalidMarkerLength);
    }
    let mut a = Interleaved2D {
        data: samples,
        width,
        height,
    };
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(&mut a, j0, threads, analyse_rows_5x3)?;
    reject_empty_analysis(a.width, a.height, i0)?;
    hor_lift(&mut a, i0, threads, analyse_line_5x3)?;
    Ok(a)
}

/// One level of analysis output with every row held as its two bands:
/// the first `lows` samples of a row are its low-pass samples, the
/// rest its high-pass ones, both in band-column order. Rows are still
/// in lattice order (low- and high-pass rows alternate from the parity
/// of the vertical origin). What an encoder needs to cut the four
/// sub-bands out row by row.
pub(crate) struct BandRows<T> {
    pub(crate) data: Vec<T>,
    pub(crate) width: usize,
    pub(crate) lows: usize,
}

/// [`sd_2d_5x3_threaded`], leaving each row as its two bands.
pub(crate) fn sd_2d_5x3_band_rows(
    samples: Vec<i32>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<BandRows<i32>, Error> {
    if samples.len() != width * height {
        return Err(Error::InvalidMarkerLength);
    }
    let mut a = Interleaved2D {
        data: samples,
        width,
        height,
    };
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(&mut a, j0, threads, analyse_rows_5x3)?;
    reject_empty_analysis(a.width, a.height, i0)?;
    let lows = hor_lift_rows(&mut a, i0, threads, analyse_line_5x3, false)?;
    Ok(BandRows {
        data: a.data,
        width,
        lows,
    })
}

/// [`sd_2d_9x7_threaded`], leaving each row as its two bands.
pub(crate) fn sd_2d_9x7_band_rows(
    samples: Vec<f64>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<BandRows<f64>, Error> {
    if samples.len() != width * height {
        return Err(Error::InvalidMarkerLength);
    }
    let mut a = Interleaved2D {
        data: samples,
        width,
        height,
    };
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(&mut a, j0, threads, analyse_rows_9x7)?;
    reject_empty_analysis(a.width, a.height, i0)?;
    let lows = hor_lift_rows(&mut a, i0, threads, analyse_line_9x7, false)?;
    Ok(BandRows {
        data: a.data,
        width,
        lows,
    })
}

/// [`sd_2d_9x7`] under a worker budget (identical output at every
/// budget).
pub(crate) fn sd_2d_9x7_threaded(
    samples: Vec<f64>,
    width: usize,
    height: usize,
    i0: i32,
    j0: i32,
    threads: usize,
) -> Result<Interleaved2D<f64>, Error> {
    if samples.len() != width * height {
        return Err(Error::InvalidMarkerLength);
    }
    let mut a = Interleaved2D {
        data: samples,
        width,
        height,
    };
    reject_empty_analysis(a.height, a.width, j0)?;
    ver_lift(&mut a, j0, threads, analyse_rows_9x7)?;
    reject_empty_analysis(a.width, a.height, i0)?;
    hor_lift(&mut a, i0, threads, analyse_line_9x7)?;
    Ok(a)
}

// =====================================================================
// In-place lifting over a whole lattice.
// =====================================================================
//
// The 1-D procedures above extend the signal periodically-symmetrically
// (Equation F-4) and lift the extended copy. Every lifting step reads
// only the two immediate neighbours of the sample it updates, and the
// extension is a mirror image about the first and the last sample, so
// each step maps a mirror-symmetric signal to a mirror-symmetric one:
// an out-of-range neighbour always holds the value of its in-range
// mirror — index `-1` reads index `1`, index `len` reads `len − 2`.
// Lifting the signal in place with those two reflections therefore
// performs, sample for sample, the same arithmetic as the extended
// procedure (the two neighbours of a boundary sample are then one and
// the same value, so their sum is unchanged), without materialising
// the extension.
//
// A row filter applies that to each row. A column filter applies each
// step to whole rows at a time — `row[r] ← step(row[r], row[r−1],
// row[r+1])` across all columns — inside vertical strips narrow enough
// that a strip stays cache-resident for all of the steps.

/// Columns per vertical strip of the column filters.
const STRIP_COLUMNS: usize = 256;
/// Samples a worker must have to itself before the filters fan out:
/// below it, spawning costs more than the filtering it would share.
const SAMPLES_PER_WORKER: usize = 1 << 15;

/// The worker budget for a lattice of `samples` samples: the caller's
/// `threads`, capped so that every worker gets a worthwhile share (a
/// small lattice is filtered on the calling thread).
#[inline]
fn lattice_budget(threads: usize, samples: usize) -> usize {
    threads
        .min(samples / crate::parallel::worker_share(SAMPLES_PER_WORKER))
        .max(1)
}

/// One lifting step on a line held as its two bands: every sample of
/// `target` becomes `step(current, before, after)`, its two neighbours
/// on the line being samples of `other`, reflected at both ends.
///
/// `leads` says which band owns the first sample of the line: when
/// `target` does, sample `n` of it lies between samples `n − 1` and `n`
/// of `other`; otherwise between samples `n` and `n + 1`. The line has
/// at least two samples, so neither band is empty, and the band that
/// leads has as many samples as the other or one more.
///
/// With the bands apart the neighbours of consecutive samples are
/// consecutive too: the body of the loop is three contiguous streams.
#[inline(always)]
fn lift_split<T: Copy>(target: &mut [T], other: &[T], leads: bool, step: impl Fn(T, T, T) -> T) {
    let (count, others) = (target.len(), other.len());
    if leads {
        // The first sample has no neighbour before it; the last one
        // none after it when the line ends on this band.
        target[0] = step(target[0], other[0], other[0]);
        let inner = count.min(others);
        for ((c, &a), &b) in target[1..inner]
            .iter_mut()
            .zip(&other[..inner - 1])
            .zip(&other[1..inner])
        {
            *c = step(*c, a, b);
        }
        if count > others {
            target[others] = step(target[others], other[others - 1], other[others - 1]);
        }
    } else {
        // The last sample has no neighbour after it when the line ends
        // on this band.
        let inner = count.min(others - 1);
        for ((c, &a), &b) in target[..inner]
            .iter_mut()
            .zip(&other[..inner])
            .zip(&other[1..=inner])
        {
            *c = step(*c, a, b);
        }
        if count == others {
            target[count - 1] = step(target[count - 1], other[count - 1], other[count - 1]);
        }
    }
}

/// [`lift_split`] reading the band it updates from `source` and writing
/// it to `target` (same length): the first step of a filter can then
/// take a band where it lies instead of from a working copy.
#[inline(always)]
fn lift_split_from<T: Copy>(
    target: &mut [T],
    source: &[T],
    other: &[T],
    leads: bool,
    step: impl Fn(T, T, T) -> T,
) {
    let (count, others) = (target.len(), other.len());
    if leads {
        target[0] = step(source[0], other[0], other[0]);
        let inner = count.min(others);
        for (((c, &s), &a), &b) in target[1..inner]
            .iter_mut()
            .zip(&source[1..inner])
            .zip(&other[..inner - 1])
            .zip(&other[1..inner])
        {
            *c = step(s, a, b);
        }
        if count > others {
            target[others] = step(source[others], other[others - 1], other[others - 1]);
        }
    } else {
        let inner = count.min(others - 1);
        for (((c, &s), &a), &b) in target[..inner]
            .iter_mut()
            .zip(&source[..inner])
            .zip(&other[..inner])
            .zip(&other[1..=inner])
        {
            *c = step(s, a, b);
        }
        if count == others {
            target[count - 1] = step(source[count - 1], other[count - 1], other[count - 1]);
        }
    }
}

/// Split `line` into its two bands: the samples at even offsets into
/// `first`, those at odd offsets into `second`.
#[inline(always)]
fn split_line<T: Copy>(line: &[T], first: &mut [T], second: &mut [T]) {
    let (pairs, rest) = line.as_chunks::<2>();
    if let [last] = rest {
        first[pairs.len()] = *last;
    }
    for ((pair, f), s) in pairs.iter().zip(first.iter_mut()).zip(second.iter_mut()) {
        *f = pair[0];
        *s = pair[1];
    }
}

/// The inverse of [`split_line`].
#[inline(always)]
fn merge_line<T: Copy>(line: &mut [T], first: &[T], second: &[T]) {
    let (pairs, rest) = line.as_chunks_mut::<2>();
    if let [last] = rest {
        *last = first[pairs.len()];
    }
    for ((pair, &f), &s) in pairs.iter_mut().zip(first).zip(second) {
        *pair = [f, s];
    }
}

/// Number of low-pass samples on a line of `len` samples whose first
/// sample has parity `p`.
#[inline(always)]
fn low_count(len: usize, p: usize) -> usize {
    (len + 1 - p) / 2
}

/// One lifting step on one row of a strip: `step(current, above,
/// below)` column by column, reflecting at the first and the last row.
/// A row index outside the strip is ignored. `rows.len() ≥ 2`.
///
/// The column filters call this in a rolling order: when the scan
/// reaches a row, that row takes the first step, the row above it the
/// second, and so on — each step finds its two neighbours exactly as a
/// whole pass of the step before over the strip would have left them,
/// so the arithmetic is that of the pass-by-pass procedure sample for
/// sample, while every row is finished within a few rows of being
/// first read.
#[inline(always)]
fn lift_row<T: Copy>(rows: &mut [&mut [T]], r: isize, step: impl Fn(T, T, T) -> T) {
    let count = rows.len();
    let Ok(r) = usize::try_from(r) else {
        return;
    };
    if r >= count {
        return;
    }
    let (head, rest) = rows.split_at_mut(r);
    let Some((current, tail)) = rest.split_first_mut() else {
        return;
    };
    let above: &[T] = if r > 0 { &*head[r - 1] } else { &*tail[0] };
    let below: &[T] = if r + 1 < count {
        &*tail[0]
    } else {
        &*head[r - 1]
    };
    for ((c, &a), &b) in current.iter_mut().zip(above).zip(below) {
        *c = step(*c, a, b);
    }
}

/// Apply `map` to every sample of row `r` of a strip; a row index
/// outside the strip is ignored.
#[inline(always)]
fn map_row<T: Copy>(rows: &mut [&mut [T]], r: isize, map: impl Fn(T) -> T) {
    if let Some(row) = usize::try_from(r).ok().and_then(|r| rows.get_mut(r)) {
        for c in row.iter_mut() {
            *c = map(*c);
        }
    }
}

// The lifting steps, written once for both orientations. `p` is the
// parity of the absolute index of the first sample: even-indexed
// (low-pass) samples sit at relative offsets `p, p + 2, …`, odd-indexed
// (high-pass) ones at `1 − p, 3 − p, …`.
//
// The row filters take a line as its two bands (`low`, `high`): that is
// how the sub-bands arrive for synthesis and how they leave after
// analysis, and each step is then a loop over contiguous samples. The
// column filters take whole rows, which are contiguous as they are.

/// Equation F-5: `X(2n) = Y(2n) − ⌊(Y(2n−1) + Y(2n+1) + 2) / 4⌋`.
#[inline(always)]
fn even_synthesis_5x3(c: i32, a: i32, b: i32) -> i32 {
    c.wrapping_sub(a.wrapping_add(b).wrapping_add(2) >> 2)
}

/// Equation F-6: `X(2n+1) = Y(2n+1) + ⌊(X(2n) + X(2n+2)) / 2⌋`.
#[inline(always)]
fn odd_synthesis_5x3(c: i32, a: i32, b: i32) -> i32 {
    c.wrapping_add(a.wrapping_add(b) >> 1)
}

/// The inverse of Equation F-6: `Y(2n+1) = X(2n+1) − ⌊(X(2n) + X(2n+2)) / 2⌋`.
#[inline(always)]
fn odd_analysis_5x3(c: i32, a: i32, b: i32) -> i32 {
    c.wrapping_sub(a.wrapping_add(b) >> 1)
}

/// The inverse of Equation F-5: `Y(2n) = X(2n) + ⌊(Y(2n−1) + Y(2n+1) + 2) / 4⌋`.
#[inline(always)]
fn even_analysis_5x3(c: i32, a: i32, b: i32) -> i32 {
    c.wrapping_add(a.wrapping_add(b).wrapping_add(2) >> 2)
}

fn synthesize_line_5x3(low: &mut [i32], high: &mut [i32], p: usize) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_5x3(low[0], p as i32),
        (0, 1) => high[0] = length_one_5x3(high[0], p as i32),
        _ => {
            lift_split(low, high, p == 0, even_synthesis_5x3);
            lift_split(high, low, p == 1, odd_synthesis_5x3);
        }
    }
}

/// [`synthesize_line_5x3`] from the band rows `low_in` / `high_in` into
/// `low` / `high` (same lengths).
fn synthesize_bands_5x3(
    low_in: &[i32],
    high_in: &[i32],
    low: &mut [i32],
    high: &mut [i32],
    p: usize,
) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_5x3(low_in[0], p as i32),
        (0, 1) => high[0] = length_one_5x3(high_in[0], p as i32),
        _ => {
            lift_split_from(low, low_in, high_in, p == 0, even_synthesis_5x3);
            lift_split_from(high, high_in, low, p == 1, odd_synthesis_5x3);
        }
    }
}

fn synthesize_rows_5x3(rows: &mut [&mut [i32]], p: usize) {
    if let [only] = rows {
        for c in only.iter_mut() {
            *c = length_one_5x3(*c, p as i32);
        }
        return;
    }
    // `front` runs over the low-pass rows, and one step past the end.
    let end = rows.len() as isize;
    let mut front = p as isize;
    while front <= end {
        lift_row(rows, front, even_synthesis_5x3);
        lift_row(rows, front - 1, odd_synthesis_5x3);
        front += 2;
    }
}

fn analyse_line_5x3(low: &mut [i32], high: &mut [i32], p: usize) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_fwd_5x3(low[0], p as i32),
        (0, 1) => high[0] = length_one_fwd_5x3(high[0], p as i32),
        _ => {
            lift_split(high, low, p == 1, odd_analysis_5x3);
            lift_split(low, high, p == 0, even_analysis_5x3);
        }
    }
}

fn analyse_rows_5x3(rows: &mut [&mut [i32]], p: usize) {
    if let [only] = rows {
        for c in only.iter_mut() {
            *c = length_one_fwd_5x3(*c, p as i32);
        }
        return;
    }
    // `front` runs over the high-pass rows, and one step past the end.
    let end = rows.len() as isize;
    let mut front = 1 - p as isize;
    while front <= end {
        lift_row(rows, front, odd_analysis_5x3);
        lift_row(rows, front - 1, even_analysis_5x3);
        front += 2;
    }
}

// §F.3.8.2 steps 1–6 (synthesis) and their reversal (analysis). Each
// closure spells the arithmetic exactly as the 1-D procedures do, so
// the floating-point results are the same bit for bit.

fn synthesize_line_9x7(low: &mut [f64], high: &mut [f64], p: usize) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_9x7(low[0], p as i32),
        (0, 1) => high[0] = length_one_9x7(high[0], p as i32),
        _ => {
            for c in low.iter_mut() {
                *c *= K_9X7;
            }
            for c in high.iter_mut() {
                *c *= 1.0 / K_9X7;
            }
            lift_split(low, high, p == 0, |c, a, b| c + -DELTA_9X7 * (a + b));
            lift_split(high, low, p == 1, |c, a, b| c + -GAMMA_9X7 * (a + b));
            lift_split(low, high, p == 0, |c, a, b| c + -BETA_9X7 * (a + b));
            lift_split(high, low, p == 1, |c, a, b| c + -ALPHA_9X7 * (a + b));
        }
    }
}

/// [`synthesize_line_9x7`] from the band rows `low_in` / `high_in` into
/// `low` / `high` (same lengths).
fn synthesize_bands_9x7(
    low_in: &[f64],
    high_in: &[f64],
    low: &mut [f64],
    high: &mut [f64],
    p: usize,
) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_9x7(low_in[0], p as i32),
        (0, 1) => high[0] = length_one_9x7(high_in[0], p as i32),
        _ => {
            for (c, &s) in low.iter_mut().zip(low_in) {
                *c = K_9X7 * s;
            }
            for (c, &s) in high.iter_mut().zip(high_in) {
                *c = (1.0 / K_9X7) * s;
            }
            lift_split(low, high, p == 0, |c, a, b| c + -DELTA_9X7 * (a + b));
            lift_split(high, low, p == 1, |c, a, b| c + -GAMMA_9X7 * (a + b));
            lift_split(low, high, p == 0, |c, a, b| c + -BETA_9X7 * (a + b));
            lift_split(high, low, p == 1, |c, a, b| c + -ALPHA_9X7 * (a + b));
        }
    }
}

fn synthesize_rows_9x7(rows: &mut [&mut [f64]], p: usize) {
    if let [only] = rows {
        for c in only.iter_mut() {
            *c = length_one_9x7(*c, p as i32);
        }
        return;
    }
    // `front` runs over the low-pass rows and on past the end until
    // the last row has taken its last step. A row is scaled (steps 1
    // and 2) as the scan first reaches it.
    let end = rows.len() as isize;
    let mut front = p as isize;
    map_row(rows, front - 1, |c| (1.0 / K_9X7) * c);
    while front - 3 < end {
        map_row(rows, front, |c| K_9X7 * c);
        map_row(rows, front + 1, |c| (1.0 / K_9X7) * c);
        lift_row(rows, front, |c, a, b| c + -DELTA_9X7 * (a + b));
        lift_row(rows, front - 1, |c, a, b| c + -GAMMA_9X7 * (a + b));
        lift_row(rows, front - 2, |c, a, b| c + -BETA_9X7 * (a + b));
        lift_row(rows, front - 3, |c, a, b| c + -ALPHA_9X7 * (a + b));
        front += 2;
    }
}

fn analyse_line_9x7(low: &mut [f64], high: &mut [f64], p: usize) {
    match (low.len(), high.len()) {
        (0, 0) => {}
        (1, 0) => low[0] = length_one_fwd_9x7(low[0], p as i32),
        (0, 1) => high[0] = length_one_fwd_9x7(high[0], p as i32),
        _ => {
            lift_split(high, low, p == 1, |c, a, b| c + ALPHA_9X7 * (a + b));
            lift_split(low, high, p == 0, |c, a, b| c + BETA_9X7 * (a + b));
            lift_split(high, low, p == 1, |c, a, b| c + GAMMA_9X7 * (a + b));
            lift_split(low, high, p == 0, |c, a, b| c + DELTA_9X7 * (a + b));
            for c in high.iter_mut() {
                *c *= K_9X7;
            }
            for c in low.iter_mut() {
                *c /= K_9X7;
            }
        }
    }
}

fn analyse_rows_9x7(rows: &mut [&mut [f64]], p: usize) {
    if let [only] = rows {
        for c in only.iter_mut() {
            *c = length_one_fwd_9x7(*c, p as i32);
        }
        return;
    }
    // `front` runs over the high-pass rows and on past the end. A row
    // is scaled once nothing reads it any more: a low-pass row after
    // its own last step, a high-pass row after the last step of the
    // row below it.
    let end = rows.len() as isize;
    let mut front = 1 - p as isize;
    while front - 4 < end {
        lift_row(rows, front, |c, a, b| c + ALPHA_9X7 * (a + b));
        lift_row(rows, front - 1, |c, a, b| c + BETA_9X7 * (a + b));
        lift_row(rows, front - 2, |c, a, b| c + GAMMA_9X7 * (a + b));
        lift_row(rows, front - 3, |c, a, b| c + DELTA_9X7 * (a + b));
        map_row(rows, front - 3, |c| c / K_9X7);
        map_row(rows, front - 4, |c| K_9X7 * c);
        front += 2;
    }
}

/// The analysis filters have no empty signal to work on: a lattice
/// with samples across but none along the filtered axis is an error
/// (after the same span validation a non-empty axis gets).
fn reject_empty_analysis(along: usize, across: usize, origin: i32) -> Result<(), Error> {
    if along == 0 && across > 0 {
        lattice_span(origin, along)?;
        return Err(Error::InvalidMarkerLength);
    }
    Ok(())
}

/// Filter every row of `a` in place with `line(low, high, parity)`,
/// rows shared out over up to `threads` workers. A row is taken apart
/// into its two bands, filtered, and put back.
fn hor_lift<T: Copy + Default + Send>(
    a: &mut Interleaved2D<T>,
    i0: i32,
    threads: usize,
    line: fn(&mut [T], &mut [T], usize),
) -> Result<(), Error> {
    hor_lift_rows(a, i0, threads, line, true).map(|_| ())
}

/// [`hor_lift`]; with `weave` unset each filtered row is left as its
/// two bands — the low-pass samples, then the high-pass ones — instead
/// of being put back on the lattice. Returns the number of low-pass
/// samples per row.
fn hor_lift_rows<T: Copy + Default + Send>(
    a: &mut Interleaved2D<T>,
    i0: i32,
    threads: usize,
    line: fn(&mut [T], &mut [T], usize),
    weave: bool,
) -> Result<usize, Error> {
    // §B.5 degenerate lattice (a deeper level of a tiny tile can be
    // empty on one axis): nothing to filter.
    if a.width == 0 || a.height == 0 {
        return Ok(0);
    }
    let (i0, _) = lattice_span(i0, a.width)?;
    let parity = i0 as usize;
    let width = a.width;
    let lows = low_count(width, parity);
    let budget = lattice_budget(threads, a.data.len());
    crate::parallel::for_each_run(budget, &mut a.data, width, |_, rows| {
        let mut bands = vec![T::default(); width];
        let (low, high) = bands.split_at_mut(lows);
        for row in rows.chunks_mut(width) {
            if parity == 0 {
                split_line(row, low, high);
            } else {
                split_line(row, high, low);
            }
            line(low, high, parity);
            if !weave {
                row[..lows].copy_from_slice(low);
                row[lows..].copy_from_slice(high);
            } else if parity == 0 {
                merge_line(row, low, high);
            } else {
                merge_line(row, high, low);
            }
        }
    });
    Ok(lows)
}

/// Filter every column of `a` in place with `rows(strip, parity)`,
/// applied to vertical strips of at most [`STRIP_COLUMNS`] columns that
/// are shared out over up to `threads` workers.
fn ver_lift<T: Send>(
    a: &mut Interleaved2D<T>,
    j0: i32,
    threads: usize,
    rows: fn(&mut [&mut [T]], usize),
) -> Result<(), Error> {
    if a.width == 0 || a.height == 0 {
        return Ok(());
    }
    let (j0, _) = lattice_span(j0, a.height)?;
    let parity = j0 as usize;
    let (width, height) = (a.width, a.height);
    let strip_count = width.div_ceil(STRIP_COLUMNS);
    // Each strip is the list of its row segments, top to bottom.
    let mut strips: Vec<Vec<&mut [T]>> = (0..strip_count)
        .map(|_| Vec::with_capacity(height))
        .collect();
    for row in a.data.chunks_mut(width) {
        for (strip, segment) in strips.iter_mut().zip(row.chunks_mut(STRIP_COLUMNS)) {
            strip.push(segment);
        }
    }
    let budget = lattice_budget(threads, width * height);
    crate::parallel::for_each_run(budget, &mut strips, 1, |_, run| {
        for strip in run {
            rows(strip, parity);
        }
    });
    Ok(())
}

// =====================================================================
// Helpers.
// =====================================================================

/// Longest 1-D signal the filters accept. The §F.3.8 working buffers
/// extend a signal by a handful of samples on each side and are indexed
/// in `i32`, so the cap keeps every extended index far inside `i32`. It
/// is orders of magnitude beyond any tile-component that fits in memory.
const MAX_SIGNAL_LEN: i64 = 1 << 30;

/// Validate the signal range `[i0, il)` and translate it to the
/// parity-equivalent range starting at `i0 mod 2`.
///
/// Every §F.3.6 – §F.3.8 rule (and the §F.4 forward counterparts)
/// depends on the origin only through its parity: the length-one rule
/// tests `i0` even / odd, the Table F.2 / F.3 extensions are keyed on the
/// parities of `i0` and `il`, Equation F-4 folds relative to `i0`, and the
/// Equation F-5 – F-7 index ranges `⌊i0/2⌋ + c ≤ n < ⌈il/2⌉ + c` move with
/// the signal. An even translation therefore yields the same output
/// array, and working in the translated range keeps all index arithmetic
/// bounded for any origin — in particular resolution-level origins at or
/// above `2^31` (Table A.9 lets `XOsiz` / `YOsiz` reach `2^32 − 1`), whose
/// `i32` image is negative or close enough to `i32::MAX` for `i0 + len`
/// to overflow.
///
/// Returns `(i0', il', len)`.
///
/// # Errors
///
/// [`Error::InvalidMarkerLength`] for an empty / inverted range or one
/// longer than [`MAX_SIGNAL_LEN`].
fn signal_span(i0: i32, il: i32) -> Result<(i32, i32, usize), Error> {
    let len = i64::from(il) - i64::from(i0);
    if len <= 0 || len > MAX_SIGNAL_LEN {
        return Err(Error::InvalidMarkerLength);
    }
    let p = i0.rem_euclid(2);
    Ok((p, p + len as i32, len as usize))
}

/// [`signal_span`] for one row / column of a 2-D lattice: the
/// parity-reduced `(origin', end')` of a `len`-sample signal anchored at
/// `origin`.
fn lattice_span(origin: i32, len: usize) -> Result<(i32, i32), Error> {
    let len = i64::try_from(len).map_err(|_| Error::InvalidMarkerLength)?;
    if len > MAX_SIGNAL_LEN {
        return Err(Error::InvalidMarkerLength);
    }
    let p = origin.rem_euclid(2);
    Ok((p, p + len as i32))
}

/// The lattice parity of an unsigned reference-grid / resolution-level
/// origin, as the `i32` origin the 2-D filters take.
///
/// Only the parity reaches the filters (see `signal_span`), so this is
/// an exact stand-in for a `u32` origin of any magnitude.
#[inline]
pub fn origin_parity(origin: u32) -> i32 {
    (origin & 1) as i32
}

/// Floor-division for `i32` (round toward minus infinity).
///
/// Used wherever the §F prologue's "all divisions round toward
/// minus infinity" convention applies. `i32::div_euclid` is
/// floor-division for positive divisors, which is exactly what we
/// need (`div = 2` and `div = 4` are the only divisors in §F.3.8.1).
fn div_floor(n: i32, d: i32) -> i32 {
    debug_assert!(d > 0, "div_floor only handles positive divisors");
    n.div_euclid(d)
}

/// Inspector: which kernel a [`crate::WaveletTransform`] selects.
///
/// Mirrors the COD / COC `SPcod / SPcoc` "transformation" byte
/// (T.800 Table A.20). Returns `None` for reserved transform
/// values that the codestream is allowed to declare but that
/// this module cannot decode.
pub fn kernel_for(transform: crate::WaveletTransform) -> Option<KernelKind> {
    match transform {
        crate::WaveletTransform::Reversible5x3 => Some(KernelKind::Reversible5x3),
        crate::WaveletTransform::Irreversible9x7 => Some(KernelKind::Irreversible9x7),
        crate::WaveletTransform::Reserved(_) => None,
    }
}

/// Which lifting filter to invoke (selected by `SPcod / SPcoc`
/// "transformation" byte, T.800 Table A.20).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KernelKind {
    /// 5-3 reversible integer-in / integer-out lifting (§F.3.8.1).
    Reversible5x3,
    /// 9-7 irreversible real-valued lifting (§F.3.8.2).
    Irreversible9x7,
}

/// Round-trip helper: given a §F.3.3 `(SubBandOrientation, u, v)`
/// position, compute the corresponding `(2u + d_u, 2v + d_v)`
/// interleaved-array position.
///
/// Used by callers that want to round-trip an interleaved
/// coefficient back to its sub-band-of-origin without rebuilding
/// the four sub-band arrays.
pub fn interleave_position(orientation: SubBandOrientation, u: usize, v: usize) -> (usize, usize) {
    let du = match orientation {
        SubBandOrientation::LL | SubBandOrientation::LH => 0,
        SubBandOrientation::HL | SubBandOrientation::HH => 1,
    };
    let dv = match orientation {
        SubBandOrientation::LL | SubBandOrientation::HL => 0,
        SubBandOrientation::LH | SubBandOrientation::HH => 1,
    };
    (2 * u + du, 2 * v + dv)
}

#[cfg(test)]
mod tests {
    use super::*;

    // -------------------------------------------------------------
    // §F.3.7 PSEO — Equation F-4.
    // -------------------------------------------------------------

    #[test]
    fn pseo_in_range_returns_input() {
        let i0 = 0;
        let il = 8;
        for i in i0..il {
            assert_eq!(pseo(i, i0, il), i, "pseo({}, 0, 8)", i);
        }
    }

    #[test]
    fn pseo_reflects_about_i0() {
        // First-coefficient mirror: pseo(i0 - k) = pseo(i0 + k).
        let i0 = 3;
        let il = 11;
        for k in 1..=4 {
            assert_eq!(pseo(i0 - k, i0, il), pseo(i0 + k, i0, il));
        }
    }

    #[test]
    fn pseo_reflects_about_last_coefficient() {
        // Last-coefficient mirror: pseo(il - 1 + k) = pseo(il - 1 - k).
        let i0 = 3;
        let il = 11;
        for k in 1..=4 {
            assert_eq!(pseo(il - 1 + k, i0, il), pseo(il - 1 - k, i0, il));
        }
    }

    #[test]
    fn pseo_period_is_2_times_len_minus_1() {
        let i0 = 0;
        let il = 5; // period = 2 * 4 = 8.
        for i in -16..16 {
            assert_eq!(pseo(i + 8, i0, il), pseo(i, i0, il), "i={}", i);
        }
    }

    #[test]
    fn pseo_length_one_returns_i0() {
        // Degenerate single-coefficient branch.
        assert_eq!(pseo(0, 5, 6), 5);
        assert_eq!(pseo(100, 5, 6), 5);
        assert_eq!(pseo(-50, 5, 6), 5);
    }

    // -------------------------------------------------------------
    // §F.3.7 Tables F.2 / F.3 — extension amounts.
    // -------------------------------------------------------------

    #[test]
    fn extension_amounts_5x3_table_f2_f3() {
        // i0 even, il odd → (1, 1).
        assert_eq!(extension_amounts_5x3(0, 7), (1, 1));
        assert_eq!(extension_amounts_5x3(2, 9), (1, 1));
        // i0 odd, il even → (2, 2).
        assert_eq!(extension_amounts_5x3(1, 8), (2, 2));
        assert_eq!(extension_amounts_5x3(3, 10), (2, 2));
        // Mixed parities.
        assert_eq!(extension_amounts_5x3(0, 8), (1, 2));
        assert_eq!(extension_amounts_5x3(1, 7), (2, 1));
    }

    #[test]
    fn extension_amounts_9x7_table_f2_f3() {
        assert_eq!(extension_amounts_9x7(0, 7), (3, 3));
        assert_eq!(extension_amounts_9x7(1, 8), (4, 4));
        assert_eq!(extension_amounts_9x7(0, 8), (3, 4));
        assert_eq!(extension_amounts_9x7(1, 7), (4, 3));
    }

    // -------------------------------------------------------------
    // §F.3.8.1 — 1D_FILTR5-3R length-one.
    // -------------------------------------------------------------

    #[test]
    fn idwt_1d_5x3_length_one_even_origin_passes_through() {
        let y = [7_i32];
        let mut x = [0_i32];
        idwt_1d_5x3(&y, &mut x, 0, 1).unwrap();
        assert_eq!(x, [7]);
    }

    #[test]
    fn idwt_1d_5x3_length_one_odd_origin_halves() {
        let y = [8_i32];
        let mut x = [0_i32];
        idwt_1d_5x3(&y, &mut x, 1, 2).unwrap();
        assert_eq!(x, [4]);
        // Floor rounding for odd value.
        let y = [7_i32];
        let mut x = [0_i32];
        idwt_1d_5x3(&y, &mut x, 1, 2).unwrap();
        assert_eq!(x, [3]);
    }

    // -------------------------------------------------------------
    // §F.3.8.1 — 1D_FILTR5-3R full identity / spike tests.
    // -------------------------------------------------------------

    #[test]
    fn idwt_1d_5x3_zero_signal_returns_zero() {
        // The inverse of the all-zero coefficient signal is the all-
        // zero image signal — both lifting steps are linear in their
        // inputs.
        let y = vec![0_i32; 16];
        let mut x = vec![99_i32; 16];
        idwt_1d_5x3(&y, &mut x, 0, 16).unwrap();
        assert_eq!(x, vec![0; 16]);
    }

    #[test]
    fn idwt_1d_5x3_lossless_round_trip_constant() {
        // Apply forward 5-3 lifting to a constant signal, then
        // inverse 5-3 lifting; we should recover the constant.
        let n: i32 = 16;
        let x_in: Vec<i32> = (0..n).map(|_| 100).collect();
        let y = fdwt_1d_5x3(&x_in, 0, n);
        let mut x_out = vec![0_i32; n as usize];
        idwt_1d_5x3(&y, &mut x_out, 0, n).unwrap();
        assert_eq!(x_in, x_out);
    }

    #[test]
    fn idwt_1d_5x3_lossless_round_trip_ramp() {
        // Linear ramp is the canonical "smooth" signal — important
        // because the §F.3.8.1 even-index lifting subtracts a
        // smoothed estimate.
        let n: i32 = 12;
        let x_in: Vec<i32> = (0..n).collect();
        let y = fdwt_1d_5x3(&x_in, 0, n);
        let mut x_out = vec![0_i32; n as usize];
        idwt_1d_5x3(&y, &mut x_out, 0, n).unwrap();
        assert_eq!(x_in, x_out);
    }

    #[test]
    fn idwt_1d_5x3_lossless_round_trip_sawtooth() {
        let n: i32 = 14;
        let x_in: Vec<i32> = (0..n).map(|k| if k % 3 == 0 { 200 } else { -50 }).collect();
        let y = fdwt_1d_5x3(&x_in, 0, n);
        let mut x_out = vec![0_i32; n as usize];
        idwt_1d_5x3(&y, &mut x_out, 0, n).unwrap();
        assert_eq!(x_in, x_out);
    }

    #[test]
    fn idwt_1d_5x3_lossless_round_trip_odd_length() {
        // Odd lengths exercise the il-odd column of Table F.3.
        let n: i32 = 13;
        let x_in: Vec<i32> = (0..n).map(|k| 5 + k * k - 3 * k).collect();
        let y = fdwt_1d_5x3(&x_in, 0, n);
        let mut x_out = vec![0_i32; n as usize];
        idwt_1d_5x3(&y, &mut x_out, 0, n).unwrap();
        assert_eq!(x_in, x_out);
    }

    #[test]
    fn idwt_1d_5x3_lossless_round_trip_odd_origin() {
        // i0 = 1 exercises the i0-odd parity branch.
        let n: i32 = 12;
        let i0: i32 = 1;
        let il: i32 = i0 + n;
        let x_in: Vec<i32> = (0..n).map(|k| 3 * k + 7).collect();
        let y = fdwt_1d_5x3_at(&x_in, i0, il);
        let mut x_out = vec![0_i32; n as usize];
        idwt_1d_5x3(&y, &mut x_out, i0, il).unwrap();
        assert_eq!(x_in, x_out);
    }

    // -------------------------------------------------------------
    // §F.3.8.2 — 1D_FILTR9-7I round-trip identity.
    // -------------------------------------------------------------

    #[test]
    fn idwt_1d_9x7_length_one_even_origin_passes_through() {
        let y = [3.5_f64];
        let mut x = [0.0_f64];
        idwt_1d_9x7(&y, &mut x, 0, 1).unwrap();
        assert_eq!(x, [3.5]);
    }

    #[test]
    fn idwt_1d_9x7_length_one_odd_origin_halves() {
        let y = [3.0_f64];
        let mut x = [0.0_f64];
        idwt_1d_9x7(&y, &mut x, 1, 2).unwrap();
        assert_eq!(x, [1.5]);
    }

    #[test]
    fn idwt_1d_9x7_dc_coefficient_produces_constant_signal() {
        // Feed the decoder a DC-only coefficient stream:
        // Y = [c, 0, c, 0, c, 0, ...] where every LL coefficient is
        // some constant `c` and every HL/LH/HH coefficient is zero.
        // The inverse DWT should produce a CONSTANT signal X — the
        // exact value depends on K and the lifting parameters, but
        // every output sample must be equal to its neighbours (the
        // signature of a DC reconstruction). This is a structural
        // check on the §F.3.8.2 step order and sign conventions
        // that does NOT depend on the test-only encoder oracle.
        let n: i32 = 20;
        let c = 1.0;
        let y: Vec<f64> = (0..n).map(|i| if i % 2 == 0 { c } else { 0.0 }).collect();
        let mut x = vec![0.0_f64; n as usize];
        idwt_1d_9x7(&y, &mut x, 0, n).unwrap();
        // Inner samples should all be ≈ x[4] (skipping boundary
        // samples where periodic-symmetric extension distorts a few
        // samples — Annex F notes the boundary is exact only after
        // the iright/ileft minimums are met).
        let ref_val = x[8];
        for k in 6..14 {
            assert!(
                (x[k as usize] - ref_val).abs() < 1e-9,
                "x[{}] = {} != x[8] = {}",
                k,
                x[k as usize],
                ref_val
            );
        }
    }

    #[test]
    fn idwt_1d_9x7_zero_signal_returns_zero() {
        let y = vec![0.0_f64; 16];
        let mut x = vec![1.0_f64; 16];
        idwt_1d_9x7(&y, &mut x, 0, 16).unwrap();
        for v in &x {
            assert!(v.abs() < 1e-12, "non-zero output {}", v);
        }
    }

    #[test]
    fn idwt_1d_9x7_dc_coefficient_produces_dc_in_interior() {
        // Verify the DC reconstruction property in the interior at
        // varying signal lengths and origins — the §F.3.8.2
        // lifting must reduce `Y = [c, 0, c, 0, ...]` to a
        // constant in the interior regardless of length parity.
        for &(i0, n) in &[(0_i32, 18_i32), (0, 21), (1, 18), (1, 21)] {
            let il = i0 + n;
            let c = 2.5;
            let y: Vec<f64> = (0..n)
                .map(|k| {
                    let i = i0 + k;
                    if i.rem_euclid(2) == 0 { c } else { 0.0 }
                })
                .collect();
            let mut x = vec![0.0_f64; n as usize];
            idwt_1d_9x7(&y, &mut x, i0, il).unwrap();
            // Inner samples should all be equal (DC reconstruction).
            let mid = (n / 2) as usize;
            let ref_val = x[mid];
            // Allow ±3 boundary samples on either side as in §F.3
            // the periodic-symmetric extension only converges to
            // exact DC at distance ≥ iright_9x7 from the boundary.
            let inset = 6_usize.min(n as usize / 4);
            for k in inset..(n as usize - inset) {
                assert!(
                    (x[k] - ref_val).abs() < 1e-9,
                    "n={}, i0={}: x[{}]={} != x[mid]={} ({})",
                    n,
                    i0,
                    k,
                    x[k],
                    ref_val,
                    (x[k] - ref_val).abs()
                );
            }
            // DC should be non-zero and have the expected sign.
            assert!(ref_val.abs() > 0.5, "DC reconstruction collapsed to ~0");
            assert!(ref_val > 0.0, "DC reconstruction sign-flipped");
        }
    }

    #[test]
    fn idwt_1d_9x7_is_linear() {
        // The §F.3.8.2 inverse filter is a linear operator: scaling
        // the input by `s` scales the output by `s`. This is a
        // structural property of the lifting steps and does NOT
        // depend on an external encoder reference.
        let n: i32 = 16;
        let y1: Vec<f64> = (0..n).map(|k| ((k * 7) % 5) as f64).collect();
        let s = 3.5;
        let y2: Vec<f64> = y1.iter().map(|v| v * s).collect();
        let mut x1 = vec![0.0_f64; n as usize];
        let mut x2 = vec![0.0_f64; n as usize];
        idwt_1d_9x7(&y1, &mut x1, 0, n).unwrap();
        idwt_1d_9x7(&y2, &mut x2, 0, n).unwrap();
        for k in 0..n as usize {
            assert!(
                (x2[k] - s * x1[k]).abs() < 1e-9,
                "linearity at k={}: {} vs {}",
                k,
                x2[k],
                s * x1[k]
            );
        }
    }

    #[test]
    fn idwt_1d_9x7_is_additive() {
        // Inverse DWT(a + b) == inverse DWT(a) + inverse DWT(b).
        let n: i32 = 14;
        let a: Vec<f64> = (0..n).map(|k| k as f64).collect();
        let b: Vec<f64> = (0..n).map(|k| (k * k) as f64 / 7.0).collect();
        let ab: Vec<f64> = a.iter().zip(&b).map(|(x, y)| x + y).collect();
        let mut x_a = vec![0.0_f64; n as usize];
        let mut x_b = vec![0.0_f64; n as usize];
        let mut x_ab = vec![0.0_f64; n as usize];
        idwt_1d_9x7(&a, &mut x_a, 0, n).unwrap();
        idwt_1d_9x7(&b, &mut x_b, 0, n).unwrap();
        idwt_1d_9x7(&ab, &mut x_ab, 0, n).unwrap();
        for k in 0..n as usize {
            assert!(
                (x_ab[k] - (x_a[k] + x_b[k])).abs() < 1e-9,
                "additivity at k={}",
                k
            );
        }
    }

    #[test]
    fn idwt_1d_9x7_impulse_response_decays() {
        // Single-sample impulse in the LL coefficient at the
        // centre of the signal: Y(centre) = 1, all others = 0.
        // The inverse 9-7 lifting must produce a finite-extent
        // impulse response with magnitude decaying away from
        // centre (smoothness of the 9-7 synthesis filter).
        let n: i32 = 24;
        let centre = (n / 2) as usize & !1; // even
        let mut y = vec![0.0_f64; n as usize];
        y[centre] = 1.0;
        let mut x = vec![0.0_f64; n as usize];
        idwt_1d_9x7(&y, &mut x, 0, n).unwrap();
        // Magnitude at centre should dominate.
        assert!(x[centre].abs() > 0.5);
        // Far-from-centre tap magnitudes should be smaller than the
        // central tap.
        let edge = x[0].abs().max(x[n as usize - 1].abs());
        assert!(
            edge < x[centre].abs() * 0.5,
            "impulse failed to decay: centre={}, edge={}",
            x[centre],
            edge
        );
    }

    // -------------------------------------------------------------
    // §F.3.3 — 2D_INTERLEAVE.
    // -------------------------------------------------------------

    #[test]
    fn interleave_2d_places_subbands_on_correct_lattice() {
        // 2x2 LL, 2x2 HL, 2x2 LH, 2x2 HH → 4x4 interleaved.
        let ll = vec![10_i32, 11, 12, 13];
        let hl = vec![20_i32, 21, 22, 23];
        let lh = vec![30_i32, 31, 32, 33];
        let hh = vec![40_i32, 41, 42, 43];
        let out =
            interleave_2d_i32(&ll, (2, 2), &hl, (2, 2), &lh, (2, 2), &hh, (2, 2), 0, 0).unwrap();
        assert_eq!(out.width, 4);
        assert_eq!(out.height, 4);
        // Row 0: LL HL LL HL.
        assert_eq!(&out.data[0..4], &[10, 20, 11, 21]);
        // Row 1: LH HH LH HH.
        assert_eq!(&out.data[4..8], &[30, 40, 31, 41]);
        // Row 2: LL HL LL HL.
        assert_eq!(&out.data[8..12], &[12, 22, 13, 23]);
        // Row 3: LH HH LH HH.
        assert_eq!(&out.data[12..16], &[32, 42, 33, 43]);
    }

    #[test]
    fn interleave_2d_rejects_inconsistent_subband_dims() {
        let ll = vec![0_i32; 4];
        let hl = vec![0_i32; 4];
        let lh = vec![0_i32; 6]; // wrong width → rejected.
        let hh = vec![0_i32; 4];
        let err = interleave_2d_i32(&ll, (2, 2), &hl, (2, 2), &lh, (3, 2), &hh, (2, 2), 0, 0)
            .unwrap_err();
        assert!(matches!(err, Error::InvalidMarkerLength));
    }

    #[test]
    fn interleave_position_mirrors_subband_orientation_table() {
        assert_eq!(interleave_position(SubBandOrientation::LL, 3, 4), (6, 8));
        assert_eq!(interleave_position(SubBandOrientation::HL, 3, 4), (7, 8));
        assert_eq!(interleave_position(SubBandOrientation::LH, 3, 4), (6, 9));
        assert_eq!(interleave_position(SubBandOrientation::HH, 3, 4), (7, 9));
    }

    // -------------------------------------------------------------
    // §F.3.2 — 2D_SR round-trip (5-3).
    // -------------------------------------------------------------

    #[test]
    fn sr_2d_5x3_round_trip_8x8_zero() {
        let ll = vec![0_i32; 16]; // 4x4
        let hl = vec![0_i32; 16];
        let lh = vec![0_i32; 16];
        let hh = vec![0_i32; 16];
        let out = sr_2d_5x3(&ll, (4, 4), &hl, (4, 4), &lh, (4, 4), &hh, (4, 4), 0, 0).unwrap();
        assert_eq!(out.width, 8);
        assert_eq!(out.height, 8);
        for v in &out.data {
            assert_eq!(*v, 0);
        }
    }

    #[test]
    fn sr_2d_5x3_round_trip_8x8_ramp() {
        // Forward-decompose a known 8x8 image, then inverse via
        // sr_2d_5x3 and verify we got it back.
        let w = 8_i32;
        let h = 8_i32;
        let mut src = vec![0_i32; (w * h) as usize];
        for v in 0..h {
            for u in 0..w {
                src[(v * w + u) as usize] = u + 3 * v;
            }
        }
        // Forward 2D 5-3 (one level): VER_FDWT then HOR_FDWT on a
        // copy of src, then decompose into the four sub-bands.
        let (ll, hl, lh, hh) = fdwt_2d_5x3_split(&src, w as usize, h as usize, 0, 0);
        let llw = (w as usize + 1) / 2;
        let llh = (h as usize + 1) / 2;
        let hlw = w as usize / 2;
        let lhh = h as usize / 2;
        let out = sr_2d_5x3(
            &ll,
            (llw, llh),
            &hl,
            (hlw, llh),
            &lh,
            (llw, lhh),
            &hh,
            (hlw, lhh),
            0,
            0,
        )
        .unwrap();
        assert_eq!(out.data, src);
    }

    // -------------------------------------------------------------
    // Kernel selector.
    // -------------------------------------------------------------

    #[test]
    fn kernel_for_dispatches_on_wavelet_transform_byte() {
        assert_eq!(
            kernel_for(crate::WaveletTransform::Reversible5x3),
            Some(KernelKind::Reversible5x3)
        );
        assert_eq!(
            kernel_for(crate::WaveletTransform::Irreversible9x7),
            Some(KernelKind::Irreversible9x7)
        );
        assert_eq!(kernel_for(crate::WaveletTransform::Reserved(0x42)), None);
    }

    #[test]
    #[allow(clippy::assertions_on_constants)]
    fn lifting_parameters_match_table_f4_signs() {
        // Sanity check: Table F.4's first two parameters are
        // negative and the last three are positive. (Catches a
        // sign-flip on the constants without consulting any
        // external implementation.)
        assert!(ALPHA_9X7 < 0.0);
        assert!(BETA_9X7 < 0.0);
        assert!(GAMMA_9X7 > 0.0);
        assert!(DELTA_9X7 > 0.0);
        assert!(K_9X7 > 1.0);
    }

    // -------------------------------------------------------------
    // Equation-mismatch / boundary failure paths.
    // -------------------------------------------------------------

    #[test]
    fn direct_5x3_neighbours_match_equation_f4_extension() {
        // Keep the general reflected-index equations as an independent
        // oracle for signed origins, both endpoint parities and short rows.
        fn reflected(y: &[i32], i0: i32) -> Vec<i32> {
            let il = i0 + y.len() as i32;
            if y.len() == 1 {
                return vec![length_one_5x3(y[0], i0)];
            }
            let mut x = vec![0; y.len()];
            let yext = |i| y[(pseo(i, i0, il) - i0) as usize];
            for n in div_floor(i0, 2)..div_floor(il + 1, 2) {
                let i = 2 * n;
                if i >= i0 && i < il {
                    x[(i - i0) as usize] = yext(i) - div_floor(yext(i - 1) + yext(i + 1) + 2, 4);
                }
            }
            for n in div_floor(i0, 2)..div_floor(il, 2) {
                let i = 2 * n + 1;
                if i >= i0 && i < il {
                    let left = x[(pseo(i - 1, i0, il) - i0) as usize];
                    let right = x[(pseo(i + 1, i0, il) - i0) as usize];
                    x[(i - i0) as usize] = yext(i) + div_floor(left + right, 2);
                }
            }
            x
        }

        let mut seed = 0x96c8_24abu32;
        for i0 in -7..=7 {
            for len in 1..=129 {
                for pattern in 0..4 {
                    let y: Vec<i32> = (0..len)
                        .map(|k| {
                            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                            match pattern {
                                0 => (seed >> 16) as i32 - 32_768,
                                1 => {
                                    if k % 2 == 0 {
                                        -65_535
                                    } else {
                                        65_535
                                    }
                                }
                                2 => {
                                    if k == 0 || k + 1 == len {
                                        -3
                                    } else {
                                        0
                                    }
                                }
                                _ => 3,
                            }
                        })
                        .collect();
                    let mut actual = vec![0; len];
                    idwt_1d_5x3(&y, &mut actual, i0, i0 + len as i32).unwrap();
                    assert_eq!(
                        actual,
                        reflected(&y, i0),
                        "origin={i0} length={len} pattern={pattern}"
                    );
                }
            }
        }
    }

    #[test]
    fn idwt_1d_5x3_rejects_length_mismatch() {
        let y = [1_i32, 2, 3];
        let mut x = [0_i32; 4];
        let err = idwt_1d_5x3(&y, &mut x, 0, 3).unwrap_err();
        assert!(matches!(err, Error::InvalidMarkerLength));
    }

    #[test]
    fn idwt_1d_9x7_rejects_inverted_range() {
        let y = [1.0_f64; 4];
        let mut x = [0.0_f64; 4];
        let err = idwt_1d_9x7(&y, &mut x, 5, 5).unwrap_err();
        assert!(matches!(err, Error::InvalidMarkerLength));
    }

    // ============================================================
    // Forward DWT used ONLY by the test suite — round-trip oracles
    // so we don't have to import a reference implementation. The
    // decoder never invokes these.
    // ============================================================

    /// Encoder-side §F.4.6 1D_SD for the 5-3 reversible filter.
    /// This is the inverse of [`idwt_1d_5x3`]: given samples
    /// `x[i0..il]`, produce coefficients `y[i0..il]` such that
    /// `idwt_1d_5x3(fdwt_1d_5x3(x))` returns `x` exactly.
    fn fdwt_1d_5x3(x: &[i32], i0: i32, il: i32) -> Vec<i32> {
        fdwt_1d_5x3_at(x, i0, il)
    }

    /// Worker version of [`fdwt_1d_5x3`] that accepts an explicit
    /// (i0, il) range (i.e. for testing odd-origin signals).
    ///
    /// Equation F-7 prologue (encoder, informative §F.4):
    ///   Y(2n + 1) = X(2n + 1) - ⌊ (X(2n) + X(2n + 2)) / 2 ⌋
    ///   Y(2n)     = X(2n)     + ⌊ (Y(2n - 1) + Y(2n + 1) + 2) / 4 ⌋
    fn fdwt_1d_5x3_at(x: &[i32], i0: i32, il: i32) -> Vec<i32> {
        let len = (il - i0) as usize;
        let mut y = x.to_vec();
        if len <= 1 {
            // Length-one passthrough (inverse of length_one_5x3).
            if len == 1 && i0.rem_euclid(2) == 1 {
                y[0] = x[0] * 2;
            }
            return y;
        }
        let lookup = |y_slice: &[i32], i: i32| -> i32 {
            let folded = pseo(i, i0, il);
            y_slice[(folded - i0) as usize]
        };
        // Inverse of Equation F-6 first (encoder order is the reverse
        // of decoder order):
        //     Y(2n + 1) = X(2n + 1) - ⌊ (X(2n) + X(2n + 2)) / 2 ⌋
        let n_lo_odd = div_floor(i0, 2);
        let n_hi_odd = div_floor(il, 2);
        for n in n_lo_odd..n_hi_odd {
            let two_n = 2 * n;
            if two_n + 1 >= i0 && two_n + 1 < il {
                let xtn = lookup(&y, two_n);
                let xtn2 = lookup(&y, two_n + 2);
                let v = x[(two_n + 1 - i0) as usize] - div_floor(xtn + xtn2, 2);
                y[(two_n + 1 - i0) as usize] = v;
            }
        }
        // Then inverse of Equation F-5:
        //     Y(2n) = X(2n) + ⌊ (Y(2n - 1) + Y(2n + 1) + 2) / 4 ⌋
        let n_lo_even = div_floor(i0, 2);
        let n_hi_even = div_floor(il + 1, 2);
        for n in n_lo_even..n_hi_even {
            let two_n = 2 * n;
            if two_n >= i0 && two_n < il {
                let ytm1 = y[(pseo(two_n - 1, i0, il) - i0) as usize];
                let ytp1 = y[(pseo(two_n + 1, i0, il) - i0) as usize];
                let v = x[(two_n - i0) as usize] + div_floor(ytm1 + ytp1 + 2, 4);
                y[(two_n - i0) as usize] = v;
            }
        }
        y
    }

    /// Test-only 2D forward 5-3 split into the four sub-bands at
    /// `(i0, j0) = (0, 0)`. Produces `(LL, HL, LH, HH)` row-major
    /// arrays.
    fn fdwt_2d_5x3_split(
        src: &[i32],
        w: usize,
        h: usize,
        i0: i32,
        j0: i32,
    ) -> (Vec<i32>, Vec<i32>, Vec<i32>, Vec<i32>) {
        // Horizontal pass: each row.
        let mut a = src.to_vec();
        for v in 0..h {
            let row = &a[v * w..(v + 1) * w];
            let row_vec = row.to_vec();
            let y = fdwt_1d_5x3_at(&row_vec, i0, i0 + w as i32);
            a[v * w..(v + 1) * w].copy_from_slice(&y);
        }
        // Vertical pass: each column.
        let mut col = vec![0_i32; h];
        for u in 0..w {
            for v in 0..h {
                col[v] = a[v * w + u];
            }
            let y = fdwt_1d_5x3_at(&col, j0, j0 + h as i32);
            for v in 0..h {
                a[v * w + u] = y[v];
            }
        }
        // De-interleave into four sub-bands.
        let llw = (w + 1) / 2;
        let llh = (h + 1) / 2;
        let hlw = w / 2;
        let lhh = h / 2;
        let mut ll = vec![0_i32; llw * llh];
        let mut hl = vec![0_i32; hlw * llh];
        let mut lh = vec![0_i32; llw * lhh];
        let mut hh = vec![0_i32; hlw * lhh];
        for v in 0..llh {
            for u in 0..llw {
                ll[v * llw + u] = a[2 * v * w + 2 * u];
            }
        }
        for v in 0..llh {
            for u in 0..hlw {
                hl[v * hlw + u] = a[2 * v * w + 2 * u + 1];
            }
        }
        for v in 0..lhh {
            for u in 0..llw {
                lh[v * llw + u] = a[(2 * v + 1) * w + 2 * u];
            }
        }
        for v in 0..lhh {
            for u in 0..hlw {
                hh[v * hlw + u] = a[(2 * v + 1) * w + 2 * u + 1];
            }
        }
        (ll, hl, lh, hh)
    }

    // -- §F.4 forward-DWT round-trip (analysis ∘ synthesis = id) ------

    fn lcg(state: &mut u32) -> u32 {
        *state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        *state
    }

    /// Forward 1-D 5-3 then inverse 1-D 5-3 must recover the samples
    /// bit-exactly for any origin parity and length.
    #[test]
    fn fdwt_1d_5x3_round_trips() {
        let mut state = 0x1357_9BDF_u32;
        for &(i0, len) in &[
            (0i32, 1usize),
            (0, 2),
            (1, 2),
            (0, 7),
            (1, 7),
            (3, 16),
            (2, 33),
        ] {
            let il = i0 + len as i32;
            let x: Vec<i32> = (0..len)
                .map(|_| (lcg(&mut state) % 512) as i32 - 256)
                .collect();
            let mut y = vec![0i32; len];
            super::fdwt_1d_5x3(&x, &mut y, i0, il).unwrap();
            let mut back = vec![0i32; len];
            idwt_1d_5x3(&y, &mut back, i0, il).unwrap();
            assert_eq!(back, x, "5-3 1D round-trip i0={i0} len={len}");
        }
    }

    /// Forward 1-D 9-7 then inverse 1-D 9-7 recovers the samples to
    /// floating-point round-off.
    #[test]
    fn fdwt_1d_9x7_round_trips() {
        let mut state = 0x2468_ACE0_u32;
        for &(i0, len) in &[(0i32, 2usize), (1, 2), (0, 8), (1, 9), (2, 17), (3, 32)] {
            let il = i0 + len as i32;
            let x: Vec<f64> = (0..len)
                .map(|_| (lcg(&mut state) % 1000) as f64 - 500.0)
                .collect();
            let mut y = vec![0.0_f64; len];
            fdwt_1d_9x7(&x, &mut y, i0, il).unwrap();
            let mut back = vec![0.0_f64; len];
            idwt_1d_9x7(&y, &mut back, i0, il).unwrap();
            for (a, b) in back.iter().zip(&x) {
                assert!(
                    (a - b).abs() < 1e-6,
                    "9-7 1D round-trip i0={i0} len={len}: {a} vs {b}"
                );
            }
        }
    }

    /// Forward 2-D 5-3 then inverse (`hor_sr` + `ver_sr`) round-trips a
    /// full image bit-exactly across origin parities and odd dimensions.
    #[test]
    fn sd_2d_5x3_round_trips() {
        let mut state = 0xDEAD_C0DE_u32;
        for &(w, h, i0, j0) in &[
            (4usize, 4usize, 0i32, 0i32),
            (5, 3, 1, 0),
            (7, 6, 0, 1),
            (8, 8, 1, 1),
            (13, 11, 2, 3),
        ] {
            let samples: Vec<i32> = (0..w * h)
                .map(|_| (lcg(&mut state) % 256) as i32 - 128)
                .collect();
            let a = sd_2d_5x3(samples.clone(), w, h, i0, j0).unwrap();
            let mut b = a;
            hor_sr_5x3(&mut b, i0).unwrap();
            ver_sr_5x3(&mut b, j0).unwrap();
            assert_eq!(b.data, samples, "5-3 2D round-trip {w}x{h} i0={i0} j0={j0}");
        }
    }

    /// Forward 2-D 9-7 then inverse round-trips a full image to
    /// floating-point round-off.
    #[test]
    fn sd_2d_9x7_round_trips() {
        let mut state = 0xF00D_BABE_u32;
        for &(w, h, i0, j0) in &[(4usize, 4usize, 0i32, 0i32), (6, 5, 1, 1), (9, 7, 2, 3)] {
            let samples: Vec<f64> = (0..w * h)
                .map(|_| (lcg(&mut state) % 256) as f64 - 128.0)
                .collect();
            let a = sd_2d_9x7(samples.clone(), w, h, i0, j0).unwrap();
            let mut b = a;
            hor_sr_9x7(&mut b, i0).unwrap();
            ver_sr_9x7(&mut b, j0).unwrap();
            for (p, q) in b.data.iter().zip(&samples) {
                assert!((p - q).abs() < 1e-5, "9-7 2D round-trip: {p} vs {q}");
            }
        }
    }

    #[test]
    fn extreme_origins_filter_like_their_parity() {
        // §F.3.6 – §F.4 depend on the origin only through its parity, so an
        // origin anywhere in i32 — including the ends of the range, where
        // `i0 + len` and `2 * ⌊i0/2⌋` used to overflow — must give the
        // output of origin `i0 mod 2`.
        let mut state = 0x5EED_u32;
        for len in [1usize, 2, 3, 8, 13] {
            let y: Vec<i32> = (0..len)
                .map(|_| (lcg(&mut state) % 512) as i32 - 256)
                .collect();
            let yf: Vec<f64> = y.iter().map(|&v| f64::from(v) * 0.75).collect();
            let len_i = len as i32;
            for i0 in [
                i32::MIN,
                i32::MIN + 1,
                -1,
                i32::MAX - len_i,
                i32::MAX - len_i - 1,
            ] {
                let p = i0.rem_euclid(2);
                let il = i0 + len_i;
                let mut want = vec![0; len];
                let mut got = vec![0; len];
                idwt_1d_5x3(&y, &mut want, p, p + len_i).unwrap();
                idwt_1d_5x3(&y, &mut got, i0, il).unwrap();
                assert_eq!(got, want, "5-3 inverse i0={i0} len={len}");
                super::fdwt_1d_5x3(&y, &mut want, p, p + len_i).unwrap();
                super::fdwt_1d_5x3(&y, &mut got, i0, il).unwrap();
                assert_eq!(got, want, "5-3 forward i0={i0} len={len}");
                let mut want = vec![0.0; len];
                let mut got = vec![0.0; len];
                idwt_1d_9x7(&yf, &mut want, p, p + len_i).unwrap();
                idwt_1d_9x7(&yf, &mut got, i0, il).unwrap();
                assert_eq!(got, want, "9-7 inverse i0={i0} len={len}");
                fdwt_1d_9x7(&yf, &mut want, p, p + len_i).unwrap();
                fdwt_1d_9x7(&yf, &mut got, i0, il).unwrap();
                assert_eq!(got, want, "9-7 forward i0={i0} len={len}");
            }
        }
        // 2-D lattices anchored at the far end of i32 (the `trx0 as i32`
        // image of a reference-grid origin ≥ 2^31) and at u32 origins
        // through `origin_parity`.
        let (w, h) = (5usize, 4usize);
        let samples: Vec<i32> = (0..w * h).map(|i| (i as i32 * 29) % 97 - 40).collect();
        for (i0, j0) in [(i32::MAX, i32::MAX - 1), (i32::MIN + 1, i32::MIN)] {
            let want = sd_2d_5x3(samples.clone(), w, h, i0 & 1, j0 & 1).unwrap();
            let got = sd_2d_5x3(samples.clone(), w, h, i0, j0).unwrap();
            assert_eq!(got, want);
            let mut back = got.clone();
            hor_sr_5x3(&mut back, i0).unwrap();
            ver_sr_5x3(&mut back, j0).unwrap();
            assert_eq!(back.data, samples);
        }
        assert_eq!(origin_parity(0xFFFF_FFFF), 1);
        assert_eq!(origin_parity(0x8000_0000), 0);
    }

    #[test]
    fn inverted_or_oversized_ranges_are_errors_not_panics() {
        let mut out = [0_i32; 2];
        assert!(idwt_1d_5x3(&[1, 2], &mut out, i32::MAX, i32::MIN).is_err());
        assert!(idwt_1d_5x3(&[1, 2], &mut out, i32::MIN, i32::MAX).is_err());
        assert!(super::fdwt_1d_5x3(&[1, 2], &mut out, 5, 5).is_err());
        let mut outf = [0.0_f64; 2];
        assert!(idwt_1d_9x7(&[1.0, 2.0], &mut outf, i32::MIN, i32::MAX).is_err());
        assert!(fdwt_1d_9x7(&[1.0, 2.0], &mut outf, 0, -1).is_err());
    }

    // -------------------------------------------------------------
    // Lattice filters against the 1-D procedures.
    // -------------------------------------------------------------

    fn lattice_noise(len: usize, seed: u32) -> Vec<i32> {
        let mut state = seed;
        (0..len)
            .map(|_| {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (state >> 12) as i32 % 4001 - 2000
            })
            .collect()
    }

    /// Filter each row / column of a lattice through a 1-D procedure —
    /// the reference the in-place lattice filters must reproduce.
    fn per_line<T: Copy + Default>(
        data: &[T],
        width: usize,
        height: usize,
        rows: bool,
        origin: i32,
        filter: impl Fn(&[T], &mut [T], i32, i32) -> Result<(), Error>,
    ) -> Vec<T> {
        let mut out = data.to_vec();
        let (lines, len) = if rows {
            (height, width)
        } else {
            (width, height)
        };
        for line in 0..lines {
            let at = |k: usize| {
                if rows {
                    line * width + k
                } else {
                    k * width + line
                }
            };
            let input: Vec<T> = (0..len).map(|k| data[at(k)]).collect();
            let mut output = vec![T::default(); len];
            filter(&input, &mut output, origin, origin + len as i32).unwrap();
            for (k, value) in output.into_iter().enumerate() {
                out[at(k)] = value;
            }
        }
        out
    }

    #[test]
    fn lattice_filters_reproduce_the_one_dimensional_procedures_bit_for_bit() {
        let shapes = [
            (1, 1),
            (1, 7),
            (7, 1),
            (2, 2),
            (2, 9),
            (3, 3),
            (5, 4),
            (8, 8),
            (13, 17),
            (33, 6),
            (300, 5),
            (5, 300),
            (700, 130),
        ];
        for (shape_index, &(width, height)) in shapes.iter().enumerate() {
            for origin in [0, 1, 6, 7] {
                let ints = lattice_noise(width * height, 17 + shape_index as u32);
                let reals: Vec<f64> = ints.iter().map(|&v| f64::from(v) * 0.731 + 0.125).collect();
                for threads in [1, 3] {
                    let run_i32 = |filter: fn(&mut Interleaved2D<i32>, i32, usize)| {
                        let mut lattice = Interleaved2D {
                            data: ints.clone(),
                            width,
                            height,
                        };
                        filter(&mut lattice, origin, threads);
                        lattice.data
                    };
                    let run_f64 = |filter: fn(&mut Interleaved2D<f64>, i32, usize)| {
                        let mut lattice = Interleaved2D {
                            data: reals.clone(),
                            width,
                            height,
                        };
                        filter(&mut lattice, origin, threads);
                        lattice.data.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
                    };
                    let bits = |values: Vec<f64>| -> Vec<u64> {
                        values.iter().map(|v| v.to_bits()).collect()
                    };
                    let context = format!("{width}x{height} origin {origin} threads {threads}");

                    assert_eq!(
                        run_i32(|a, o, t| hor_lift(a, o, t, synthesize_line_5x3).unwrap()),
                        per_line(&ints, width, height, true, origin, super::idwt_1d_5x3),
                        "5-3 row synthesis {context}"
                    );
                    assert_eq!(
                        run_i32(|a, o, t| ver_lift(a, o, t, synthesize_rows_5x3).unwrap()),
                        per_line(&ints, width, height, false, origin, super::idwt_1d_5x3),
                        "5-3 column synthesis {context}"
                    );
                    assert_eq!(
                        run_i32(|a, o, t| hor_lift(a, o, t, analyse_line_5x3).unwrap()),
                        per_line(&ints, width, height, true, origin, super::fdwt_1d_5x3),
                        "5-3 row analysis {context}"
                    );
                    assert_eq!(
                        run_i32(|a, o, t| ver_lift(a, o, t, analyse_rows_5x3).unwrap()),
                        per_line(&ints, width, height, false, origin, super::fdwt_1d_5x3),
                        "5-3 column analysis {context}"
                    );
                    assert_eq!(
                        run_f64(|a, o, t| hor_lift(a, o, t, synthesize_line_9x7).unwrap()),
                        bits(per_line(
                            &reals,
                            width,
                            height,
                            true,
                            origin,
                            super::idwt_1d_9x7
                        )),
                        "9-7 row synthesis {context}"
                    );
                    assert_eq!(
                        run_f64(|a, o, t| ver_lift(a, o, t, synthesize_rows_9x7).unwrap()),
                        bits(per_line(
                            &reals,
                            width,
                            height,
                            false,
                            origin,
                            super::idwt_1d_9x7
                        )),
                        "9-7 column synthesis {context}"
                    );
                    assert_eq!(
                        run_f64(|a, o, t| hor_lift(a, o, t, analyse_line_9x7).unwrap()),
                        bits(per_line(
                            &reals,
                            width,
                            height,
                            true,
                            origin,
                            super::fdwt_1d_9x7
                        )),
                        "9-7 row analysis {context}"
                    );
                    assert_eq!(
                        run_f64(|a, o, t| ver_lift(a, o, t, analyse_rows_9x7).unwrap()),
                        bits(per_line(
                            &reals,
                            width,
                            height,
                            false,
                            origin,
                            super::fdwt_1d_9x7
                        )),
                        "9-7 column analysis {context}"
                    );
                }
            }
        }
    }

    /// The band-wise forms of a level — synthesis straight from the
    /// four sub-bands, analysis that leaves each row as its two bands —
    /// against the lattice filters the test above pins: weaving the
    /// sub-bands and filtering rows then columns, and filtering columns
    /// then rows and taking each row apart.
    #[test]
    fn band_wise_levels_match_the_lattice_filters_bit_for_bit() {
        let shapes = [
            (1, 1),
            (1, 6),
            (6, 1),
            (2, 2),
            (2, 3),
            (3, 2),
            (5, 4),
            (9, 9),
            (16, 7),
            (31, 12),
            (270, 9),
            (9, 270),
            (521, 67),
        ];
        for (shape_index, &(width, height)) in shapes.iter().enumerate() {
            for (i0, j0) in [(0, 0), (1, 0), (0, 1), (1, 1), (6, 7)] {
                let ints = lattice_noise(width * height, 91 + shape_index as u32);
                let reals: Vec<f64> = ints.iter().map(|&v| f64::from(v) * 1.37 - 0.25).collect();
                let (px, py) = ((i0 & 1) as usize, (j0 & 1) as usize);
                let (lows_x, lows_y) = (low_count(width, px), low_count(height, py));
                // The four sub-bands of a lattice, by the Equation
                // F-3 sites.
                fn bands<T: Copy>(
                    data: &[T],
                    width: usize,
                    height: usize,
                    px: usize,
                    py: usize,
                ) -> [Vec<T>; 4] {
                    let pick = |x_low: bool, y_low: bool| {
                        let mut band = Vec::new();
                        for y in (0..height).filter(|y| (y % 2 == py) == y_low) {
                            for x in (0..width).filter(|x| (x % 2 == px) == x_low) {
                                band.push(data[y * width + x]);
                            }
                        }
                        band
                    };
                    [
                        pick(true, true),
                        pick(false, true),
                        pick(true, false),
                        pick(false, false),
                    ]
                }
                let dims = [
                    (lows_x, lows_y),
                    (width - lows_x, lows_y),
                    (lows_x, height - lows_y),
                    (width - lows_x, height - lows_y),
                ];
                for threads in [1, 3] {
                    let context = format!("{width}x{height} origin ({i0}, {j0}) threads {threads}");

                    // Synthesis.
                    let [ll, hl, lh, hh] = bands(&ints, width, height, px, py);
                    let got = sr_2d_5x3_threaded(
                        &ll, dims[0], &hl, dims[1], &lh, dims[2], &hh, dims[3], i0, j0, threads,
                    )
                    .unwrap();
                    let mut want = Interleaved2D {
                        data: ints.clone(),
                        width,
                        height,
                    };
                    hor_lift(&mut want, i0, 1, synthesize_line_5x3).unwrap();
                    ver_lift(&mut want, j0, 1, synthesize_rows_5x3).unwrap();
                    assert_eq!(got.data, want.data, "5-3 synthesis {context}");

                    let [ll, hl, lh, hh] = bands(&reals, width, height, px, py);
                    let got = sr_2d_9x7_threaded(
                        &ll, dims[0], &hl, dims[1], &lh, dims[2], &hh, dims[3], i0, j0, threads,
                    )
                    .unwrap();
                    let mut want = Interleaved2D {
                        data: reals.clone(),
                        width,
                        height,
                    };
                    hor_lift(&mut want, i0, 1, synthesize_line_9x7).unwrap();
                    ver_lift(&mut want, j0, 1, synthesize_rows_9x7).unwrap();
                    let bits = |values: &[f64]| -> Vec<u64> {
                        values.iter().map(|v| v.to_bits()).collect()
                    };
                    assert_eq!(bits(&got.data), bits(&want.data), "9-7 synthesis {context}");

                    // Analysis: each row of the lattice result, low-pass
                    // samples first.
                    fn rows_as_bands<T: Copy>(data: &[T], width: usize, px: usize) -> Vec<T> {
                        let mut out = Vec::with_capacity(data.len());
                        for row in data.chunks_exact(width) {
                            out.extend(row.iter().skip(px).step_by(2));
                            out.extend(row.iter().skip(1 - px).step_by(2));
                        }
                        out
                    }
                    let got =
                        sd_2d_5x3_band_rows(ints.clone(), width, height, i0, j0, threads).unwrap();
                    let want = sd_2d_5x3_threaded(ints.clone(), width, height, i0, j0, 1).unwrap();
                    assert_eq!((got.width, got.lows), (width, lows_x), "{context}");
                    assert_eq!(
                        got.data,
                        rows_as_bands(&want.data, width, px),
                        "5-3 analysis {context}"
                    );
                    let got =
                        sd_2d_9x7_band_rows(reals.clone(), width, height, i0, j0, threads).unwrap();
                    let want = sd_2d_9x7_threaded(reals.clone(), width, height, i0, j0, 1).unwrap();
                    assert_eq!((got.width, got.lows), (width, lows_x), "{context}");
                    assert_eq!(
                        bits(&got.data),
                        bits(&rows_as_bands(&want.data, width, px)),
                        "9-7 analysis {context}"
                    );
                }
            }
        }
    }

    #[test]
    fn interleave_places_every_band_sample_at_its_lattice_site() {
        // Every lattice a tile-component can produce: `w × h` samples
        // anchored at parity `(i0, j0)`; the low band of an axis holds
        // the even absolute coordinates, the high band the odd ones.
        for (w, h) in [(1, 1), (1, 6), (6, 1), (2, 2), (5, 4), (8, 7), (300, 260)] {
            for i0 in [0, 1] {
                for j0 in [0, 1] {
                    let low = |len: usize, parity: usize| (len + 1 - parity) / 2;
                    let (lw, lh) = (low(w, i0 as usize), low(h, j0 as usize));
                    let (hw, hh) = (w - lw, h - lh);
                    let band = |tag: i32, len: usize| -> Vec<i32> {
                        (0..len as i32).map(|k| tag * 1_000_000 + k).collect()
                    };
                    let (ll, hl) = (band(1, lw * lh), band(2, hw * lh));
                    let (lhb, hhb) = (band(3, lw * hh), band(4, hw * hh));
                    let (i0u, j0u) = (i0 as usize, j0 as usize);
                    let mut expected = vec![0; w * h];
                    for y in 0..h {
                        for x in 0..w {
                            // Absolute coordinate a from origin o lands
                            // in the low band at ⌈a/2⌉ − ⌈o/2⌉ when a is
                            // even, in the high band at ⌊a/2⌋ − ⌊o/2⌋
                            // when it is odd.
                            let (ax, ay) = (x + i0u, y + j0u);
                            let (high_x, high_y) = (ax % 2 == 1, ay % 2 == 1);
                            let u = if high_x {
                                ax / 2 - i0u / 2
                            } else {
                                ax / 2 - i0u.div_ceil(2)
                            };
                            let v = if high_y {
                                ay / 2 - j0u / 2
                            } else {
                                ay / 2 - j0u.div_ceil(2)
                            };
                            expected[y * w + x] = match (high_x, high_y) {
                                (false, false) => ll[v * lw + u],
                                (true, false) => hl[v * hw + u],
                                (false, true) => lhb[v * lw + u],
                                (true, true) => hhb[v * hw + u],
                            };
                        }
                    }
                    for threads in [1, 3] {
                        let got = interleave_2d(
                            &ll,
                            (lw, lh),
                            &hl,
                            (hw, lh),
                            &lhb,
                            (lw, hh),
                            &hhb,
                            (hw, hh),
                            i0,
                            j0,
                            threads,
                        )
                        .unwrap();
                        assert_eq!((got.width, got.height), (w, h));
                        assert_eq!(
                            got.data, expected,
                            "{w}x{h} at ({i0}, {j0}), {threads} worker(s)"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn empty_lattices_keep_their_outcomes() {
        let empty = |width: usize, height: usize| Interleaved2D {
            data: Vec::<i32>::new(),
            width,
            height,
        };
        // Synthesis treats a lattice empty on either axis as a no-op.
        assert!(hor_sr_5x3(&mut empty(0, 4), 0).is_ok());
        assert!(ver_sr_5x3(&mut empty(4, 0), 1).is_ok());
        // Analysis has no empty signal to filter along its own axis.
        assert!(hor_sd_5x3(&mut empty(0, 4), 0).is_err());
        assert!(hor_sd_5x3(&mut empty(4, 0), 0).is_ok());
        assert!(ver_sd_5x3(&mut empty(4, 0), 0).is_err());
        assert!(ver_sd_5x3(&mut empty(0, 4), 0).is_ok());
    }
}
