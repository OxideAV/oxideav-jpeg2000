# oxideav-jpeg2000

[![CI](https://github.com/OxideAV/oxideav-jpeg2000/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-jpeg2000/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-jpeg2000.svg)](https://crates.io/crates/oxideav-jpeg2000) [![docs.rs](https://docs.rs/oxideav-jpeg2000/badge.svg)](https://docs.rs/oxideav-jpeg2000) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Pure-Rust JPEG 2000 for the
[oxideav](https://github.com/OxideAV/oxideav-workspace) workspace: the
ITU-T T.800 | ISO/IEC 15444-1 Part-1 codestream **decoder and
encoder**, the T.814 | 15444-15 **HTJ2K** block coder (HTONLY,
HTDECLARED and MIXED sets), and the Annex I **JP2** / T.814 Annex D
**JPH** file formats. Written from scratch against the standards
documents under `docs/image/jpeg2000/` only.

The crate root follows the OxideAV
[image-crate API contract](https://github.com/OxideAV/oxideav-workspace/blob/master/IMAGE_CRATE_API.md): `decode` hands
back the picture in the layout its component set describes (packed
gray / RGB / RGBA at 8 or 16 bits, planar YCbCr when the chroma
components are sub-sampled, `Pal8` for a JP2 palette) with the JP2
header's colour and ICC profile, and `encode` takes the same shape.
The JPEG 2000 depth — per-component `i32` planes for any component
set, every `SIZ` / `COD` / `QCD` / tile-part marker, the full Annex I
box surface, raw-plane encoders with every coding-style knob — lives
under its own names alongside.

[Engineering notes](ENGINEERING.md) cover Part 1 and HTJ2K timing, interoperability, transform support and encoder details.

## Standalone use

```toml
oxideav-jpeg2000 = { version = "0.0.19", default-features = false }
```

```rust
fn main() -> Result<(), oxideav_jpeg2000::Error> {
    let bytes = std::fs::read("in.jp2")?;             // a JP2 / JPH file or a bare .j2k codestream
    if oxideav_jpeg2000::probe(&bytes) {
        let info = oxideav_jpeg2000::info(&bytes)?;    // header only: size, layout, depth, colour, tiles, layers
        let img = oxideav_jpeg2000::decode(&bytes)?;   // Jpeg2000Image, native layout
        let rgba: Vec<u8> = img.to_rgba8();            // tightly packed RGBA, 4 * width bytes per row
        let (w, h) = (img.width(), img.height());

        let opts = oxideav_jpeg2000::EncodeOptions::default()   // lossless 5-3, JP2 container
            .with_lossy(6)                                       // 9-7 kernel, Δb = 2^-6
            .with_layers(3)
            .with_target_psnr(42.0);
        std::fs::write("out.jp2", oxideav_jpeg2000::encode_rgba8(w, h, &rgba, &opts)?)?;
    }
    Ok(())
}
```

Root vocabulary: `probe`, `info -> ImageInfo`, `decode -> Jpeg2000Image`,
`decode_with(&DecodeOptions)`, `decode_rgb8 -> RgbImage`,
`decode_rgba8 -> RgbaImage`, `decode_from<R: Read>`,
`encode(&Jpeg2000Image, &EncodeOptions)`, `encode_rgb8`, `encode_rgba8`,
`encode_to<W: Write>`; types `Jpeg2000Image { width, height, format,
planes, color, metadata, palette, bit_depth }` (alias `J2kImage`),
`Plane`, `ColorInfo`, `ColorRange`, `Metadata`, `Palette`, `RgbImage`,
`RgbaImage`, `ImageInfo`, `PixelFormat` (= `Jpeg2000PixelFormat`,
alias `J2kPixelFormat`), `EncodeOptions` + `Container`, `DecodeOptions`,
`Jpeg2000Error` (= `Error`: `InvalidData`, `Unsupported`,
`LimitExceeded`, `Io`, plus the T.800 diagnostics). A JP2 file holds
one codestream, so there is no `decode_all`.

`Jpeg2000Image` is built with the fallible constructors `new` /
`packed` / `from_rgb8` / `from_rgba8` (geometry validated, so `to_rgb8`
/ `to_rgba8` never fail); `with_color` / `with_metadata` /
`with_palette` / `with_bit_depth` fill the rest in; `as_bytes()` is the
single plane of a packed layout (`None` for the planar YCbCr layouts),
`into_raw()` concatenates the planes.

### The native layout and the depth API

A codestream is a list of components (`SIZ`), each with its own
precision and reference-grid sub-sampling; a JP2 header may map them
through a palette and reorder them (`cmap` / `cdef`). `decode` derives
the contract layout from that list:

| Channels | Sub-sampling | Precision | `Jpeg2000Image::format` |
|---|---|---|---|
| 1 | any, uniform | 1–8 / 10 / 12 / 9–16 | `Gray8` / `Gray10Le` / `Gray12Le` / `Gray16Le` |
| 2 | uniform | 1–8 / 9–16 | `Ya8` / `Ya16Le` (second channel = alpha) |
| 3 | uniform, RGB signalling | 1–8 / 9–16 | `Rgb24` / `Rgb48Le` |
| 4 | uniform, RGB signalling | 1–8 / 9–16 | `Rgba` / `Rgba64Le` |
| 3 / 4 | uniform, sYCC or parameterized YCC `colr` | 8 / 10 / 12 / 16 | `Yuv444P` / `Yuva444P` families |
| 3 / 4 | chroma 2×2 (alpha full) | 8 / 10 / 12 / 16 | `Yuv420P` / `Yuva420P` families |
| 3 / 4 | chroma 2×1 | 8 / 10 / 12 / 16 | `Yuv422P` / `Yuva422P` families |
| 3 | chroma 1×2 | 8 / 10 / 12 / 16 | `Yuv440P` family |
| 3 | chroma 4×1 | 8 | `Yuv411P` |
| 1 index + JP2 `pclr` (≤ 256 entries, 1 / 3 / 4 unsigned ≤ 8-bit columns) | — | 1–8 | `Pal8` + `palette` |

"Uniform" sub-sampling means every component shares one `(XRsiz,
YRsiz)`; the picture is then the component grid (a 3× sub-sampled
24×24 codestream is an 8×8 image). Samples are stored LSB-aligned at
their exact value: `bit_depth` carries the `Ssiz` precision (a 4-bit
file rides `Gray8` with `bit_depth = 4`, a 14-bit one `Gray16Le` with
`14`; `Gray10Le` / `Gray12Le` and the 10 / 12-bit YUV labels are used
when the precision matches exactly). Every other component set —
signed samples, more than 16 bits, mixed precisions, five or more
components, chroma geometry outside the table — is
`Error::Unsupported` from `info` and `decode`, naming the set; the depth
API decodes them all: `decode_j2k` / `jp2::decode_jp2` /
`decode_j2k_reduced` / `decode_j2k_layers -> DecodedImage` (one `i32`
plane per component or JP2 channel) and `decode_j2k_with`, the same
decode under a `DecodeOptions` (limits, `strict`, `reduce`, `layers`,
`threads`); `parse_j2k_header` /
`parse_codestream` (typed markers), `jp2::parse_jp2` (every Annex I
box), and on the encode side `encode::encode_j2k` / `encode_j2k_u16` /
`encode_jp2` / `encode_jp2_with` / `jp2::write_jp2` (raw planes with any
`SIZ` sub-sampling, `COC` / `QCC` overrides, ROI, `POC`, tile-part
splits, relocated headers).

The pre-contract entry points `decode_jpeg2000` (interleaved bytes,
dimensions dropped), `encode_jpeg2000` and `looks_like_jp2`, and the
option type name `EncodeParams`, remain for one release as deprecated
wrappers; see the CHANGELOG for the mapping.

## Framework use

```toml
oxideav-jpeg2000 = "0.0.19"    # default `registry` feature: pulls oxideav-core
```

`oxideav_jpeg2000::register(&mut RuntimeContext)` installs the
`jpeg2000` codec (decoder + encoder, `jpeg2000_sw`) and two containers:
`jpeg2000` (the bare codestream, `.j2k` / `.j2c`) and `jp2` (the JP2 /
JPH file, `.jp2` / `.jph`), each with a probe, a demuxer and a muxer;
`register_codecs` / `register_containers` take the individual
registries, `make_decoder` / `make_encoder` are the factories.
`oxideav_meta::register_all` calls `register` for you, so
`oxideav_image::open(&ctx, "photo.jp2")` resolves through the registry.

The containers (`oxideav_jpeg2000::container`) are single-image: the
demuxer declares one video stream — `width` / `height`, the native
layout of the table below as `pixel_format`, the JP2 palette as RGB
triples in `extradata` for `Pal8`, and `color_signal` only when the
JP2 header carries a `colr` box (a bare codestream signals no colour) —
and emits the whole file as one keyframe packet (time base 1/1, `pts`
0). A component set with no contract layout (signed, mixed depths, five
or more components) still opens with `pixel_format = None`; the decoder
then reports `Unsupported`. Opaque payloads ride the stream's blobs:
`icc` (the `colr` profile), `exif` and `xmp` (their `uuid` boxes, see
[Metadata and colour](#metadata-and-colour)), then every other `uuid`
box as a `jpeg2000-uuid` blob (the 16-byte ID followed by the DATA
field) and every `xml ` box as a `jpeg2000-xml` blob (the document).
A multi-codestream (`jpx`) file yields its
first `jp2c`. The muxers take the registry encoder's packets and write
what their name says: `jpeg2000` strips a JP2 wrapper to the codestream
(refusing `Pal8`, whose palette would be lost), `jp2` wraps a bare
codestream in a JP2 / JPH header built from the stream's layout,
palette and colour signal (the layout's conventional colourspace when
the stream signals none) and from the stream's blobs — the `icc` blob
as an ICC `colr`, `exif` / `xmp` as their `uuid` boxes, the
`jpeg2000-uuid` / `jpeg2000-xml` blobs as the boxes they came from. One
picture per file.

The framework `Decoder` and `Encoder` are thin adapters over
`decode_with` / `encode` (one implementation). Each packet is one
complete file or codestream (the framing is sniffed); the decoder
emits the native layout above as a `VideoFrame` — one packed plane, or
one plane per component for the YCbCr layouts — with the palette
side-channel for `Pal8`, the colour signal when the JP2 header carried
one, the per-plane significant-bits side-channel when `bit_depth`
differs from the label's depth, and the file's ICC / Exif / XMP as
frame blobs (also on the decoder's parameters). Decoder options: `reduce`, `layers`,
`strict`; the framework `DecoderLimits` tighten the standalone limits.
The encoder accepts every `Jpeg2000PixelFormat` (plus `Bgr24` / `Bgra`,
re-ordered) and the `CodecOptions` keys `lossless`, `fine_bits`,
`psnr`, `target_bytes` (or `bit_rate` / `frame_rate`), `levels`,
`layers`, `progression`, `tile`, `ht`, `plt`, `tlm`, `plm`, `sop`, `eph`,
`comment`, `container` (default `j2k` — the framework carries colour and
metadata on the frame and the stream, and the `jp2` muxer writes them;
`jp2` / `jph` make the encoder wrap the file itself, embedding the
frame's ICC / Exif / XMP blobs, or the stream's where the frame has
none). The encoder's `output_params()` carry the blobs of the last
frame for the muxer. `From<Jpeg2000Image> for
VideoFrame`, `Jpeg2000Image::from_video_frame(&VideoFrame,
&CodecParameters)` and `TryFrom<(&VideoFrame, &CodecParameters)>` bridge
the two worlds.

## Supported layouts

Decode — every row of the table above; `Pal8` only from a JP2 file.
Deep layouts are little-endian 16-bit words; `to_rgb8` / `to_rgba8`
scale by `round(v × 255 / (2^bit_depth − 1))`, expand the palette,
replicate gray, and convert YCbCr with the signalled H.273 matrix
(BT.709 = 1, BT.2020 = 9, otherwise BT.601 — the sYCC coefficients) at
the signalled range (limited only when a parameterized `colr` says so),
chroma replicated nearest-sample.

Encode — the same table, in both containers:

| `format` | Codestream | JP2 header |
|---|---|---|
| `Gray8` / `Gray10Le` / `Gray12Le` / `Gray16Le` | 1 component at `bit_depth` | greyscale `colr` |
| `Ya8` / `Ya16Le` | 2 components | greyscale `colr` + opacity `cdef` |
| `Rgb24` / `Rgb48Le` | 3 components, RCT / ICT on by default | sRGB `colr` |
| `Rgba` / `Rgba64Le` | 4 components, RCT / ICT across the first three | sRGB `colr` + opacity `cdef` |
| `Yuv*` / `Yuva*` | components 1–2 at the layout's `XRsiz` / `YRsiz`, no MCT (T.800 J.14.1) | sYCC `colr` (+ opacity `cdef`) |
| `Pal8` | the index component at `bit_depth` | `pclr` + `cmap` (+ opacity `cdef`); `Container::J2k` is `Unsupported` |

`encode_rgb8` / `encode_rgba8` write `Rgb24` / `Rgba`. `encode` never
converts a layout: what you pass is what the `SIZ` describes. Lossless
(`EncodeKernel::Lossless5x3`, the default) round-trips `decode(encode(img))
== img` for every layout above, pinned by `tests/contract_api.rs`
(strides come back tight; the JP2 header stamps the conventional
colourspace on an unsignalled image).

## Options

`DecodeOptions { max_width, max_height, max_pixels, max_bytes, strict,
reduce, layers, threads }` — limits are checked against the `SIZ` geometry
(after `reduce`) before any sample plane is allocated; `max_bytes`
bounds the decoder's `i32` working set (4 bytes per sample over every
component). Defaults: 65 535 × 65 535, no pixel cap, 1 GiB, lenient,
full resolution, all layers; `None` lifts a limit (`unlimited()` lifts
all). `strict` rejects trailing bytes after `EOC` and a JP2 `ihdr` that
disagrees with `SIZ`. `reduce = n` discards the `n` highest resolution
levels (dimensions `ceil(full / 2^n)`); `layers = Some(n)` decodes the
first `n` quality layers. `threads` is the worker budget (see
[Threading](#threading)).

`EncodeOptions` — `container` (`Jp2` default / `J2k`), `kernel`
(`Lossless5x3` / `Lossy9x7 { fine_bits }` via `with_lossless` /
`with_lossy`), `mct` (`None` = on for the RGB layouts, off otherwise),
`decomposition_levels` (3), `code_block_exp` ((6, 6)), `progression`
(LRCP), `precincts`, `layers` (1), `target_bytes` / `target_psnr` (PCRD
rate control), `tile_size`, the Table A.19 style flags (`bypass`,
`terminate_all`, `reset_probabilities`, `vertically_causal`,
`predictable_termination`, `segmentation_symbols`), `sop` / `eph`,
`plt` / `tlm` / `plm`, `comment`, `high_throughput` / `ht_refinement` /
`ht_mixed` (T.814), `tile_parts`, `poc`, `packed_headers`, `roi`,
`sub_sampling` and `component_overrides` (the last two for the
plane-level encoders; `encode` derives sub-sampling from the layout),
`threads` (the worker budget) and `resolution` (the JP2 Resolution box:
capture and / or default display grid resolution, e.g.
`GridResolution::from_dpi(300.0, 300.0)`; `info` reports it as
`ImageInfo::resolution`).

## Threading

Both directions are **serial by default** and take a worker budget:
`DecodeOptions::with_threads(n)` / `EncodeOptions::with_threads(n)` on
the standalone API (`decode_with`, the depth-level `decode_j2k_with`,
`encode` and the raw-plane encoders), or the `ExecutionContext` handed
to the framework `Decoder` / `Encoder` (`set_execution_context`). The
budget is shared out over scoped `std` threads (no dependency, nothing
spawned at `n = 1`) at three levels: tiles (independent of one
another), the code-blocks of a tile (Tier-1, where nearly all the time
goes), and the rows and column strips of the wavelet transform. Work
too small to be worth a thread — a tiny tile, a handful of blocks, a
deep wavelet level — stays on the thread that has it.

The output never depends on the budget: tile and block results are
folded back in their coding order, so the encoder emits **byte-identical** codestreams
(rate allocation included) and the decoder **sample-identical** images
at every thread count, and a corrupt stream reports the same error.
`tests/thread_budget.rs` pins this (and the `contract` /
`roundtrip_encode` fuzz targets check it on every input);
`examples/perf_suite.rs` times the standard cases at any budget,
`examples/t1_bench.rs` the block coder on its own, and
`examples/corpus_hash.rs` prints output hashes over a corpus for
comparing two builds.

## Metadata and colour

`ColorInfo { range, primaries, transfer, matrix }` comes from the JP2
Colour Specification box (the first one whose method is known — a box
of any other `METH` is ignored entirely, §I.5.3.3): enumerated sRGB (16) → BT.709 primaries,
sRGB transfer, identity matrix, full range; greyscale (17) → the same
code points on one channel; sYCC (18) → BT.709 / sRGB / BT.601 matrix,
full range; a T.814 parameterized box (`METH = 5`) is copied verbatim;
an ICC-only box leaves the code points unspecified and puts the profile
on `Metadata.icc`. A bare codestream carries no colour information
(`ColorInfo::unspecified()`), so chroma-sub-sampled raw codestreams
decode as YCbCr with unspecified colour and `to_rgb8` applies the sYCC
(BT.601, full-range) convention. On encode the JP2 header carries the
image's `ColorInfo` as the matching enumerated colourspace, the ICC
profile as a restricted-ICC `colr`, any other description verbatim as a
parameterized box in a JPH (HT) file, or the conventional colourspace
flagged `UnkC` in a plain JP2.

`Metadata.exif` and `Metadata.xmp` come from top-level `uuid` boxes of
the JP2 / JPH file (T.800 §I.7.2), found wherever they sit after the
File Type box — before or after the codestream:

| Payload | `uuid` ID (16 bytes, file order) | DATA field |
|---|---|---|
| XMP | `BE 7A CF CB 97 A9 42 E8 9C 71 99 94 91 E3 AF AC` (XMP Specification Part 3 §1.1.4, Table 8) | the UTF-8 XMP packet, verbatim (wrapper and padding included) |
| Exif | `4A 70 67 54 69 66 66 45 78 69 66 2D 3E 4A 50 32` — ASCII `JpgTiffExif->JP2`, a de-facto convention with no standards-body definition | a TIFF structure from its byte-order mark (`II*\0` / `MM\0*`), no `Exif\0\0` code in front |

The first box of an identifier wins; an Exif identifier over bytes
that are no TIFF structure is an unknown box (a leading `Exif\0\0` is
tolerated and dropped). `encode` writes the two boxes between the JP2
Header and the codestream — Exif, then XMP — after checking that the
Exif block opens with a TIFF header and the packet is UTF-8
(`InvalidData` otherwise); a bare codestream (`Container::J2k`) has
nowhere to put ICC, Exif or XMP and drops them. Three files written
end to end by independent producers (XMP, Exif, both) decode to their
expected payloads and pixels exactly, and re-wrapping their codestreams
with the extracted payloads reproduces each file **byte for byte**
(`tests/jp2_metadata.rs`). Per §I.7.2 none of this touches the picture:
an Exif orientation is surfaced, not applied. `Metadata.gamma` is
always `None`.

Opacity is straight in every contract layout. A file whose Channel
Definition box declares **premultiplied** opacity (T.800 Table I.16
`Typ = 2`: the colour samples are stored as `S × α / max`, Equation
I-5) is returned with the division undone — `round(Sp × max / α)`
clipped to the sample range, `0` where `α = 0` — on the colour
channels the definition names (all of them for `Asoc = 0`); a
palette with such a column expands to `Rgba` instead of `Pal8`. The
depth API (`jp2::decode_jp2`) returns the samples as stored.

The depth API has the whole §I.7 set: `jp2::parse_jp2` returns every
`uuid` box (`UuidBox`: ID + where the DATA sits), every `xml ` box
(§I.7.1) and every UUID Info superbox (`uinf` with its `ulst` UUID
list and `url ` Data Entry URL, §I.7.3) in file order, payloads by
reference; `jp2::Jp2WriteOptions::{exif, xmp, uuid_boxes, xml_boxes,
uuid_info}` write them. Reader bounds: at most 1024 boxes of each kind
are retained (the rest are skipped, which §I.7 allows for all of
them), a UUID list is checked against the bytes present before it is
allocated, and a malformed `uinf` is ignored rather than failing the
file. Writer limits are typed: a payload that does not fit a 32-bit
box length or a list of more than 65 535 UUIDs is `LimitExceeded`.

## Limits

Hostile input never panics (fuzz targets `contract`, `decode_j2k`,
`decode_jp2`, `decode_variants`, `parse_*`, `jp2_metadata`,
`mq_decoder`, `ht_block_decode`, `roundtrip_encode`). `probe` is total and
allocation-free; `info` reads the main header and JP2 boxes only; the
decode limits fire before the first plane is allocated. Geometry that
overflows `usize` is `Unsupported`; a configured limit is
`LimitExceeded`.

A tile whose data ends early (T.800 §B.11) is not an error: it is
reconstructed from the packets that are whole. A T.814 MIXED tile and
a tile with relocated packet headers (`PPM` / `PPT`) have to be
complete.

## Not yet implemented

These surface a clean `Error::NotImplemented` rather than mis-decoding:

- A mixed-kernel tile that also signals a multiple-component transform
  (`Rmct = 1`) — the RCT / ICT requires one kernel across components
  0–2. (The `COC` overrides themselves — per-component `NL` /
  code-block size / precincts / kernel *and* the Table A.19 style
  byte, including the T.814 HTDECLARED HT / Annex D mix — *are*
  honoured, in both the main and tile-part headers.)
- A non-Maxshift `RGN` style. T.800 Table A.25 (Part 1) defines **only**
  `Srgn = 0` (implicit ROI / Maxshift) — all other values are reserved
  in Part 1, and the main-header *and* tile-part Maxshift `RGN` *are*
  honoured. The "scaling based" arbitrary-shaped ROI (`Srgn = 1`
  rectangle / `Srgn = 2` ellipse) is an **ISO/IEC 15444-2 (Part 2)**
  extension (extended RGN marker + `Rsiz` capability + the Annex L
  wavelet-domain ROI-mask generation and mask-driven L.1 de-scaling),
  outside this Part-1 decoder's scope; an `Srgn ≠ 0` (or a Part-2
  extended-length) `RGN` surfaces a clean error rather than mis-decoding.
- **RPCL / PCRL** under non-power-of-two sub-sampling — §B.12.1.3
  ("must") and §B.12.1.4 ("shall") require power-of-two `XRsiz` / `YRsiz`
  for those two orders, so a non-power-of-two factor there is rejected.
  **CPRL** (§B.12.1.5) carries no such restriction and *is* decoded at
  any integer sub-sampling.

## Clean-room provenance

Every module was written from the T.800 / ISO-IEC 15444-1 standards
documents under `docs/image/jpeg2000/` only — the codestream and JP2
syntax (Annex A + Annex I; the two `uuid` identifiers for XMP and Exif
from the clause digest staged there, never from memory), tier-2 packet headers (§B.10, both read and
write sides), tile / sub-band / precinct / code-block geometry
(§B.2 – §B.9), the MQ arithmetic coder (Annex C, decoder §C.3 and
encoder §C.2), coefficient bit modelling (Annex D, decode and forward
passes), the wavelet transforms (Annex F, synthesis and §F.4 analysis),
quantisation (Annex E), component transforms (Annex G), and progression
orders (§B.12). PDF figures are transcribed to integer operations from
the accompanying prose. No external JPEG 2000 implementation is read or
wrapped; opaque CLI codecs are used strictly as black-box validators.

## License

MIT — see [LICENSE](LICENSE).
