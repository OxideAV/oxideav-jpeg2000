# Changelog

All notable changes to `oxideav-jpeg2000` are recorded here.

## [Unreleased]

## [0.0.22](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.21...v0.0.22) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.21](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.20...v0.0.21) - 2026-12-27

### Other

- Equivalence tests for the band-wise wavelet levels and the single-pass Annex G; perf_suite --reduce; notes and CHANGELOG
- Row synthesis reads the band rows where they lie
- HT encoder: a block's magnitudes and signs gathered straight from the sub-band plane
- Analysis leaves each row as its two bands for the sub-band split; picture samples unpacked at a constant stride
- Inverse component transform, rounding, level shift and clamp in one pass over the planes
- Column filters in a rolling order: every row is finished within a few rows of being read
- Row filters on the two bands of a line; synthesis filters the band rows before weaving them
- the Annex D block coder on its own, per sample and per coded byte

### Performance

One worker, fastest round, before → after (milliseconds; codestreams
and decoded samples bit-identical, lossy included):

| case | encode | decode |
|---|---|---|
| RGB8 1024², lossless HTJ2K | 17.6 → 15.4 | 13.2 → 11.3 |
| RGB8 1024², lossy 9-7 HTJ2K | 25.2 → 21.3 | 20.5 → 16.2 |
| RGB8 12 MP, lossless HTJ2K | 227 → 201 | 169 → 151 |
| RGB8 12 MP, lossy 9-7 HTJ2K | 330 → 282 | 281 → 223 |
| RGB8 1024², lossy 9-7 | 131.5 → 126.8 | 115.0 → 110.8 |
| RGB8 12 MP, lossy 9-7 | 1542 → 1471 | 1354 → 1301 |
| RGB8 1024², lossless 5-3 | 97.0 → 96.0 | 85.2 → 82.5 |
| RGB8 1024², lossless, 64 tiles | 102.3 → 100.0 | 88.6 → 87.2 |

- Wavelet row filters work on the two bands of a line (contiguous
  samples, vectorised); synthesis filters the band rows on the way
  into the lattice, which is written once, and analysis hands each
  row over as its two bands, so the sub-band split is contiguous.
- Wavelet column filters run in a rolling order — a row is finished
  within a few rows of being read — instead of one pass over the strip
  per lifting step.
- Inverse component transform, rounding, level shift and clamp in one
  pass over the planes.
- HTJ2K encoder: a block's magnitudes and signs are gathered straight
  from the sub-band plane; picture samples are unpacked at a constant
  stride.

### Added

- `examples/t1_bench.rs`: the Annex D block coder on its own
  (nanoseconds per sample and per coded byte, three block depths).
- `perf_suite --reduce N`: time the reduced-resolution decode.

## [0.0.20](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.19...v0.0.20) - 2026-12-13

### Other

- Repair rustdoc links and mark literal notation as code
- Repair rustdoc links and mark literal notation as code
- separate jpeg2000 usage from engineering notes
- interoperability matrix, HT coder before / after, thread scaling, peak memory at 12 MP and 50 MP; perf_suite HT 12 MP and 50 MP cases
- HT reconstruction row-wise from the packed words, no branch per sample; HT set bytes borrowed
- Truncated tiles decode from the packets that are whole (T.800 B.11)
- Codeword segments across quality layers: bypass segments continue, a single terminated pass is its own segment (T.800 B.10.7.2)
- Packet headers ending on 0xFF carry the stuffed bit's byte (T.800 B.10.1), reading and writing
- HTJ2K block encoder on packed words: row-wise quad set-up, compile-time Annex C choice table, word-wide stream writers
- HTJ2K block decoder on packed words: one-read CxtVLC and U-VLC tables, inline window refills, direct reconstruction
- was_newly_significant after an encoder cleanup pass
- single-worker breakdown, 12 MP cases, block coder before / after
- Block reconstruction: one Equation E-6 / E-8 case per block when its samples share Nb
- HTJ2K block decoder: 64-bit windows for the MagSgn and VLC streams, look-ahead CxtVLC match
- Tier-1 block coder on stripe-column words: one load per column, mask-driven passes, queued refinement
- MQ coder: 64-bit code register with read-ahead refill, registers by value through the byte path
- Colour Specification boxes of an unknown method are ignored entirely
- MQ coder: one-word contexts carrying Qe, stepped through whole next-context words
- JP2 header on the contract API: Resolution box in and out, premultiplied opacity undone
- keep the staged metadata payloads byte-exact on every checkout
- JP2 uuid metadata: Exif + XMP read and write, XML / UUID Info boxes, framework blobs
- Pointer-marker validation: zero-length packets on tile-part boundaries (PLT / PLM with PPM / PPT)
- 2D_INTERLEAVE against the per-sample lattice definition, every parity, threaded and not
- Fuzzing builds fan out regardless of work size
- final measured table (tiled case added)
- Tile-level concurrency in both directions, work-size gates, bounded in-order hand-back
- MQ inner step: read the Table C.2 row as one packed word
- Fan-out helpers: tolerate refused threads, cap workers, let the caller take runs
- Scale the wavelet fan-out with the lattice size
- the depth-level decode under DecodeOptions (limits, strict, reduce, layers, threads)
- Keep encoder block coefficients inside their jobs; measured table in the README
- PLM (T.800 A.7.2): emit and cross-validate main-header packet lengths
- Rate control without re-encoding, concurrent encoder front end, plane hand-over in the decoder
- In-place lattice DWT with strip fan-out, single-selection MQ coder, packed-state forward passes
- Thread budget for Tier-1 (both directions), HTJ2K CxtVLC table lookups, perf suite

### Performance

- HTJ2K block decoder (T.814 clause 7) rebuilt on packed words (`ht_block`). Cleanup pass: a CxtVLC codeword is one read of a 1024-entry table that carries its length and the whole `(ρ, u_off, ε̄ᵏ, ε̄¹)` tuple; the U-VLC prefixes of a quad pair are one read of a 256-entry table and the suffixes / extensions shifts of the VLC window; the MagSgn and VLC windows are topped up inline, eight bytes at a time where no stuffing bit can occur, and the four MagSgn values of a quad are taken without a per-value availability test; the only state carried between quad rows is the exponent of the bottom sample row (one 32-bit load gives a quad its four neighbours, and their significance); errors are flagged and tested once per quad row. Refinement passes: σ, `r`, `z` and the SigProp signs are one nibble per stripe column, the propagation neighbourhood of a column three six-bit words. The decoded samples go to Equation E-6 / E-8 directly as packed `μ | s` words — no `CodeBlock`, no per-sample `Coefficient` — unless an `RGN` is in force. One worker, cycle counter, RGB8 1024²: lossless 203 → 74 M cycles, lossy 9-7 257 → 129 M. Decoded samples identical over the conformance corpus, fixtures, fuzz corpus and the perf suite.

- HTJ2K block encoder (T.814 clause 7 run forward) rebuilt the same way (`htenc_block`), emitting the same bytes: the samples of a quad row are turned into values `v_n`, significance patterns and exponents in one pass over the two sample rows; the Annex C entry of a quad is one read of a table built at compile time (context, pattern, `u_off`, known-bit pattern → codeword, `ε̄ᵏ`, `ε̄¹`); the U-VLC code of a residual is one read of a table by `u`, and the prefixes, suffixes and extensions of a quad pair go out as one word; the MagSgn and VLC writers are 64-bit accumulators that move four bytes at a time while no stuffing can occur (the VLC bits used to be kept one per byte until the segment was assembled). The refinement segment is built on stripe-column nibbles like the decoder's. The block job gathers a code-block's coefficients a row at a time (this also serves the Annex D coder: RGB8 1024² lossless encode 501 → 470 M cycles). One worker, cycle counter, RGB8 1024² HTJ2K encode: lossless 261 → 82 M cycles, lossy 9-7 310 → 135 M; codestreams byte-identical.

- HT block reconstruction (Equations E-6 / E-8 over T.814 §7.6): a block decoded by the cleanup pass alone is reconstructed a row at a time from the packed `μ | s` words, with no branch on the sample (zero and sign by selection) — the same arithmetic on the same values; and the segment bytes of an HT set are borrowed from the accumulated contribution instead of copied a second time. About 35 M fewer instructions per RGB8 1024² HTJ2K decode.

### Changed

- `htenc::encode_ht_cleanup_segment` refuses a magnitude of 2³¹ or more with `Error::NotImplemented` (the value `v_n = 2(μ_n − 1) + s_n` does not fit the 32-bit lane; such an input used to overflow), and likewise a quad whose unmarked samples would need `m_n = 32` MagSgn bits.

### Fixed

- Packet headers that end on a `0xFF` byte (T.800 §B.10.1: "The last byte in the packet header shall not be an 0xFF value (thus the single zero bit stuffed after a byte with 0xFF must be included even if the 0xFF would otherwise have been the last byte)"). The reader stopped at the `0xFF` and took the byte holding the stuffed bit for the first byte of packet data, so every following packet of the tile was misread (`malformed packet header`, or a `PLT` mismatch); the writer left that byte out, which other decoders then misread the same way. Both now follow the rule. Found with a black-box encoder's 640×480 RGB lossless stream (one packet header of 66 bytes ending `…FF 00`); pinned by `packet::tests::walk_reads_a_header_that_ends_on_ff` and `header_ending_on_ff_carries_its_stuffed_bit`.
- Codeword segments that run across quality layers (T.800 §B.10.7.2). Under selective arithmetic coding bypass (§D.6) a layer can end between two terminated passes of Table D.9; the segment it cuts continues in the next layer's contribution ("the number of bytes from the start of the code-block's contribution in this packet to the end of coding pass n1"), but each contribution was handed to the block decoder as segments of its own, restarting the arithmetic decoder in the middle of a codeword. And under termination on each coding pass (§D.4.2) a contribution of exactly one pass was appended to the block's *first* segment instead of standing as the segment it is. Both decoded without an error and returned wrong samples (38 – 40 dB against the reference decode on a lossless stream). Found with a black-box encoder's layered streams under mode switches 1, 4 and 9; pinned by two committed fixtures (`tests/data/gray-64x64-bypass-3layers-53.j2k`, `gray-64x64-termall-5layers-53.j2k`, lossless against the source pattern).
- Truncated tiles (T.800 §B.11: "Any tile's representation may be truncated by discarding one or more trailing bytes. Also, any number of whole packets (in order) may be dropped and the final packet appearing in the tile may be partially truncated."). A tile whose bytes end before its last packet used to fail with `unexpected end of input` / `packet-header walker overran the tile-part body`; the packet walk now stops where the bytes do and the tile is reconstructed from the packets that are whole. `packet::walk_packet_headers` accordingly returns fewer headers than packets for such a body. (A T.814 MIXED tile is still required whole: its walk is a search that reads "past the end" as a wrong hypothesis. Tiles with relocated packet headers are unchanged.) Found with a black-box encoder's `POC` stream that stops a tile after its first progression volume; the black-box decode of it is matched sample for sample. Pinned by `truncated_tile_decodes_the_packets_that_are_there` (every prefix of a five-layer tile decodes, quality never drops as bytes are added, layer boundaries give the layer prefixes).
- HT SigProp pass under vertically causal context formation (`SPcod` / `SPcoc` bit 3, T.814 §7.4): the propagation neighbourhood of a sample now stops at the stripe boundary below it, as §7.4 defines it for that mode; it used to include the first row of the next stripe, so an HT code-block with a refinement segment in a causal tile-component decoded its SigProp bits against the wrong samples.

### Added

- Test `htenc::tests::packed_encoder_matches_the_per_sample_transcription`: 5000 blocks of every shape, density and depth (30-bit magnitudes included) through the packed encoder and the per-sample transcription — the same cleanup and refinement segments byte for byte, or the same refusal.
- `examples/perf_suite.rs`: cases `ht-rgb8-12mp-lossless`, `ht-rgb8-12mp-lossy97` and `rgb8-50mp-lossless` (the last for peak-memory measurements).
- README: an "Interoperability, measured" section — a live black-box matrix of 1807 foreign streams (four encoders) into this decoder and of the 323 streams of the encoder option matrix into four decoders, with counts, bounds, what failed before and what is still unread; thread scaling at 1 / 2 / 4 / 8 workers; peak memory at 12 MP and 50 MP; the HT coder before and after; where the Part 1 block coder's time goes and one measured attempt that was dropped.
- `examples/decoder_perf.rs`: a trailing `once` argument hashes the samples of the first timed round only, so the process's cycle / instruction counters and a sampled profile measure the decoder alone.
- Test `ht::tests::packed_decoder_matches_the_per_sample_transcription`: 6000 blocks (own-encoder segments of every shape with and without refinement, damaged, truncated and cross-wired segments, noise; causal and not) through the packed decoder and through the per-sample transcription of clause 7 — the same samples, plane counts and `Nb`, or an error from both.

### Added

- Exif and XMP in JP2 / JPH files, both directions. A top-level `uuid` box (T.800 §I.7.2) with the XMP identifier `BE7ACFCB-97A9-42E8-9C71-999491E3AFAC` (XMP Specification Part 3 §1.1.4, Table 8) holds the UTF-8 packet verbatim; one with the 16 ASCII bytes `JpgTiffExif->JP2` holds an Exif block starting at its TIFF header. `decode` fills `Metadata::exif` / `Metadata::xmp` (wherever the box sits — before or after the codestream, 32-bit, `XLBox` or open-ended length; first box of an identifier wins; an Exif identifier over bytes that are no TIFF structure is an unknown box; an `Exif\0\0` code in front of the TIFF header is tolerated), `info` sets `has_exif` / `has_xmp`, and `encode` writes both boxes between the JP2 Header and the codestream from the image's metadata. The three staged files written end to end by independent producers decode to their expected payloads and pixels exactly, and re-wrapping their codestreams with the extracted payloads reproduces each file byte for byte.
- `jp2::parse_jp2` retains the vendor-information boxes of §I.7: `Jp2Container::uuid_boxes` (`UuidBox { id, data_offset, data_len }`), `xml_boxes` (`XmlBox`, §I.7.1) and `uuid_info` (`UuidInfo { uuids, location }` — the `uinf` superbox with its `ulst` list and `url ` Data Entry URL, §I.7.3), with `Jp2Container::exif` / `xmp` and the constants `UUID_EXIF` / `UUID_XMP`. Payloads are referenced by offset, never copied; each list is capped at `MAX_VENDOR_BOXES` (1024) and a malformed `uinf` is ignored, as §I.7 lets a reader ignore all of them.
- `jp2::Jp2WriteOptions::{exif, xmp, uuid_boxes, xml_boxes, uuid_info}` (+ `with_*`): `write_jp2` emits the boxes after the JP2 Header. Inputs are checked before anything is written: an Exif block must open with a TIFF header (a leading `Exif\0\0` is dropped) and an XMP packet must be UTF-8 (`InvalidData`); a payload past `MAX_VENDOR_PAYLOAD` (what a 32-bit `LBox` frames), more than 65 535 UUIDs in a list, are `LimitExceeded`; a URL with an interior NUL is `InvalidData`.
- Registry path: the demuxer puts the ICC profile, the Exif block and the XMP packet on the stream as `icc` / `exif` / `xmp` blobs, every other `uuid` box as a `jpeg2000-uuid` blob (ID + DATA) and every `xml ` box as a `jpeg2000-xml` blob; the decoder attaches the well-known three to the frame and to its parameters; `Jpeg2000Image::from_video_frame` reads them back (a frame blob refines the stream's); the encoder embeds them with `container = jp2` and reports them in `output_params()`; the `jp2` muxer builds the ICC `colr`, the Exif / XMP `uuid` boxes and the custom boxes from the stream's blobs when it wraps a bare codestream.
- JP2 Resolution box (T.800 §I.5.3.7) on the contract API: `ImageInfo::resolution`, `EncodeOptions::resolution` / `with_resolution` (written into the JP2 / JPH header by `encode`), and `jp2::GridResolution::from_points_per_metre` / `from_dpi` / `vertical_dpi` / `horizontal_dpi` — a value the six fields can express is stored exactly (300 dpi is `15000 / 127 × 10²`), any other to about one part in a million.
- Fuzz target `jp2_metadata`: arbitrary box runs appended to a valid file — every retained box in bounds, `info` / `decode` agreeing with the parse, and write → parse of the parsed vendor content reproducing it.

### Fixed

- Premultiplied opacity (T.800 §I.5.3.6, Table I.16 `Typ = 2`): `decode` returned the colour samples as stored — multiplied by the opacity, Equation I-5 — under layouts whose opacity is straight. The division is now undone on the colour channels the Channel Definition names (`round(Sp × max / α)`, clipped; `0` where `α = 0`), and a palette with a premultiplied opacity column expands to `Rgba`. `jp2::decode_jp2` keeps returning the stored samples.

- A Colour Specification box of a method the reader does not know is ignored entirely (T.800 §I.5.3.3) instead of counting as the file's first: `info` / `decode` take the colour from the first box of a known method.

### Changed

- `t1::CodeBlock::was_newly_significant` answers the same after `cleanup_encode` as after `cleanup_pass`: a sample the cleanup pass made significant counts until the next significance pass starts (the encoder-side cleanup used not to mark it). Within the §D.3 pass order nothing reads the flag in between, so codestreams are unaffected; a magnitude refinement pass called directly after a cleanup pass now skips those samples on both sides alike.
- The framework demuxer no longer reports `("icc", "present")` in `metadata()`: the profile itself is on the stream's blobs.

- `PLM` (T.800 §A.7.2, packet lengths in the main header), both directions. `EncodeOptions::plm` / `with_plm` (registry key `plm`) emits the `(Nplm, Iplm…)` series for every tile-part in `Zplm`-indexed segments; a tile-part whose lengths need more than the 8-bit `Nplm` can count makes the encode an error, as the marker "shall not be used" there. The decoder gathers the series (runs may continue in the next segment; a segment or run ending inside a packet length, a truncated series and a repeated `Zplm` are rejected) and cross-validates it against the walked packets of every tile-part exactly as it does `PLT`; a disagreement is the new `Error::PlmMismatch`. Previously a `PLM` was skipped unread and never written.
- Worker budget: `DecodeOptions::threads` / `with_threads` and `EncodeOptions::threads` / `with_threads`; the framework `Decoder` / `Encoder` adapters take it from `set_execution_context` (`oxideav_core::ExecutionContext`). Serial by default (nothing is spawned at a budget of 1); scoped `std` threads, no new dependency.
- `decode_j2k_with(bytes, &DecodeOptions)`: the depth-level decode (per-component `i32` planes of a raw codestream) under the same options as `decode_with` — limits checked against `SIZ` before allocation, `strict`, `reduce`, `layers` and the worker budget. `examples/decoder_perf.rs` and `examples/encoder_perf.rs` take an optional trailing worker count.
- `examples/perf_suite.rs` (encode + decode timings over synthetic rgb8 / rgb16 / lossy 9-7 / 4K / HTJ2K cases, contract API or registry path, any thread budget) and `examples/corpus_hash.rs` (decoded-sample and codestream hashes over a file corpus plus an encoder option matrix, for comparing two builds).
- Fuzz: `contract` decodes every input a second time under a worker budget of three and requires the serial outcome (planes or error text); `roundtrip_encode` requires a threaded encode to emit the serial bytes and scripts the `plm` option. Builds made under the fuzzing configuration fan work out whatever its size, so small fuzz inputs still exercise the threaded paths.

### Fixed

- `PLT` (and now `PLM`) cross-validation with relocated packet headers: a packet without code-block data occupies no body bytes under `PPM` / `PPT`, and the check attributed packets to tile-parts by where they start — so an empty packet at the very end of a tile-part (or on a tile-part boundary) was counted to the wrong tile-part or to none, and a conforming stream was rejected with `PltMismatch`. This crate's own encoder produced such streams whenever rate control emptied the trailing packets under `plt` + `PackedHeaders::Ppm` / `Ppt` (found by the round-trip fuzz target). A listed tile-part now owns exactly as many packets as its list has entries; a list that leaves a packet out is still rejected.

### Performance

- Block reconstruction (Equations E-6 / E-8): a block whose samples all share one `Nb` — every block decoded to a bit-plane boundary, and every HT block without a refinement pass — picks its case and midpoint offset once and converts row by row into a pre-sized buffer, instead of testing `Nb` and growing the buffer per sample. Same arithmetic per sample.
- HTJ2K block decoder (T.814 §7.1 / §7.3): the MagSgn and VLC byte-streams are imported several bytes at a time into 64-bit windows (stuffing bits removed on import), so a magnitude is one shift and mask and a CxtVLC codeword is matched by one read of a `(context, next seven bits)` table built from Annex C at compile time, instead of bit by bit. A byte §7.1.2 rejects (set stuffing bit, read past the synthesised `0xFF`) and the start of the VLC stream stop the import, and the error is raised when a bit past that point is consumed — the same streams fail, with the same error. The per-quad helpers take the quad's column and row instead of dividing its index back out for every sample (decode and encode).
- Tier-1 (T.800 Annex D) block coder restructured, decode and encode: significance, sign and the two per-plane membership flags of the four samples of a stripe column live in one 64-bit word that also holds the 6 × 3 significance and sign neighbourhood of the column, in an array padded by one column and one stripe on every side. A pass loads one word per column; the Table D.1 label is a 512-entry lookup on nine bits of it, the Tables D.2 / D.3 entry a 256-entry lookup; columns with no candidate sample are skipped on one test, the candidates of the others are taken from a bit mask; the cleanup pass decides run-length mode on the same word; the magnitude refinement pass first queues its samples with their Table D.4 labels, then codes the queue in a loop with no data-dependent branch besides the coder's. One set of kernels serves the MQ decoder, the MQ encoder and the §D.6 raw reader / writer, working on local copies of the coder registers and contexts. The per-coefficient decoded-bit counts (§D.2.1 `Nb`) are no longer kept per sample while the passes follow the §D.3 order: they follow from the number of completed planes and the membership flags; passes called in any other order, or stopped mid-pass, switch to explicit counts with the same results. Codestreams and decoded samples are bit-identical (conformance corpus, fixtures, fuzz corpus and the encoder option matrix hashed before and after, at one and four workers).
- `examples/perf_suite.rs`: 1 MP lossy (`rgb8-1024-lossy97`, plain and HTJ2K) and 12 MP (`rgb8-12mp-lossless`, `rgb8-12mp-lossy97`, `rgb16-12mp-lossless`) cases; `--case =NAME` selects one case exactly.
- MQ decoder: the code register is 64 bits wide — the §C.3.1 `C` in the upper half, bytes read ahead of the Figure C.19 schedule below it — so one refill covers up to five bytes of renormalization instead of one. Only bytes that follow a non-`0xFF` byte are read ahead (they are a plain continuation of the bit string); the byte after a `0xFF` (stuffed bit or marker) is still read exactly when BYTEIN reads it, and nothing is read past the end of the segment, so every decision, `byte_pointer()` and `synthetic_fill_used()` are unchanged (the step-by-step flowchart test now compares against an independent 32-bit transcription of Figures C.15 – C.20).
- MQ coder, both directions: the byte-level renormalization path takes and returns the registers by value, and both successors of a context sit in one table word read with a single load whose address depends on the context alone. A coding loop that works on a local copy of the coder (as the Tier-1 passes now do) keeps `A`, `C` and `CT` in registers between decisions.
- MQ coder: a context is one word holding `Qe`, the MPS sense and the Table C.2 index, stepped through a table of whole next-context words (`MqContext::with_state` builds one; `index()` / `mps()` read it back). The coding step reads the probability estimate with the context instead of through a second table read that depended on the first. Decode is 3 – 11 % faster on the MQ-coded cases at 1 and 8 workers (1024² RGB8 lossless 152 → 138 ms, RGB16 379 → 352 ms, serial), encode 1 – 5 % (within the run-to-run noise); codestream bytes and decoded samples are unchanged. Measured and dropped: an early exit from DECODE / ENCODE when the interval stays normalized (7 % / 13 % slower), and skipping empty stripe columns in the significance / refinement passes (3 % slower on textured images).
- Tier-1 runs code-blocks concurrently under the worker budget, in both directions, and the wavelet transform shares out its rows and column strips. Block results are folded back in block order, so codestreams are byte-identical and decoded samples identical at every thread count, rate-controlled encodes included (`tests/thread_budget.rs`).
- HTJ2K: the §7.3.5 CxtVLC codeword match is a direct table read instead of a scan over the Annex C table per imported bit (decode), and the encoder's codeword choice is computed once per `(table, context, pattern)` key. HT block decode of a 1024² RGB image drops about 9×, HT encode about 2×.
- Decoder reconstruction (Equations E-6 / E-8) works a block at a time: the `r · 2^(Mb − Nb)` offsets are computed once per distinct shift instead of through `exp2` per coefficient, and blocks land in the coefficient surface row by row.
- Wavelet transform, both directions and both kernels: rows and columns are lifted in place with the Equation F-4 mirror applied to the two boundary neighbours instead of building an extended copy per row and per column, and the column filters work a row at a time inside 256-column strips (cache-resident, auto-vectorised) rather than gathering each column through the whole plane. Under a worker budget the rows and the strips are shared out. Sample for sample the arithmetic is that of the 1-D procedures (pinned bit for bit against them, 5-3 and 9-7).
- MQ coder: DECODE and ENCODE evaluate the conditional-exchange flowcharts as one selection and renormalize with a single shift per run of bits inside a byte (the bit-at-a-time loop remains only across byte boundaries). The Table C.2 row is read as one packed word from a table padded to every `u8` index (no bounds check in the inner step).
- Tier-1 forward passes run on the packed neighbour-state word like the decode passes (no per-coefficient snapshot / write-back, the §D.7 clip hoisted, the run-length eligibility of a stripe column is one OR over its four states).
- Encoder rate bookkeeping: the per-pass truncation length is computed from the coder registers and its last byte instead of flushing a clone of the whole codeword, and the per-pass distortion sum takes an exact integer lane.
- Rate control no longer re-encodes truncated code-blocks: the exactly terminated codeword at every pass boundary (the bytes already final plus the termination tail — FLUSH, the predictable procedure or the raw-segment finish) is captured while the block is coded, so the final assembly and every PSNR-search probe splice it instead of running Tier-1 again up to the truncation pass. Debug builds still re-code each truncated block and assert the spliced bytes equal it. The per-block coefficient copies kept for that re-encode are gone from release builds.
- Encoder front end: components are extracted, transformed and split from the packed input concurrently under the budget; the sub-band split walks rows instead of dispatching per sample, and the 9-7 path no longer quantises the LL band it is about to discard at every level.
- Decoder back end: a tile that covers a whole component hands its plane over instead of being copied into a second, zero-filled one (one image-sized allocation less on single-tile streams); 2D_INTERLEAVE runs row by row and the packed output layout is written pixel by pixel, both shared out under the budget.
- HTJ2K MagSgn bits are imported / exported a byte's worth at a time.
- Encoder block jobs no longer hand their coefficient copies back to the collector (they were kept alive for the whole tile), so encoder peak memory is back below the pre-threading level.
- The wavelet fan-out scales with the lattice: a level gets one worker per 32 768 samples (at most the budget), so the small levels of the cascade no longer spawn a full set of threads each.
- Fan-out robustness: a thread the host declines to create is one worker fewer instead of a panic (the calling thread works through the wavelet runs itself and, with no worker at all, codes the blocks in place), and no fan-out uses more than 256 workers whatever the budget.
- Tiles run concurrently in both directions (each with its share of the budget for its own blocks and transforms) and are folded back in tile order — block ordinals, and with them the rate allocation, are assigned exactly as on one worker. Work that is too small to share is not shared: block coding fans out only past ~2 kB of coded data (decode) or 8192 samples (encode) per worker, so a picture cut into small tiles no longer spawns threads per tile (a 1024² image in 16×16 tiles decoded 4× *slower* on 8 workers than on one before this; it is now 5× faster).
- In-order result hand-back keeps the workers within a window of twice their number past the consumer, so finished tiles / blocks waiting for their turn stay bounded; a panicking worker releases the others instead of leaving them waiting.

## [0.0.19](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.18...v0.0.19) - 2026-11-07

### Fixed

- fixup for #27: keep the % 2 tests as written (untyped literal width cannot take is_multiple_of; clippy flagged only the % 5 test)
- fixup for #27: surface test origins inside the i32 IDWT domain + clippy is_multiple_of
- fixup for #27: rustfmt (edition-2024 import order in surface.rs) + CHANGELOG entry

### Other

- Decode image grids anchored at or above 2^31 (Table A.9 origins up to 2^32 - 1)
- Merge master into #27: keep master's Tier-1 passes, port the coefficient-surface reconstruction
- Revert "Specialize Tier-1 decoded counts for validated Annex D schedules"
- Revert "Use ceiling division in the validated sequence debug contract"
- API hygiene: non_exhaustive codestream/JP2 records + encoder option enums, ComponentOverride builder
- Use ceiling division in the validated sequence debug contract
- Specialize Tier-1 decoded counts for validated Annex D schedules
- Release f64 component planes before decoding the next component
- Preserve the qualified independent reconstruction regressions
- Integrate the existing inverse-DWT scratch reuse
- Integrate compact Tier-1 state with reusable component reconstruction
- Validate all coefficient bands before allocating buffers
- Keep compact imported coefficient arrays tightly allocated
- Release reconstructed bands as inverse wavelet synthesis advances
- Pack Tier-1 coefficient flags and decoded counts into block state
- Reconstruct completed blocks into component coefficient storage
- Reject unconsumed component block accumulators
- Decode and reconstruct one tile component at a time
- Select Tier-1 contexts directly from packed neighbour states
- Release decoded block buffers before tile reconstruction
- Cache Tier-1 neighbour states in packed pass flags
- Reuse inverse 9/7 wavelet scratch buffers

### Changed

- API hygiene: `TilePartMarker`, `J2kHeader`, `TilePart`, `J2kCodestream`, `DecodedComponent`, `DecodedImage`, `EncodeKernel`, `TilePartSplit`, `PackedHeaders`, `ComponentOverride`, `Jp2Header`, `Jp2Container` and `Jp2WriteOptions` are now `#[non_exhaustive]`. The marker-segment and box mirrors (`Siz`, `Cod`, `Coc`, `Qcd`, `Qcc`, `Poc`, `PocProgression`, `Rgn`, `Plt`, `Ppt`, `Sot`, `Ftyp`, `Ihdr`, `Colr`, ...), the code enums that already carry a `Reserved` catch-all (`ProgressionOrder`, `WaveletTransform`, `QuantizationStyle`, `ColrMethod`, `EnumCs`), `CmapMapping` and the plain rectangle `RoiRegion` stay exhaustive.

### Added

- `ComponentOverride::new(component)` plus `with_decomposition_levels` / `with_code_block_exp` / `with_precincts` / `with_kernel`.
- `Jp2WriteOptions::with_colour` / `with_palette` / `with_component_mapping` / `with_channel_definitions` / `with_resolution` / `with_colourspace_unknown`.

### Fixed

- Image-grid origins at or above 2^31 (Table A.9 allows `XOsiz` / `YOsiz` / `XTOsiz` / `YTOsiz` up to `2^32 − 1`): the inverse and forward DWT took resolution-level origins as truncating `trx0 as i32` casts, so `i0 + len` and the 9-7 `2·⌊i0/2⌋` extension bounds overflowed (a debug-build panic, wrapped index ranges in release) once a level origin sat near `i32::MAX` or below `i32::MIN + 4`. The filters now work on the parity-equivalent range `[i0 mod 2, i0 mod 2 + len)` — §F.3.6–§F.4 depend on the origin only through its parity — and callers pass `dwt::origin_parity`; inverted or oversized ranges are errors.
- Precinct / code-block cell edges that reach exactly `2^32` (e.g. a level at `0xFFFF_FF00` with `PP = 15`) wrapped to `0` in the §B.6 / §B.7 enumeration (`checked_shl` does not detect shifted-out bits), emptying the precinct so the tile decoded as flat DC. They now saturate.
- `ceil(Xsiz / XRsiz)` and `ceil((Xsiz − XTOsiz) / XTsiz)` no longer form `a + b − 1` in `u32`, and Equation B-4's `XTsiz + XTOsiz > XOsiz` is checked in `u64`: grids ending at `2^32 − 1` with sub-sampling, a whole-grid tile `XTsiz = 2^32 − 1`, and a tile `XTsiz = Xsiz` anchored at `XTOsiz = XOsiz ≥ 2^31` were rejected as malformed.
- A component plane too large to address (e.g. `Xsiz = Ysiz = 2^32 − 1` in one tile) returns `Error::LimitExceeded` instead of an allocation panic.
- Fuzz harnesses `decode_j2k` / `decode_variants` / `decode_jp2` cap the image area (`Xsiz − XOsiz` × `Ysiz − YOsiz`) instead of the reference-grid extent, so small images at large origins are reachable.

### Performance

- Decode scatters each finished code-block straight into a per-component coefficient surface (validated before any allocation, one owned buffer per sub-band) and reuses a single Annex D work block, instead of keeping every decoded block alive until the component's IDWT; synthesis moves LL into the carry and frees each level's high bands as soon as they are consumed. Output is unchanged; peak memory on large images drops substantially (#27, thanks @Streetblock).

## [0.0.18](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.17...v0.0.18) - 2026-10-24

### Fixed

- fixup for #28: CHANGELOG entry
- fixup for #25: rustfmt (edition-2024 import order in the test) + CHANGELOG entry
- fixup for #24: CHANGELOG entry
- fixup for #23: port the test-only readers of the removed fields + rustfmt + CHANGELOG
- fixup for #22: CHANGELOG entry
- fixup for #21: CHANGELOG entry
- fixup for #20: rustfmt + CHANGELOG entry
- fixup for #19: rustfmt + CHANGELOG entry
- fixup for #18: rustfmt + CHANGELOG entry
- fixup for #17: rustfmt (edition-2024 import order in the example) + CHANGELOG entry

### Other

- inline MQ DECODE into the Tier-1 passes, decode passes on the packed state word
- *(decode)* convert completed 9/7 planes to f32
- Reject unconsumed component block accumulators
- Decode and reconstruct one tile component at a time
- Release decoded block buffers before tile reconstruction
- Index reversible DWT neighbours directly
- Keep compact imported coefficient arrays tightly allocated
- Pack Tier-1 coefficient flags and decoded counts into block state
- Select Tier-1 contexts directly from packed neighbour states
- Cache Tier-1 neighbour states in packed pass flags
- Read interior Tier-1 neighbours using row offsets
- Reuse inverse 9/7 wavelet scratch buffers
- Skip redundant neighbour reads in MQ refinement decoding
- Skip redundant neighbour reads in MQ refinement encoding
- Fix HT MEL termination at the VLC interface
- honor target byte budgets at final terminations
- Avoid quadratic decoded-bit scans during reassembly
- edition 2024, MSRV 1.95

- Tier-1 decode: `MqDecoder::decode` is force-inlined into the pass loops (its state stays in registers across decisions), and the significance-propagation, magnitude-refinement and cleanup decode passes test and update each coefficient's packed state word directly, with the §D.7 vertically-causal clip hoisted to a per-stripe mask, instead of rebuilding a `Coefficient` snapshot and re-deriving the stripe-clipped state per sample. Decisions, contexts and reconstructions are unchanged (new encoder ↔ decoder pass-by-pass state test, both causal modes). 3840×2160 RGB8: −11.4 % (5/3) / −12.2 % (9/7) instructions retired, −4.1 % / −1.0 % cycles (#26)
- Each completed 9/7 component plane is narrowed to the `f32` Annex G consumes as soon as its inverse DWT finishes, so no finished `f64` plane outlives its component; same scalar cast, output bit-identical. 3840×2160 RGB8 9/7 peak RSS 767 → 637 MB (#28, @Streetblock)
- Tile decode runs tier-1 → reassembly → inverse DWT one component at a time, so only one component's decoded code-blocks are alive at once, and hands the reconstructed planes to the output by move instead of cloning; an accumulator left over for an unplanned component is now rejected (`InvalidPacketHeader`) instead of being dropped silently. 3840×2160 RGB8 peak RSS: 5/3 626 → 370 MB, 9/7 952 → 767 MB (#25, @Streetblock)
- Inverse 5/3 DWT (§F.3.8.1 Equations F-5 / F-6) indexes the two lifting neighbours directly and reflects only the two endpoints per Equation F-4, instead of evaluating the periodic-symmetric-extension index for every tap; rows are filtered in place. Checked against the closed-form extension for origins −7..7, lengths 1..129 (#24, @Streetblock)
- Tier-1 code-block state is packed: one `u32` of magnitudes plus one `u32` of coding state per coefficient (own σ / sign / refined flags, the two per-plane pass flags, a 15-bit decoded-plane count with a full-width fallback, and the eight Figure D.2 neighbour significances with the four cardinal signs), published incrementally when a coefficient becomes significant; Table D.1 / D.3 context labels are selected from compile-time tables built from the crate's own label functions, which stay as the test oracle (exhaustive 65 536-state equivalence). Neighbour snapshots become test-only (#23, @Streetblock)
- Tier-1 neighbour snapshot reads the eight Figure D.2 neighbours of an interior coefficient through three row offsets, keeping the clipped offset walk for edge coefficients (exhaustive mask tests against the offset walk) (#22, @Streetblock)
- Inverse 9/7 DWT reuses one extension scratch buffer across the rows and columns of a sub-band pass and filters rows in place instead of copying each row first; the lifting arithmetic is untouched (f64 output bit-identical) (#21, @Streetblock)
- Tier-1 magnitude refinement (encoder and decoder) skips the neighbour read for coefficients already refined once — Table D.4 assigns them context 16 regardless of neighbourhood — leaving the codeword bit-exact (golden bytes pinned); `examples/decoder_perf.rs` now times `decode_j2k` on a codestream file and `examples/encoder_perf.rs` times the lossless encoder on a generated image (#20, @Streetblock)
- HT (T.814) encoder: the MEL byte-stream is terminated the way Annex F.4 `termMELandVLCPackers` does — the partial last byte is zero-padded and a trailing complete 0xFF is followed by a zero byte — instead of one-padding, so the MEL/VLC interface can no longer form an `0xFF 0x90..0xFF` pair inside the HT cleanup segment (§7.1.1 forbids it; OpenJPEG rejected such streams with "Incorrect MEL segment sequence") (#19, @Streetblock)
- Rate control honours `target_bytes` at final code-block terminations: the λ-search probes now use each pass's actual terminated length (`truncation_rates`, with a predictable-termination size computed from the MQ registers alone) instead of the capped packet-prefix rate, so a budget-constrained stream can no longer come out larger than the budget when the truncated blocks are re-encoded exactly (4×4 bypass+predictable fixture: 90-byte budget returned 91 bytes, now 86) (#18, @Streetblock)
- Reassembly resolves each code-block's uniform-`Nb` fallback once per block instead of rescanning `decoded_bits` for every coefficient (O(B) instead of O(B²) per block); `examples/decoder_perf.rs` benchmark (#17, @Streetblock)
- edition 2024, MSRV 1.95

## [0.0.17](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.16...v0.0.17) - 2026-10-05

### Other

- framework containers — `jpeg2000` (bare codestream) and `jp2` (JP2 / JPH) demuxer + muxer behind register_containers
- README in the contract's section order (standalone use, framework use, layouts, options, metadata and colour, limits, then the T.800 / T.814 specifics); CHANGELOG Added / Changed / Deprecated
- contract gate — tests/contract_api.rs pins the layout derivation and lossless round trips, `contract` fuzz target, standalone clippy on CI
- image-crate API contract — probe / info / decode / encode root vocabulary, Jpeg2000Image with component-set → layout derivation, Jpeg2000Error, DecodeOptions, EncodeOptions (was EncodeParams), registry frame bridge
- hide internal pub surface from rustdoc/semver (fleet rule 2026-09-01)

### Added

- Framework containers (`oxideav_jpeg2000::container`, `registry`
  feature): `jpeg2000` (bare codestream, `.j2k` / `.j2c`) and `jp2`
  (JP2 / JPH file, `.jp2` / `.jph`), each with a probe, a demuxer and a
  muxer, so `ctx.containers.probe_input` → `open_demuxer` →
  `first_decoder` opens JPEG 2000 files through the registry
  (`oxideav-image`). The demuxer declares the Layer 1 stream (native
  `pixel_format`, `Pal8` palette in `extradata`, `color_signal` only
  from a JP2 `colr`, `("icc", "present")` metadata), opens layouts
  with no contract format as `pixel_format = None`; the muxers write
  the encoder's packet bare or JP2-wrapped by container name. New
  `demux` fuzz target.

### Changed

- `register_containers` now installs the containers above; the `jp2` /
  `jph` extensions resolve to the `jp2` container (previously every
  extension named the codec id, which no demuxer answered).

- The image-crate API contract (`IMAGE_CRATE_API`) at the crate root:
  `probe`, `info -> ImageInfo`, `decode` / `decode_with(&DecodeOptions)`
  -> `Jpeg2000Image`, `decode_rgb8` / `decode_rgba8`, `decode_from`,
  `encode(&Jpeg2000Image, &EncodeOptions)`, `encode_rgb8` /
  `encode_rgba8`, `encode_to`; types `Jpeg2000Image` (alias `J2kImage`:
  `width, height, format, planes, color, metadata, palette, bit_depth`),
  `Jpeg2000PixelFormat` (= `PixelFormat`, alias `J2kPixelFormat`; packed
  gray / gray+alpha / RGB / RGBA at 8 and 16 bits, `Gray10Le` /
  `Gray12Le`, `Pal8`, the planar `Yuv*` / `Yuva*` 4:4:4 / 4:2:2 / 4:2:0
  / 4:4:0 / 4:1:1 families), `Plane`, `ColorInfo`, `ColorRange`,
  `Metadata`, `Palette`, `RgbImage`, `RgbaImage`, `ImageInfo`,
  `DecodeOptions` (limits, `strict`, `reduce`, `layers`), `Container`.
- JP2 colour on the image: enumerated sRGB / greyscale / sYCC and T.814
  parameterized `colr` boxes map to H.273 code points, ICC profiles land
  on `Metadata.icc`; JP2 palettes with ≤ 256 entries of ≤ 8-bit columns
  decode as `Pal8` + `Palette` and encode back to `pclr` + `cmap`.
- Registry: `make_encoder` / `Jpeg2000Encoder` exported at the root,
  `From<Jpeg2000Image> for VideoFrame`, `Jpeg2000Image::from_video_frame`
  + `TryFrom<(&VideoFrame, &CodecParameters)>`, every
  `Jpeg2000PixelFormat` on the encoder (planar YCbCr, `Ya8`, …), the
  significant-bits / colour-signal / palette side-channels on decoded
  frames, decoder options `reduce` / `layers` / `strict`, framework
  `DecoderLimits` tightening the standalone limits, `.jp2` / `.jph`
  extension hints, a `CodecOptionsStruct` schema for the encoder keys.
- `tests/contract_api.rs` (layout derivation on every fixture against
  the depth API, lossless round trips over every layout, limits /
  strict / reduce / layers, colour and ICC through the JP2 header,
  hostile prefixes) and the `contract` fuzz target (`probe` / `info` /
  `decode` / `decode_with`); CI `ci-standalone` now also runs clippy.
- `Cargo.toml` excludes `/tests` and `/fuzz` from the published crate.

### Changed

- `Error` is now the alias of `Jpeg2000Error`, which gains the contract
  variants `InvalidData(String)`, `Unsupported(String)`,
  `LimitExceeded(String)` and `Io(std::io::Error)` (+ `From<io::Error>`,
  `source()`), is `#[non_exhaustive]` and no longer derives `Clone` /
  `Copy` / `PartialEq` / `Eq`; match on variants or `Display`.
- `encode::EncodeParams` is renamed `EncodeOptions` (re-exported at the
  root), `#[non_exhaustive]` with `with_*` builders, and gains
  `container: Container` (JP2 by default for the contract `encode`;
  the registry encoder keeps `j2k` as its default); `mct` is now
  `Option<bool>` (`None` = automatic: on for the RGB layouts through
  `encode`, `false` through the plane-level `encode_j2k` family).
- The registry decoder emits the native layout with side-channels
  (planar YCbCr for chroma-sub-sampled codestreams, `Pal8` + palette
  for palettized JP2 files) instead of only packed Gray / RGB / RGBA.
- Hostile-input fixes found by the new fuzz target: a `SIZ` with
  `XOsiz > Xsiz` underflowed the strict `ihdr` cross-check; the
  working-set estimate overflowed `u64` on `2^32`-sized components.

### Deprecated

- `decode_jpeg2000` → `decode` / `decode_rgb8`; `encode_jpeg2000` →
  `encode_rgb8` / `encode` (note the JP2 default container — pass
  `Container::J2k` for a bare codestream); `looks_like_jp2` → `probe`
  (+ `info().jp2`); `encode::EncodeParams` → `EncodeOptions`. All stay
  as thin wrappers for one release.

## [0.0.16](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.15...v0.0.16) - 2026-08-30

### Other

- fuzz find — a quality-layer cut is a §D.4.3 length estimate, not a §D.4.2 termination; §D.5 symbols stop flagging deliberate layer truncation
- §A.9.2 COM on encode; registry Encoder honours CodecParameters — ten packed pixel formats, bit_rate budget, CodecOptions coding shape, JP2 container
- JP2 / JPH writer — Annex I boxes from SIZ + caller colour / palette / channel / resolution description, JPH brand for HT codestreams; MCT over any plane count ≥ 3
- spell the PSNR-floor validity check without a negated partial-order comparison (clippy neg_cmp_op_on_partial_ord)
- PCRD PSNR floor — target_psnr bisects the J-13 slope threshold on the decoded reconstruction
- emit the §A.7.3 PLT and §A.7.1 TLM pointer markers on encode — Iplt spans from the SOP, Ptlm = Psot precomputed per tile-part
- encode the remaining Table A.19 styles — context reset, §D.7 vertically causal contexts, §D.4.2 predictable termination, §D.5 segmentation symbols
- compute the §7.3.2 magnitude exponent in u64 — a corrupt MagSgn μ near the lane top overflowed 2μ−1
- reject magnitude budgets past the 31-bit lane — Equation E-2's Mb=37 extreme overflowed the tier-1 shifts
- fuzz-depth round — structure-aware encoder round-trip harness finds a §D.6 bypass segment-attribution defect
- pin the MIXED search edges — walker-level divergence backtracks to the T.800 lane via MixedChoices::advance, full A.3.2/A.4 style-byte matrix under every CAP class
- MIXED through the Annex I container route — JP2-wrapped conformance stream matches the raw-codestream decode; the interleaved entry point's signed-channel contract pinned
- README — MIXED-set decode + emission documented, Not-yet-implemented entry retired; fuzz decode_j2k doc covers the A.4 lane search (6-min seeded session clean)
- MIXED-set encoder — EncodeParams::ht_mixed codes every block both ways and keeps the HT lane inside a throughput budget; conformant Ccap15/SPcod signalling, A.4 headroom, round-trips bit-exact with a re-signalling probe pinning both lanes
- decode the T.814 MIXED set end-to-end — per-block lane search wired through the tile driver, A.4-NOTE trial tier-1 with Annex D fallback; the three 15444-4 Ed.4 hm conformance streams decode, cross-validated byte-exact on their losslessly shared components
- T.814 A.4 MIXED-set tier-2 — dual-hypothesis packet-header parse (K(T.800)=1 vs the B.2 set-T partition), A.4/B.3 refutations on shared bytes, depth-first choice log for genuine straddles, writer-side A.4 headroom
- T.814 A.3.2 CAP-driven HT signalling — Ccap15 classifies HTONLY / HTDECLARED / MIXED-permitted, strict HTONLY signalling routes all blocks to HT, CPF / CRG markers accepted
- fuzz the end-to-end JP2 file decode — new decode_jp2 target covering the Annex I box surface, palette application and cdef reorder
- exploit TLM / PLT pointer markers — T.800 A.7.1/A.7.3 lengths cross-validated against the walked tile-parts and packets; corrupted pointers rejected
- record the HT unaligned-tile sweep + reduced-resolution pinning
- HT-lane sweep of the precinct-unaligned shapes — 80 whole-codestream cases byte-exact, reduced-resolution r1/r2 pinned on 240 cases across both lanes
- fix two precinct-unaligned-tile decode bugs found by a 400-case black-box sweep — position-order partial-first-precinct keys on the tile edge (B.12.1.3-5), precinct anchor projects the B.6 resolution-level cell
- mixed HT / Annex D lanes at tile granularity — T.814 8.2 HTDECLARED across a multi-tile grid via first-tile-part COD overrides, bit-exact both orientations
- T.800 A.4.2 tile-part interleaving — round-robin cross-tile orderings decode bit-exact; TPsot order / TNsot count faults rejected
- complete the T.800 Annex I jp2h box surface — pclr / cmap / cdef / res parse, decode_jp2 applies palette expansion + channel ordering byte-exact vs black-box reference decodes
- Mark internal codec plumbing #[doc(hidden)]
- pin reduced-resolution decode through the HT lane — multi-tile r1 and offset-anchored r2 byte-exact vs the black-box HT decoder
- layer-limited decode — decode_j2k_layers(bytes, max_layers), byte-exact at every layer prefix
- ISO/IEC 15444-4 §B.2.3 reduced-resolution decode — decode_j2k_reduced(bytes, discard_levels)
- ISO/IEC 15444-4-style conformance corpus — SIZ offsets, layer tile-parts, PLT/TLM, MCT-off, signed/deep depths, sub-sampling, JP2
- whole-codestream HTJ2K depth — multi-tile, SIZ offsets, tile-part R/RC chains, TLM, PCRL, 16-bit pinned bit-exact on real HT codestreams
- pin the 9-7 path byte-exact against a second independent reference — the ±1 was inter-reference rounding latitude
- reject PPx/PPy = 0 above r = 0 (T.800 §B.6 / Table A.21) — new Error::InvalidPrecinctSize
- §D.4.2 predictable termination is an encoder-side flush contract — drop the invented decode-time landing check
- per-component Table A.19 code-block style — T.814 HTDECLARED HT/Annex-D component mix decodes
- decode_j2k fuzz harness + two HT MagSgn shift-overflow fixes + MULTIHT allocation bound
- MULTIHT edge-shape coverage — placeholder/skip-set/split-refinement header round-trips + hand-assembled skip-set codestream
- T.814 MULTIHT + placeholder-pass HT decode (§B.1/§B.3) + MULTIHT encode via quality layers
- fix T.814 §7.3.4/§7.3.6 first-line-pair u2-bit interleave — resolves the known HT decode divergence
- T.814 Annex D JPH file format (brand, colr exemption, METH 3/5)
- HT + Annex H ROI composition (T.814 §A.5) + sub-sampling/COC coverage
- T.814 HTJ2K codestream assembly on encode (CAP + SPcod bit 6)
- T.814 §7.4/§7.5 HT refinement forward passes + §B.2 segment split
- Annex H Maxshift region of interest on encode (RGN)
- §A.7.4 / §A.7.5 packed packet headers on encode (PPM / PPT)
- add CI / crates.io / docs.rs / MIT-license badges
- README — round-388 encoder surface (sub-sampling, deep input, framing, POC, tile-parts, COC/QCC, HT cleanup encoder)
- HTJ2K forward block coder — T.814 §7.3 cleanup-pass encoder
- §A.6.2 / §A.6.5 per-component COC / QCC overrides on encode
- §A.6.6 POC emission (progression-order changes on encode)
- §A.4.2 multi-tile-part emission (TPsot > 0)
- drop stray debug fixture committed by mistake
- §B.2 component sub-sampling on encode (SIZ XRsiz / YRsiz)
- >8-bit input on encode (encode_j2k_u16, 1..=16-bit Ssiz)
- §A.8.1 SOP / §A.8.2 EPH packet framing on encode

### Added

- **Encoder: the remaining Table A.19 code-block styles** —
  `EncodeParams::reset_probabilities` (bit 1, Table D.7 context reset
  at every pass end), `vertically_causal` (bit 3, §D.7 context
  formation), `predictable_termination` (bit 4, the §D.4.2
  reproducible MQ termination through `MqEncoder::flush_predictable`
  plus the §D.6 alternating-fill raw padding of
  `RawBitWriter::finish_predictable`) and `segmentation_symbols`
  (bit 5, the §D.5 `0xA` UNIFORM-context symbol after each cleanup
  pass via `t1::encode_segmentation_symbol`). All six Annex D bits
  compose with each other, quality layers and PCRD; round-trip
  bit-exact through this crate's decoder and byte-identical through
  an opaque black-box decoder. The T.814 lanes reject them together
  with the other Annex D styles.
- **Encoder: `PLT` / `TLM` pointer markers** — `EncodeParams::plt`
  emits §A.7.3 packet-length lists in every tile-part header (Table
  A.36 `Iplt` — SOP + header + EPH + data in-stream, SOP + data under
  PPM / PPT relocation — cut into `Zplt`-indexed segments on completed
  entries) and `EncodeParams::tlm` a main-header §A.7.1 `TLM` series
  (`ST = 1` up to 255 tiles, `ST = 2` beyond, `SP = 1`, `Ptlm = Psot`)
  computed before emission. Both satisfy this crate's own pointer
  cross-validation across framings, relocations, tile-part splits,
  styles, PCRD, ROI and the HT lanes; an opaque-encoder SOP + EPH +
  PLT + TLM tiled stream is vendored as a decode fixture pinning that
  the `Iplt` span starts at the SOP.

- **Encoder: PCRD PSNR floor** — `EncodeParams::target_psnr` (dB)
  bisects the same Equation J-13 slope threshold as `target_bytes`
  towards the smallest stream whose *decoded* PSNR (this crate's own
  decoder on each exactly-assembled candidate, all components, in the
  input sample domain) still reaches the floor; a floor the quantiser
  cannot reach yields the full-rate stream. Mutually exclusive with
  `target_bytes`; rejected by the HT lanes like the byte budget.

- **JP2 / JPH writer** — `jp2::write_jp2(codestream, &Jp2WriteOptions)`
  wraps a codestream into a T.800 Annex I JP2 file (Signature, File
  Type, JP2 Header — `ihdr` derived from `SIZ` with `bpcc` when the
  component depths differ, `colr` enumerated / restricted-ICC, `pclr`
  + `cmap`, `cdef`, `res` with `resc` / `resd` — and the Contiguous
  Codestream box), or a T.814 Annex D **JPH** file (`'jph '` brand,
  optional `colr` under `UnkC`, the Table D.1 Any-ICC and
  parameterized colour methods) when `Rsiz` signals HTJ2K; the writer
  re-parses its own output. `Jp2WriteOptions::for_components` gives
  the conventional greyscale / sRGB (+ opacity `cdef`) header and
  `encode::encode_jp2` / `encode_jp2_with` / `encode_jp2_u16` go from
  planes to a file. Opaque decoders reproduce every shape byte-exactly
  (greyscale, RGB, RGBA and grey + alpha with the opacity channel
  honoured, `cdef` BGR reorder, palette expansion, JPH through two HT
  decoders).
- **Encoder: MCT with more than three components** — `mct` now applies
  the §G.2 RCT / §G.3 ICT to components 0–2 of any plane count ≥ 3
  (an RGBA image keeps its alpha plane untouched) instead of requiring
  exactly three planes.

- **Encoder: `COM` marker** — `EncodeParams::comment` writes one
  main-header §A.9.2 comment segment (`Rcom = 1`, ASCII text).
- **Registry `Encoder` honours `CodecParameters`** — packed `Gray8` /
  `Rgb24` / `Bgr24` / `Rgba` / `Bgra` and the 16-bit `Gray16Le` /
  `Gray10Le` / `Gray12Le` / `Rgb48Le` / `Rgba64Le` layouts (BGR orders
  re-mapped onto components), `bit_rate` (+ `frame_rate`) as a
  per-frame PCRD budget, and a `CodecOptions` bag (`lossless`,
  `fine_bits`, `psnr`, `target_bytes`, `levels`, `layers`,
  `progression`, `tile`, `ht`, `plt` / `tlm` / `sop` / `eph`,
  `comment`, `container = jp2`). The registry `Decoder` packs 9–16-bit
  images into the matching little-endian formats instead of refusing
  them.

### Fixed

- **Fuzz find (r452 round-trip harness): layer-limited decodes of a
  segmentation-symbol stream without per-pass termination** could
  surface `SegmentationSymbolMismatch` — a quality-layer cut is a
  §D.4.3 *length estimate* mid-segment, so the prefix's tail decisions
  may diverge under the §D.4.1 fill and the §D.5 symbol then flags the
  deliberate truncation as corruption. The mid-span layer-cut rates
  now always use the §C.2.9 FLUSH length (the §D.4.2 predictable
  procedure applies only to real terminations), and the tier-1 driver
  treats a mismatch on the *final* accumulated segment of a block whose
  later-layer contributions were deliberately dropped as the §J.7
  keep-what-decoded truncation artefact; full decodes still surface
  every mismatch.

### Changed

- README encoder section, crate description and module docs rewritten
  to the current encoder surface (all six Table A.19 styles, PLT /
  TLM, PSNR control, COM, JP2 / JPH writer, registry parameters).
- `EncodeParams` no longer derives `Eq` (the PSNR floor is an `f64`);
  `PartialEq` stays.
- Clippy 1.98 `manual_slice_fill` sweep in the tier-1 pass-state
  resets.
- **HTJ2K MIXED-set decode (T.814 §8.2 / §A.4)** — a tile-component
  whose style byte carries bits 6 + 7 under a MIXED-permitting
  `Ccap15` now decodes: each code-block is *individually* an HT or a
  T.800 code-block with no per-block signalling, so the packet reader
  runs both tier-2 hypotheses — the derived `K(T.800) = 1` (§A.4 bars
  bypass and per-pass termination, leaving Table D.8's "termination
  only on last pass") against the T.814 §B.2 set-`T` partition —
  parsing the one-field layouts that read identical bits without
  deciding, pinning the T.800 lane where the §A.4 constraints
  (`Lblock > 3`, clear first length bit) or §B.3 (first cleanup
  segment longer than 1) refute HT on the shared bytes, and consulting
  a depth-first HT-first hypothesis log where a contribution genuinely
  straddles a set-`T` boundary. A failure anywhere downstream (tier-2
  desync, body overrun, `Nsop` mismatch, pointer-marker mismatch, a
  pinned lane failing tier-1) advances the log and re-walks the tile;
  blocks still unresolved at tier-1 are arbitrated exactly as the
  §A.4 NOTE prescribes — trial-decoded as Annex B HT with the Annex D
  path as fallback. The three `hm` MIXED codestreams of the ISO/IEC
  15444-4 Ed. 4 electronic insert — the only MIXED streams in that
  corpus — decode end-to-end **on the first assignment** (0 / 7 / 24
  divergent choices per tile, no backtracking), and are committed as
  fixtures with the corpus notice: the two `p0_06` transcodes
  reconstruct their losslessly carried components **byte-identically
  across the two independent encodings** (the corpus ships no direct
  reference for the `hm` streams and every available opaque decoder
  declines them), component 3 lands at the ≈40 dB the bundle's own
  statistics record, and layer-progressive / reduced-resolution
  decodes compose (monotone MSE over every layer prefix; placeholder
  passes preserve the transcoded layer boundaries per §B.1 NOTE).
  The encoder-side packet writer learned the matching §A.4 headroom
  (`CodeBlockPlan::mixed_ht`) so an emitted HT block's first non-zero
  length field carries `Lblock > 3` with a clear top bit.
- **HTJ2K MIXED-set encoding** (`EncodeParams::ht_mixed`) — each
  code-block is coded through both the Annex D MQ passes and the §7.3
  HT cleanup pass, and per block the HT lane is kept wherever it stays
  within a throughput budget of one-eighth plus two bytes over the MQ
  codeword (blocks the MQ coder compresses markedly better stay
  Annex D), assembling a conformant MIXED codestream: `Rsiz` bit 14,
  `Ccap15` bits 15-14 = `11` with the measured MAGB bits, `SPcod` /
  `SPcoc` bits 6 + 7, the §A.4 first-non-zero-segment headroom on the
  HT-lane blocks, and the derived single length field on the T.800
  lane. Round-trips bit-exactly through this crate's own MIXED decode
  across RCT, multi-tile grids, custom precincts, the position-keyed
  progressions, sub-sampling and SOP / EPH framing; the 9-7 stream
  reconstructs identically to its pure-Annex-D counterpart (the lane
  choice never touches a sample), and a re-signalling probe pins that
  both lanes are genuinely present in the emitted stream. Single
  quality layer; the §D.6 / §D.4.2 styles, PCRD, ROI and the all-HT
  mode are rejected in combination.

- **T.814 §A.3.2 stream-level HT signalling** — the `CAP` marker's
  `Ccap15` bits 15-14 now classify the codestream (HTONLY / HTDECLARED /
  MIXED-permitted) and gate how the `SPcod` / `SPcoc` bits 6-7 read:
  under an HTONLY `Ccap15` **every** code-block routes to the HT
  decoder whatever the style byte says (the strict §A.3.2 first-branch
  signalling with `bits 6 and 7 … equal to 0`, and the §A.3.2-NOTE
  `11` encoding, both decode — previously the CAP body was never
  consulted and a strict-signalling stream mis-routed to the Annex D
  tier-1 path); under HTDECLARED a set bit 7 is rejected per §A.3.2;
  the reserved `01` quadrant and the reserved `Ccap15` bits 10-6 are
  rejected rather than ignored; and the T.800-reserved `bit 7 = 1,
  bit 6 = 0` style byte is rejected. A MIXED tile-component
  (`Ccap15` bits 15-14 = `11` with style bits 6 + 7 both set) is now
  *recognised* at this gate — the per-code-block decode surfaces
  `NotImplemented` pending the tier-2 wiring — instead of being
  conflated with the style-bit reading.
- **`CPF` (T.814 §A.6) and `CRG` (T.800 §A.9.1) marker segments** are
  parsed past in the main header: CPF describes the clause-8.8
  transcoding correspondence and CRG the rendering "centre of mass",
  neither of which affects decoding; both previously surfaced
  `UnknownMarker`.

### Fixed

- **HT magnitude-exponent overflow on a corrupt MagSgn recovery**
  (fuzz-found by the new `decode_variants` harness): the §7.3.2 Table 1
  exponent `E_n = 64 − clz(2μ − 1)` computed `2μ − 1` in `u32`, but a
  hostile MagSgn stream can recover a `μ` near the top of the lane
  before the §7.6 bound rejects it, so `2μ` overflowed (a debug panic
  in the reduced-resolution decode walk). The doubling now runs in
  `u64`; regression pins `μ = 2³¹` and `μ = u32::MAX`.
- **Magnitude-lane overflow on extreme quantisation budgets**
  (fuzz-found by the new `ht_block_decode` harness, then traced to the
  whole-stream Annex D path as well): Equation E-2 admits `Mb` up to
  37 (`SPqcd` exponent 31 with 7 guard bits — a parseable, if absurd,
  codestream), but tier-1 assembles magnitudes into a 31-bit `u32`
  lane, so the §D.3 weight `2^(M'b − 1 − P)` and the §7.6 HT
  positioning shift `Mb − Nb` overflowed the shift — a panic in debug
  builds and a silently wrapped (mis-decoded) shift in release. The
  block-decode driver now rejects a coded budget `M'b > 31` cleanly
  (`NotImplemented` — a representation limit, before any tier-1 work),
  and `ht::decode_ht_codeblock` itself refuses an unrepresentable
  positioning shift (`HtCorruptSegment`) so direct invocations are
  safe too. Regressions: a committed fixture re-signalled at the
  extreme budget, and the direct block-decoder shape.
- **§D.6 bypass segment attribution off by a flush byte** (fuzz-found
  by the new `roundtrip_encode` harness, exact-repro pinned by
  `bypass_tiny_blocks_exact_segment_attribution`): a mid-span Annex
  J.13.4 flush snapshot is not monotone — a §C.2.9 flush can *shrink*
  as further decisions arrive — so an interior snapshot could exceed
  the exact rate at the span's own terminated end, and the assembly's
  forward monotone clamp then inflated that exact §B.10.7.2 boundary.
  The emitted stream signalled the AC segment one byte long and the
  following raw span zero-length; a conforming decoder's §D.4.1 fill
  fabricated 1-bits for the starved span (observed as +2/+4 sample
  drift on 4×4-code-block bypass streams, both through this crate's
  decoder and a black-box reference). Terminated passes now pin their
  rate to the exact committed byte count, and styled blocks cap each
  mid-span snapshot by its successor (backward), so segment boundaries
  always match the emitted bytes; a capped value equals a later pass's
  valid §C.2.9 truncation length, keeping every layer / PCRD cut
  decodable.
- **Two decode bugs specific to precinct-unaligned tile edges**, found by
  a 400-case black-box conformance sweep (5 progression orders × tiling ×
  code-block / precinct shapes × layers × image-origin offsets × both
  kernels, 5-3 verified byte-exact against the sources and 9-7 against
  two independent reference decoders):
  - the §B.12.1.3–5 position-keyed orders (RPCL / PCRL / CPRL) keyed a
    partial first precinct on the per-component rounding of
    `trx0 · 2^(NL − r) · XRsiz`, but the spec's position loop fires its
    OR-clause at exactly the tile edge `tx0` / `ty0` — the same value
    for every (component, resolution) — so streams with unaligned tiles
    or image-origin offsets mis-ordered the packet walk;
  - the §B.6 precinct partition anchor was re-derived from each
    sub-band's own lo edge instead of projecting the resolution-level
    partition cell, so a level edge just below a cell boundary
    (e.g. `trx0 = 15` with 16-wide precincts) shifted the first
    precinct's code-blocks into the neighbouring cell for **every**
    progression order.

  Both fixes also apply to the encoder's emission order (it shares the
  progression drivers); its unaligned-tile RPCL / PCRL / CPRL output now
  decodes byte-identical through an independent black-box decoder. Three
  committed fixtures pin the sweep's hardest shapes.

### Added

- **`decode_jp2` fuzz target** — the daily fuzz workflow now exercises the
  end-to-end JP2 file decode (Annex I box walk including the new
  `pclr` / `cmap` / `cdef` / `res ` parsers, codestream decode, palette
  application and `cdef` reorder) with the same geometry caps as the
  `decode_j2k` harness plus a palette-channel cap.

- **TLM / PLT pointer-marker exploitation (T.800 §A.7.1 / §A.7.3)** — the
  decoder now cross-validates the pointer markers instead of skipping
  them: a main-header `TLM` list must name every tile-part's tile index
  and its exact `SOT`-to-body-end length (all `Stlm` ST / SP sizings,
  `Ztlm` concatenation, the ST = 0 one-part-per-tile layout), and a
  tile-part's `PLT` list must match its walked packets one-for-one (the
  §A.7.3 header-inclusive spans in-stream, data-only spans under
  PPM / PPT relocation, `Zplt` concatenation, completed-`Iplt` rule). A
  corrupted, shortened or re-ordered pointer surfaces the new
  `Error::TlmMismatch` / `Error::PltMismatch` instead of being ignored —
  validated against a 32-case black-box matrix (`PLT` × `SOP` / `EPH` ×
  tile-part splits × `TLM` × layers, all decoding bit-exact with
  validation active) and corrupted-pointer rejection tests.

- **HT-lane coverage of the precinct-unaligned shapes** — an 80-case
  black-box HTJ2K sweep (all five progression orders × 15×13 tiles ×
  custom precincts × image-origin offsets, gray and RGB/RCT reversible)
  decodes byte-exact, and `decode_j2k_reduced` matches black-box
  reduced-resolution decodes at r1 / r2 on 240 cases across both the
  Annex D and HT lanes of the new geometry. Two committed HT fixtures pin
  the unaligned-tile + precinct + offset PCRL and RGB CPRL shapes.

- **Mixed HT / Annex D block-coding lanes at tile granularity** — a
  multi-tile codestream whose main header signals one lane while selected
  tiles restate the other through their first-tile-part `COD` override
  (T.814 §8.2 HTDECLARED in its §8.5 HETEROGENEOUS shape) decodes
  bit-exact in both orientations (HT-main / Annex-D-main), validated by a
  clean-room tile-lane assembler over this crate's own encoder and
  byte-identical through an independent black-box decoder.

- **§A.4.2 tile-part interleaving decoded and enforced** — tile-parts of
  different tiles may interleave in the codestream; a committed 2×2-tile,
  three-tile-parts-per-tile fixture transcoded into round-robin order
  (t0p0, t1p0, t2p0, t3p0, t0p1, …) decodes bit-exact. The ordering rules
  themselves are now enforced instead of silently re-sorted: within a
  tile the codestream-order TPsot values must be exactly 0, 1, 2, …
  (an out-of-order, duplicated or gapped index is rejected with
  `Error::InvalidTilePartIndex`), and a non-zero TNsot must state the
  tile's true tile-part count (Table A.6).

- **JP2 Header box surface completed (T.800 Annex I)** — the `pclr` Palette
  box (§I.5.3.4, any 1–38-bit signed/unsigned column layout, non-multiple-
  of-8 padded storage), the `cmap` Component Mapping box (§I.5.3.5, direct
  and palette mappings), the `cdef` Channel Definition box (§I.5.3.6,
  colour / opacity / premultiplied-opacity types, colour associations, the
  duplicate-(Typ, Asoc) rule), and the `res ` Resolution superbox
  (§I.5.3.7, `resc` / `resd` with the Equation I-4 / I-5 points-per-metre
  values) now parse into typed `Jp2Header` fields, with the §I.5.3.4
  pclr ⟺ cmap pairing and cross-box index-range rules enforced.
- **`jp2::decode_jp2`** — end-to-end JP2 / JPH *file* decode: parses the
  box structure, decodes the `jp2c` codestream and applies the Annex I
  channel semantics — palette expansion through `pclr` / `cmap` (index
  clamped to the palette range, generated channels take the column depth /
  signedness) and `cdef` presentation ordering (colour channels first in
  colour order, auxiliary channels after). Both are validated byte-exact
  against black-box reference decodes of committed palettized and
  BGR-plus-`cdef` fixtures.
- **JP2 sniffing in the historical entry points** — `decode_jpeg2000` and
  the registry decoder now detect the 12-byte JP2 Signature box
  (`looks_like_jp2`) and route whole JP2 / JPH files through
  `jp2::decode_jp2`, so palettized files come out expanded instead of as a
  bare index plane.

### Changed

- **Internal codec plumbing is now `#[doc(hidden)]`** — the tier-1 / tier-2,
  MQ, IDWT, MCT, geometry and HTJ2K modules (and the `MARKER_*` marker-code
  constants) remain `pub` for tests/fuzz but are marked `#[doc(hidden)]`, so
  cargo-semver-checks no longer tracks them as stable public API. The stable
  surface is unchanged: the `decode_j2k*` / `decode_codestream` entry points,
  `DecodedImage` / `DecodedComponent`, the JP2 and encoder APIs, the registry
  `make_decoder` / `register`, and the `Error` / codestream header types.

- **The 9-7 irreversible path (full-quality, rate-truncated and §D.6
  bypass) is pinned byte-exact against an independent black-box
  reference decoder** — closing the long-standing "±1 of reference"
  statement on rate-truncated streams. Root cause of the residual ±1:
  the two available independent reference decoders disagree with *each
  other* at exactly those pixels (reconstructed continuous values
  within ~0.004 of a half-integer; an f32-lane experiment reproduced
  none of it, so it is upstream arithmetic-order latitude, not final
  rounding). That inter-reference latitude is what ISO/IEC 15444-4
  budgets — Table C.1 allows peak ≤ 109 / MSE ≤ 743 on 9-7 test
  codestreams, against which this decoder measures peak ≤ 1 /
  MSE ≤ 0.005 (and 0 / 0 against the second reference, both on the
  committed fixtures and across a 60-case §B.2.4-metric sweep). Each
  9-7 e2e test now records both verdicts: byte-exact vs reference 2,
  peak + MSE bounds vs reference 1.

### Added

- **Reduced-resolution decode works through the HT lane too** — the
  multi-tile and offset-anchored HT fixtures decode at one and two
  discarded levels byte-exact against the black-box HT decoder's own
  reduced reconstruction (committed references pin both).
- **Layer-limited decode** — `decode_j2k_layers(bytes, max_layers)`,
  the layer-progressive counterpart of the reduced-resolution surface:
  tier-2 still parses every packet, but only contributions from
  quality layers below the limit feed tier-1, so each code-block
  decodes exactly its first-`max_layers` coding passes (the §E.1.1.2 /
  §E.1.2.1 truncated reconstruction with the per-coefficient
  `Nb(u, v)` midpoint lift). Byte-exact against black-box reference
  decodes at every layer prefix of the five-layer fixture and the
  tile-part-per-layer fixture (l = 1..=5), with committed l = 1 /
  l = 3 references; MSE toward the lossless decode is asserted
  monotone non-increasing and a limit at/above the stream's layer
  count decodes identically to `decode_j2k`.
- **Reduced-resolution decode** — `decode_j2k_reduced(bytes,
  discard_levels)`, the ISO/IEC 15444-4 §B.2.3 decode surface its
  Class-0 `rN` reference images are produced with. The §F.3.1
  synthesis cascade stops `discard_levels` short (the IDWT drivers now
  cascade over the level slice they are given), the discarded levels'
  code-blocks skip tier-1 entirely (tier-2 still parses every packet),
  and the output grids / tile placement / image dims all map through
  the Equation B-14 ceiling division — including non-zero image and
  tile origin offsets. Validated byte-exact against black-box
  reference decodes at the same reduction across multi-tile,
  offset-anchored, multi-layer, RCT, RPCL, multi-precinct and
  sub-sampled fixtures (12-case sweep); the 9-7 reduced case carries
  the same ±1 half-integer latitude as full resolution. A reduction
  below a component's (per-`COC`) decomposition count surfaces
  `Error::InvalidDecompositionLevels`.
- **ISO/IEC 15444-4-style conformance corpus across the C.1 ATS axes.**
  Twelve new real-encoder fixtures pin previously-untested decode
  surfaces: non-zero SIZ image offsets on the 5-3 *and* 9-7 paths plus
  a combined image-offset + tile-offset 32×24-tile grid (Equations
  B-1/B-7 reference-grid anchoring), tile-parts split on the layer
  axis, PLT and TLM pointer markers, MCT-off RGB, signed 8-bit and
  12-bit and unsigned 16-bit components, all-component XRsiz = 2
  sub-sampling (pinned byte-exact against §B.2.6 PGX reference
  decodes with a PGX parser in the harness), and a black-box-encoded
  JP2 container. A 44-case sweep over the same encoder additionally
  covers guard-bit extremes, PSNR-driven layers, derived tile-part
  divisions and 4-bit depth: every reversible case decodes
  pixel-exact and every 9-7 case sits at peak ≤ 1 vs the reference
  (16-bit 9-7: the two independent references disagree by up to ±3
  with each other; this decoder stays within ±1 of the closer one).
- **Whole-codestream HTJ2K depth on real HT codestreams.** A 46-case
  black-box sweep (both kernels; LRCP/RLCP/RPCL/PCRL/CPRL; precinct and
  code-block shapes; multi-tile grids with ragged edges; non-zero SIZ
  image + tile offsets; tile-part divisions on the resolution and
  component axes; TLM pointer markers; 12- and 16-bit depths; raw and
  JPH-extension outputs) decodes byte-identical to the black-box
  reference on every reversible case — the irreversible cases differ
  only at ±1 half-integer-boundary pixels (the inter-decoder rounding
  latitude ISO/IEC 15444-4 budgets). Eight new committed fixtures pin
  the multi-tile, offset-anchored (first fixtures with non-zero
  XOsiz/YOsiz + XTOsiz/YTOsiz), tile-part R and RC, TLM, PCRL-RGB,
  irreversible-tiled and 16-bit whole-codestream shapes bit-exact.

### Fixed

- **§D.4.2 predictable termination no longer mis-rejects real
  codestreams.** The decoder enforced an invented decode-time check —
  each terminated MQ segment's `BP` had to land exactly on the §B.10.7
  boundary with no §D.4.1 synthesised-fill use — but the §D.4.2 flush
  is an *encoder-side* contract and a conforming decoder routinely
  finishes its final renormalisations inside the synthesised `0xFF`
  extension ("Often at that point there are more symbols to be
  decoded", §D.4.1). Every real predictable-termination stream from a
  black-box CLI encoder was rejected with `InvalidPacketHeader`,
  surfaced by an ISO/IEC 15444-4-style conformance sweep (§B.2.4
  metrics over a black-box encode matrix). The check is removed
  (`MqDecoder::predictable_termination_satisfied` with it; the style
  bit is still parsed and carried), and five real-encoder fixtures
  covering Table A.19 styles 0x10 / 0x11 / 0x14 / 0x30 / 0x3F now pin
  the reversible path pixel-exact — including the full six-bit 0x3F
  composition (bypass + reset + termall + vertically-causal +
  predictable + segmentation symbols).
- **`PPx`/`PPy` = 0 above `r = 0` is now rejected** (new
  `Error::InvalidPrecinctSize`). T.800 §B.6 / Table A.21 permit a zero
  precinct exponent only at the `NLLL` resolution level; the decoder
  previously accepted such a stream and built a precinct lattice no
  conforming encoder can have used (independent black-box reference
  decoders refuse the same stream at the `COD` marker). Found by the
  round's conformance sweep when a black-box encoder emitted one for a
  precinct-smaller-than-code-block request. The encoder side already
  refused to emit the shape.
- Two debug-build shift-overflow panics in the HT block decoder on
  corrupt / non-conformant streams, found by the new `decode_j2k`
  fuzz harness: a §7.3.8 `decodeMagSgnValue` bit count driven past
  the 32-bit magnitude lane now surfaces `Error::HtCorruptSegment`
  (both the MagSgn bit unpacking and the EMB known-1 compose are
  bounded), and the recovered cleanup magnitudes are checked against
  the §7.6 `S_blk + 1` bit-plane budget before the refinement
  compose. Both crash inputs are committed as regression fixtures.
- The T.814 HT set accumulation bounds a block's total coding passes
  (and placeholder passes) by the band's bit-plane budget before any
  per-set allocation, closing an attacker-controlled allocation scale
  (a 65 535-layer stream could previously demand millions of HT-set
  slots per code-block).
- The long-standing HT decode divergence on small / high-energy /
  non-power-of-two code-blocks: in the T.814 §7.3.6 first-line-pair
  `s_mel = 0, u_q1 > 2` case, the second quad's single `u` bit
  replaces the *prefix step* of the §7.3.4 interleave and therefore
  precedes the first quad's suffix bits. Isolated by differential
  tracing against this crate's own HT forward coder; a 264-stream
  black-box sweep now decodes byte-identical. The forward coder's VLC
  writer also no longer drops a trailing byte whose data bits are all
  ones (mistaken for padding).

### Added

- **Per-component code-block style** (T.800 §A.6.2) — a `COC` whose
  Table A.19 style byte diverges from the `COD` now decodes: the
  style flags (segmentation symbols, vertically-causal, context
  reset, §D.4.2 terminations, §D.6 bypass, T.814 HT) resolve per
  component along the §A.6 precedence, and both the packet reader's
  §B.10.7 segment split and the tier-1 dispatch follow the packet's
  component. This unlocks the T.814 §8.2 **HTDECLARED** set — a tile
  mixing HT-coded and Annex-D-coded components — validated
  end-to-end by a clean-room assembler that splices an HT and a
  plain single-component stream into one two-component codestream
  (`Rsiz` bit 14 + HTDECLARED `CAP`), in both component orders, plus
  a bypass+termination / default-style Annex D mix. Previously a
  divergent style byte surfaced `NotImplemented`.
- A `decode_j2k` fuzz target driving the **full decode** path
  (packet headers across all progression walks, every codeword-
  segment split incl. the HT set-`T` / placeholder shapes, both
  tier-1 coders, DWT + component transforms) with header-derived
  geometry caps so no iteration allocates attacker-scaled buffers.
- **MULTIHT decode** (T.814 §B.1 / §B.3 / §8.3): HT code-blocks
  carrying more than one HT set now decode — the accumulated codeword
  segments group into per-set cleanup / refinement HT segments
  (concatenating a refinement segment split across packets), each
  set's `Z_blk` follows the §B.3 definition (a zero-length refinement
  segment demotes its SigProp / MagRef passes, a zero-length cleanup
  segment marks a bit-plane-skip set), and the decoder processes the
  **last** set whose cleanup segment is present with
  `S_blk = P + P0 + S_skip`.
- **Placeholder passes** (T.814 §B.1, `P0 > 0`): the packet reader
  and the decode driver resolve the `3·P0` leading placeholder passes
  without any side channel — the §B.3 one-cleanup-per-first-packet
  rule leaves exactly one candidate index for the first HT cleanup
  pass inside a contribution, and its required `Lcup > 1` (against a
  placeholder run's mandatory zero length) pins `P0` from the first
  length field. Set-`T` codeword-segment boundaries, the §B.10.7.2
  length widths and `S_blk` all honour the placeholder offset.
- **MULTIHT encode**: `EncodeParams::layers > 1` now composes with
  `high_throughput` — each quality layer carries one HT set per
  code-block (each set re-coding the block one magnitude bit-plane
  finer, sets before the last signalling their unused refinement
  passes with a zero-length segment per §B.3 NOTE 3), blocks too
  shallow for the early layers emit placeholder triples, and `Ccap15`
  bit 13 signals MULTIHT. Full decodes stay bit-exact through this
  crate's decoder. The available opaque HTJ2K decoders decline
  multi-layer HT codestreams outright (SINGLEHT-only), so the MULTIHT
  shape is validated by this crate's own §B.1 / §B.3 set grouping
  plus spec-level unit tests of the segment split and `P0` pinning,
  packet-header writer / reader round-trips of the placeholder,
  skip-set and split-refinement shapes, and a hand-assembled
  three-layer codestream whose middle HT set is a §B.3 NOTE 2
  bit-plane skip (the decoder picks the last non-empty set,
  bit-exactly).
- JPH file format (T.814 Annex D): the `'jph '` brand
  (`jp2::BRAND_JPH`, `Ftyp::is_jph_compatible`), the §D.2 exemption
  letting a JPH header omit the Colour Specification box when
  `UnkC ≠ 0`, and the JPH-defined `METH` values — 3 (any ICC input
  profile) and 5 (H.273 parameterized colourspace,
  `jp2::ParameterizedColour`). A JPH file wrapping this crate's own
  HTJ2K codestream parses and decodes bit-exactly.
- HT + ROI composition (T.814 §A.5): `EncodeParams::roi` now composes
  with `high_throughput` — the Maxshift-scaled coefficients ride the
  HT cleanup (and optional refinement) passes, `Ccap15` bit 12 flags
  the RGN presence, and the lane bound keeps `SPrgn ≤ 37`. Also
  covered: HT with component sub-sampling and per-component COC / QCC
  overrides. (The available opaque HTJ2K decoders decline RGN, so the
  HT + ROI shape is validated by this crate's own §H.1-honouring
  decoder.)
- HTJ2K codestream assembly on encode (T.814 Annex A):
  `EncodeParams::high_throughput` codes every block with the HT
  forward coder and emits a conformant HTJ2K codestream — `Rsiz`
  bit 14, a `CAP` marker (`Pcap15`; HTONLY / SINGLEHT / HOMOGENEOUS
  `Ccap15` with measured §8.7.3 MAGB bits and the HTIRV flag),
  SPcod/SPcoc bit 6, and the §B.2 cleanup / refinement codeword-
  segment lengths per contribution. `EncodeParams::ht_refinement`
  emits `Z_blk = 3` blocks (cleanup at bit-plane 1 + SigProp/MagRef).
  Composes with RCT/ICT, both kernels, tiles, precincts, all five
  progression orders, SOP/EPH and PPM/PPT. Black-box confirmed
  byte-identical through two independent opaque HTJ2K decoders. The
  HT block decoder now records per-coefficient `Nb` (refined samples
  carry one more plane), fixing the §E.1 reconstruction of foreign
  `Z_blk ≥ 2` streams.
- HT SigProp / MagRef forward passes (T.814 §7.4 / §7.5):
  `htenc::encode_ht_refinement_segment` mirrors the decoder's
  stripe-oriented scans and writes the §7.1.5 forward SigProp and
  §7.1.6 backward MagRef bit-streams (both stuffing rules), and
  `htenc::encode_ht_codeblock` pairs a bit-plane-1 cleanup pass with a
  refinement segment (`Z_blk = 3`), falling back to a full-depth
  cleanup when a `mag == 1` sample is SigProp-unreachable. The packet
  reader gains the T.814 §B.2 `SegmentSplit::Ht` set-`T` codeword
  split (cleanup / SigProp+MagRef segment lengths), wired into the
  decode driver for HT tile-components.
- Region of interest on encode (T.800 Annex H, Maxshift):
  `EncodeParams::roi` takes a reference-grid rectangle, derives each
  component's §H.3.1 wavelet-domain mask (5-3 and 9-7 reach), scales
  the masked quantized coefficients by the §H.2.2 value `s = max(Mb)`
  and emits one `RGN` marker segment per component (`Srgn = 0`,
  `SPrgn = s`). Lossless full decodes stay bit-exact, lossy bounds
  hold, and PCRD budgets reconstruct the region ahead of the
  background; composes with RCT, tiles, sub-sampling and PPM/PPT.
  Black-box confirmed byte-identical through an opaque decoder.
- Packed packet headers on encode (T.800 §A.7.4 / §A.7.5):
  `EncodeParams::packed_headers` relocates every §B.10 packet header
  into per-tile `PPT` marker segments (first tile-part header) or
  main-header `PPM` marker segments (one `(Nppm, Ippm)` entry per
  tile-part in codestream order), each segment cut only on a completed
  packet header; composes with tiles, tile-part splits, SOP/EPH
  framing, layers and PCRD rate control. Black-box confirmed
  byte-identical through an opaque decoder.

## [0.0.15](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.14...v0.0.15) - 2026-07-03

### Other

- README — round-385 encoder surface (params, orders, precincts, layers, PCRD, tiles, styles)
- encode-side §D.6 selective AC bypass + §D.4.2 terminate-each-pass styles
- multi-tile encode (§B.3) + absolute-parity interleave and empty-lattice decoder fixes
- fix clippy lints in the PCRD path (PassCapture options struct, plain comparison)
- PCRD rate control (Annex J.13.3 slope optimisation + J.13.4 distortion estimation)
- quality layers on encode (§B.10 + Annex J.13.2/J.13.4 truncation rates)
- user-defined precinct partitions on encode (§B.6 / Table A.21)
- EncodeParams + all five §B.12.1 progression orders on encode
- encoder ICT (SGcod MCT=1 with 9-7, T.800 §G.3.1)
- registry Encoder trait + README encoder section
- lossy 9-7 encoder path (Annex E scalar-expounded quantisation)
- encoder RCT (SGcod MCT=1, §G.2) + black-box conformance
- end-to-end lossless J2K encoder (encode_j2k_lossless)
- tier-2 packet-header writer (T.800 §B.10 encode side)
- forward (analysis) DWT (T.800 §F.4)
- tier-1 EBCOT forward coding passes (T.800 Annex D §D.3)
- MQ arithmetic encoder (T.800 Annex C §C.2)
- multi-precinct CPRL non-pow2 stress + PCRL rejection symmetry
- mixed-kernel via tile-part header + refresh stale module doc
- harden mixed-kernel interleave with a 3-component test
- decode CPRL under non-power-of-two sub-sampling (§B.12.1.5)
- decode mixed wavelet kernels per component (§A.6.2, MCT off)
- broaden relocated-header e2e coverage (multi-precinct/layer/RGB)
- end-to-end validation of relocated-header (PPT/PPM) decode
- decode relocated packet headers (PPM, T.800 §A.7.4)
- decode relocated packet headers (PPT, T.800 §A.7.5)
- refresh Error::NotImplemented doc — POC/COC/QCC/RGN now honoured
- README/CHANGELOG — round 357 POC + predictable-termination + Nsop
- validate §A.8.1 SOP Nsop packet sequence number
- §D.4.2 predictable-termination decode-time conformance check
- wire §A.6.6 POC progression-order change into the decode path
- HTJ2K multi-code-block fixtures + CxtVLC transcription audit
- HTJ2K hardening tests + README/CHANGELOG for the T.814 decoder
- wire HTJ2K decode end-to-end — CAP accept + SPcod bit-6 routing
- HTJ2K (T.814) block decoder core — §7 cleanup + SigProp + MagRef
- scope + lock the non-Maxshift RGN boundary (Part-2 scaling ROI)
- §D.6 bypass — §D.4.1 0xFF fill for raw spans + 9-7 / multi-tile coverage
- rustfmt — collapse §D.6 bypass segment-zip loop to one line
- §D.6 selective arithmetic-coding bypass decode (Table A.19 Scod bit 0)
- tile-part header overrides now honoured (§A.6.1–§A.6.5)
- end-to-end tile-part header override injection (§A.6 / §A.4.2)
- §A.6 tile-part header coding overrides (COD/COC/QCD/QCC/RGN)
- main-header RGN implicit-ROI (Maxshift) decode (T.800 §A.6.3 / §H.1)
- §A.6.2 main-header COC per-component coding-style override
- §D.4.2 termination on each coding pass (Table A.19 Scod bit 2)
- §C.3.6 / §D.4 reset-context-probabilities style bit (Table A.19 Scod bit 1)
- §A.6.5 main-header QCC per-component quantization override
- refresh to current status, drop per-round changelog cruft

### Added

* **Clean-room round 385 (2026-07-03).** **§D.6 selective AC bypass +
  §D.4.2 termination-on-each-pass on encode** (`EncodeParams::bypass` /
  `terminate_all`, Table A.19 bits 0 / 2). Tier-1 gained a segmented
  scheduler: with a termination style each codeword segment is flushed
  where Table D.9 / §D.4.2 terminate, and with bypass the SP / MR
  passes from absolute pass 10 write through a new §D.6 `RawBitWriter`
  (stuff bit after every 0xFF, zero-padded termination that never ends
  on 0xFF) via new raw-mode forward SP / MR passes, while cleanups
  stay MQ and the Annex D contexts persist across all segment
  boundaries. The tier-2 writer generalised to the §B.10.7.2
  multi-segment length sequence (`CodeBlockPlan::segments` +
  `encode_segment_lengths`: one increase-Lblock prefix sized so every
  length fits its `Lblock + ⌊log2 passes⌋` field), and each layer
  contribution's segment list derives from one per-pass cumulative
  boundary table so chunks and signalled lengths always agree. Layer
  boundaries under bypass snap to terminated passes (the reader's
  Table D.9 span model makes every contribution end a segment end).
  Composes with layers, tiles and PCRD. Five tests: terminate-all
  (with per-pass overhead check), bypass lossless + 9-7, bypass x
  terminate-all, bypass x layers x tiles, terminate-all x rate
  control. Black-box: terminate-all, bypass, bypass+terminate-all and
  3-layer-bypass streams all decode through an opaque independent
  decoder **byte-identically** to this crate's decode.

* **Clean-room round 385 (2026-07-03).** **Multi-tile encode
  (`EncodeParams::tile_size`, T.800 §B.3) + two decoder fixes the new
  geometry exposed.** The encoder now partitions the image into an
  `XTsiz × YTsiz` grid anchored at the reference-grid origin; each
  tile extracts its sample region, runs its own DC shift / MCT / §F.4
  cascade (the lifting parity and the Table B.1 band-corner splits now
  follow the tile's **absolute** coordinates — `BandPlane` carries its
  Equation B-15 corner, and `deinterleave` assigns lattice sites to
  low/high bands by absolute parity), and lands in its own
  `SOT`/`SOD` tile-part with raster `Isot`. Degenerate deeper levels
  of tiny tiles (empty bands) are carried through the cascade.
  Layers, PCRD rate control (hulls span all tiles), the progression
  orders and the MCT all compose per tile. Decode-side fixes: (1)
  `interleave_2d_i32/f64` now take the resolution level's `(i0, j0)`
  origin and place the sub-bands by **absolute** §F.3.3 lattice
  parity — the previous relative placement was only correct for
  even-anchored levels, which every origin-anchored single-tile
  stream is, so no committed fixture changes; (2) `hor_sr`/`ver_sr`
  accept the zero-extent lattices empty deeper levels produce. Six
  tests: 3×2 partial-edge grid, odd 7×5 anchors at NL = 3 (odd-parity
  lifting + empty levels), tiles × RCT, tiles × 9-7 × layers,
  tiles × rate control, zero tile size reject. Black-box: even-grid,
  odd-anchor, and tiled-RCT streams all decode through an opaque
  independent decoder **byte-identically** to this crate's decode.

* **Clean-room round 385 (2026-07-03).** **PCRD rate control
  (`EncodeParams::target_bytes`, T.800 Annex J.13.3 / J.13.4).**
  Tier-1 now also records per-pass distortions `D^n` under the
  §E.1.1.2 midpoint-reconstruction model (per-coefficient uncertainty
  from the completed-plane counts), weighted per J.13.4.1 by the
  sub-band synthesis-waveform L2 norm — computed by running an impulse
  through this crate's own 1-D synthesis (`idwt_1d_9x7`, and a
  linearised §F.4.4 5-3) level by level. Each block's monotone-slope
  truncation set `N_i` is built per the J.13.3 algorithm from the
  `(R^n, D^n)` points, and the Equation J-13 Lagrangian threshold λ is
  bisected (in log space, exact assembled length per probe) to the
  largest stream not exceeding the budget; truncated blocks are then
  re-encoded so the emitted codeword segment is exactly
  §C.2.9-terminated (same length as the recorded `R^n` — asserted).
  Composes with quality layers (the split divides the retained
  passes). A budget under the marker + empty-packet floor yields the
  smallest legal stream. Five tests: budget met within the J.13.3
  residual (observed ≤ 5 bytes), MSE monotone in budget, generous
  budget bit-identical to the unconstrained stream, tiny-budget
  minimal stream, layers + 9-7 composition. Black-box: 40% and 70%
  budget streams decode through an opaque independent decoder
  **byte-identically** to this crate's decode (MSE 168 → 4.1).

* **Clean-room round 385 (2026-07-03).** **Quality layers on encode
  (`EncodeParams::layers`, T.800 §B.10 + Annex J.13.2 guidance).**
  Tier-1 now captures the Annex J.13.4 per-pass truncation rates `R^n`
  (byte length a §C.2.9-terminated segment covering passes `1..=n`
  would have, via encoder-state snapshots), and each code-block's
  passes are distributed over the `L` layers by coded depth
  `P + ⌈i/3⌉` on a global bit-plane scale — most-significant planes
  fill the early layers across all blocks (the J.13.2 SNR-scalable
  shape) and the block's single codeword segment is cut at the
  captured rates. The per-precinct `PrecinctEncoderState` (inclusion /
  zero-bit-plane tag trees, Lblock) now persists across the layer
  packets, first inclusions land in the right §B.10.4 tag-tree layer
  (including blocks that skip layers between contributions), and all
  five §B.12.1 orders interleave `L > 1`. Seven tests: lossless / 9-7
  / multi-precinct-position-order / more-layers-than-depths /
  all-empty-flat round-trips (all bit-exact through every layer),
  modest-overhead, and the `L = 0` reject. Black-box: 4-layer lossless
  and 9-7 streams decode **byte-identically** through an opaque
  independent decoder, and its layer-limited decodes improve
  monotonically (MSE 4373 → 50.0 → 1.3 → exact lossless;
  329 → 0.75 → 0.00 lossy), independently confirming the truncation
  cuts are decodable SNR-progressive prefixes.

* **Clean-room round 385 (2026-07-03).** **User-defined precinct
  partitions on encode (T.800 §B.6 / Table A.21).**
  `EncodeParams::precincts` takes one `PPy | PPx` nibble byte per
  resolution level; the encoder signals `Scod` bit 0, appends the
  Table A.21 bytes after `SPcod`, derives the §B.6 partition and the
  §B.7 precinct-capped code-block grid through the decoder-shared
  `geometry` calls, and emits one packet per precinct per resolution —
  which makes the position-keyed progression orders genuinely
  interleave. Table A.21 shape faults (byte count ≠ NL + 1, zero
  nibble above r = 0) are rejected. Tests: multi-precinct lossless and
  lossy (9-7) round-trips, all five orders over a 3-component
  multi-precinct image (RPCL demonstrably reorders vs LRCP), and the
  validation reject/accept paths. Black-box: multi-precinct LRCP /
  RPCL / PCRL streams decode through an opaque independent decoder
  **byte-identically** to this crate's own decode.

* **Clean-room round 385 (2026-07-03).** **Structured `EncodeParams` +
  all five §B.12.1 progression orders on encode.** New public
  `encode::EncodeParams` (decomposition levels, code-block exponents,
  kernel, MCT, progression) with spec-shaped defaults and a general
  `encode::encode_j2k` entry point; the four historical wrappers now
  build one internally and `EncodeKernel` is public. The encoder emits
  the tile's packets in any of LRCP / RLCP / RPCL / PCRL / CPRL
  (Table A.16), reusing the decoder's `progression` drivers — the
  position-keyed orders get the same §B.6 `ResolutionPrecinctLayout`
  corner projection the decoder builds — and signals the order in
  `SGcod`. A `Reserved` progression is rejected. Tests: all five orders
  round-trip a 3-component multi-resolution image bit-exactly (equal
  stream lengths, component-major orders demonstrably reorder packets),
  the position-keyed orders round-trip odd-dimension anchors, and the
  reject path. Black-box: RLCP / RPCL / PCRL / CPRL streams all decode
  through an opaque independent decoder **byte-identically** to this
  crate's own decode.

* **Clean-room round 385 (2026-07-03).** **Encoder ICT (`SGcod`
  MCT = 1 with the 9-7 kernel, T.800 §G.3.1).** New
  `encode::encode_j2k_lossy_ict` runs the Equation G-9/G-10/G-11
  forward irreversible component transform (a new `f64` mirror of the
  §G.3 transform in `mct`) between the DC level shift and the 9-7
  cascade, pairing the MCT with the irreversible kernel per Table A.17.
  Unlike the §G.2 RCT no widened chroma exponent is needed — the
  G-10/G-11 rows keep the chrominance inside the luminance dynamic
  range, so all three components share the QCD. Four tests: ±1
  near-lossless round-trips (correlated RGB and saturated odd-dims
  extremes), an ICT-beats-independent-planes compression check on
  correlated input, and a wire-shape check (MCT byte + Table A.20
  kernel byte). Black-box: an opaque independent decoder's output for
  a 61×47 NL = 3 ICT stream matches this crate's decode of the same
  stream **byte-identically** (pixel payload).

* **Clean-room round 382 (2026-07-02).** **Registry `Encoder` trait +
  README refresh.** The `oxideav-core` registry integration now installs
  an `Encoder` factory (`registry::make_encoder` /
  `Jpeg2000Encoder`) alongside the decoder: one packed 8-bit Gray8 /
  Rgb24 `Frame::Video` in, one lossless raw J2K codestream `Packet`
  out (intra-only, keyframe-flagged). A registry-level test round-trips
  a frame through the `Encoder` and `Decoder` trait impls bit-exactly.
  The crate README gained an **Encoder** section documenting the full
  encode surface and its validation.
* **Clean-room round 382 (2026-07-02).** **Lossy 9-7 encoder path
  (`encode::encode_j2k_lossy`, Annex E scalar-expounded
  quantisation).** The encoder gained the irreversible kernel: the §F.4
  forward 9-7 cascade (real-valued recursion on the unquantised LL, so
  deeper levels keep full precision) with Equation E-1 quantisation
  `qb = sign · ⌊|y| / Δb⌋` on every emitted band. A `fine_bits`
  parameter (0..=8) sets the uniform step `Δb = 2^(−fine_bits)` through
  the exponent choice `εb = Rb + fine_bits` (µb = 0, Equation E-3); the
  QCD is written Table A.28 style 2 (16-bit `(εb, µb)` words per band)
  and the COD Table A.20 kernel byte flips to 9-7. Five tests decode
  the lossy streams through this crate's decoder: `fine_bits = 6` is
  near-lossless (max sample error ≤ 1 on gradients, noise, and RGB),
  the coarse `Δb = 1` step compresses markedly harder with bounded
  error, and out-of-range `fine_bits` is rejected. Black-box check: an
  opaque independent decoder's output for a lossy stream matches this
  crate's decode of the same stream **byte-identically**.
* **Clean-room round 382 (2026-07-02).** **Encoder RCT (`SGcod`
  MCT = 1, T.800 §G.2) + independent black-box conformance.** New
  `encode::encode_j2k_lossless_rct` runs the Equation G-3/G-4/G-5
  forward reversible component transform between the DC level shift and
  the 5-3 cascade; the chrominance components' extra bit of dynamic
  range (§G.2) is signalled through main-header `QCC` markers whose
  exponents build on `RI + 1` (resolved by the decoder's §A.6.5
  `Main QCC over Main QCD` precedence). `encode_jpeg2000` now routes
  3-component input through the RCT. Three new tests: bit-exact RCT
  round-trips (correlated and saturated-extreme inputs, odd dims) and a
  compression check that the MCT = 1 stream beats three independent
  planes on correlated RGB. Separately, the encoder's output was
  validated against an **independent black-box decoder** (opaque CLI,
  no source consulted): six configurations — gray odd-dims NL = 3,
  128×128 NL = 5, RGB 33×29 with 4×4 code-blocks, NL = 0, 61×47
  noise, and the 45×38 RCT stream — all reconstruct **bit-identically**
  to the original samples, independently confirming Part-1 conformance
  of the marker syntax, packet headers, MQ codewords and coefficient
  coding.
* **Clean-room round 382 (2026-07-02).** **End-to-end lossless J2K
  *encoder* (`encode::encode_j2k_lossless` + a real `encode_jpeg2000`).**
  The encode-side subsystems built this round compose into a working
  Part-1 encoder: §G.1.2 forward DC level shift → §F.4 forward 5-3 DWT
  cascade → Annex D tier-1 forward passes (one §C.3 codeword segment per
  code-block, full §D.3 schedule, `P = Mb − planes`,
  `passes = 3·planes − 2`) → §B.10 packet headers → Annex A markers
  (`SOC` / `SIZ` / `COD` / `QCD` / `SOT` / `SOD` / `EOC`) in the §A.3
  order. Output is a single-tile, single-layer, LRCP,
  maximum-precinct, no-MCT, reversible-5-3, no-quantization (Table A.28
  style 0) codestream; the tile / precinct / code-block layout is
  derived from the same `geometry` functions the decoder uses and
  packets are emitted by `progression::lrcp_packet_order`, so encoder
  and decoder agree by construction. The `SPqcd` exponents follow
  `εb = RI + gain_b` (Table E.1) with `G = 2` guard bits. The public
  `encode_jpeg2000` byte-vector entry point now encodes 1- and
  3-component interleaved 8-bit input losslessly (previously
  `Error::NotImplemented`). Validated by ten **bit-exact round-trip**
  tests through this crate's own decoder: NL = 0–3, odd dimensions,
  multi-code-block noise, hard step edges, flat images (all-empty
  packets), RGB planes, 1×1 / 2×3 degenerate geometries, and 4×4
  minimum code-blocks. `TagTreeEncoder` now tolerates empty sub-band
  grids (mirroring `TagTree::new`), and the historical "encode is
  unimplemented" test was rewritten as an encode round-trip.
* **Clean-room round 382 (2026-07-02).** **Tier-2 packet-header
  *writer* (T.800 §B.10, encode side).** The `packet` module gained the
  write-side mirrors of its reader: `PacketBitWriter` (the §B.10.1
  bit-stuffing writer — zero stuff bit after every produced `0xFF`,
  zero-padded byte alignment), `TagTreeEncoder` (§B.10.2 — node minima
  computed from the full leaf grid, `encode_below_threshold` /
  `encode_value` emitting exactly the bits `TagTree`'s decode methods
  consume, with per-node committed state carried across interleaved
  queries), `encode_coding_passes` (§B.10.6 / Table B.4, all four
  codeword ranges 1..=164), `encode_segment_length` (§B.10.7.1 —
  minimal increase-`Lblock` prefix chosen so the length fits the
  `Lblock + ⌊log2 passes⌋` field, state updated in lock-step with the
  reader), and `encode_packet_header` composing them in the §B.10.8
  master order over a `PrecinctEncoderState` (inclusion layers and
  zero-bitplane counts seeded up front, `SegmentSplit::Single` layout,
  §B.10.3 empty-packet header for an all-excluded layer). Seven
  round-trip tests decode every encoded artefact back through the
  existing reader: stuffed bit streams (forced `0xFF` runs), all 164
  coding-pass codewords, `Lblock` growth sequences, tag-tree value and
  staggered threshold queries, a single-layer 2×2 packet, a 3-layer
  two-sub-band precinct with staggered first inclusions and gaps, and
  the empty packet.
* **Clean-room round 382 (2026-07-02).** **Forward (analysis) DWT
  (T.800 §F.4).** The `dwt` module gained the encode-side counterparts
  of its inverse transforms: `fdwt_1d_5x3` / `fdwt_1d_9x7` (1-D analysis
  filters), `hor_sd` / `ver_sd` row / column drivers, and `sd_2d_5x3` /
  `sd_2d_9x7` single-level 2-D analysis. Each reverses its §F.3
  synthesis sibling's lifting steps (reversed order, inverted signs /
  K-scaling) over a PSEO-reflected working buffer, making the pair exact
  inverses in the interior — **bit-exact** for the integer 5-3 kernel and
  to floating-point round-off for the 9-7 kernel. Validated by four
  round-trip tests (1-D and full-image 2-D, both kernels) that analyse a
  random signal / image and reconstruct it through the existing inverse
  path across origin parities and odd dimensions.
* **Clean-room round 382 (2026-07-02).** **Tier-1 EBCOT *forward*
  coding passes (T.800 Annex D §D.3).** `CodeBlock` gained the encode
  counterparts of its three AC decode passes —
  `significance_propagation_encode` (§D.3.1), `magnitude_refinement_encode`
  (§D.3.3), and `cleanup_encode` (§D.3.4, including the Table D.5
  run-length mode and the §D.3.2 sign subroutine `D = sb ⊕ XORbit`).
  Each mirrors its decode sibling bit-for-bit — identical §D.1 stripe
  scan, identical Table D.1 / D.3 / D.4 context formation via the shared
  private neighbour / label helpers, and the identical progressive-
  significance state update — but takes the magnitude / sign bit from a
  caller-supplied `targets` grid of known quantised coefficients and
  feeds each decision to `mqenc::MqEncoder`. Because the progressive
  `coefficients` evolve exactly as a decoder would reconstruct them,
  every context label matches and the produced codeword segment decodes
  back to the same coefficients. Validated by seven encode → flush →
  decode round-trip tests (single-coefficient, all four sub-band
  orientations, sparse run-length, partial bottom stripe, dense random
  16×16, all-zero, and deep high-magnitude many-plane blocks) that assert
  every coefficient's magnitude / significance / sign is recovered
  exactly through the §D.3 pass schedule (cleanup-only top plane, then
  SP → MR → cleanup down to plane 0).
* **Clean-room round 382 (2026-07-02).** **MQ arithmetic *encoder*
  (T.800 Annex C §C.2) — the first encode-side subsystem.** A new
  [`mqenc::MqEncoder`] implements the compressing counterpart of the
  §C.3 decoder: INITENC (§C.2.8), ENCODE → CODEMPS / CODELPS with the
  conditional MPS/LPS exchange (§C.2.4, Figures C.6 / C.7), RENORME
  (§C.2.6), the BYTEOUT bit-stuffing and carry handling (§C.2.7), and
  FLUSH with SETBITS + the trailing-`0xFF` discard (§C.2.9). It shares
  the Table C.2 `QE` rows and the Table D.7 initial states with the
  decoder (new `MqContext::set_index` / `flip_mps` mutators expose the
  §C.2.5 NMPS / NLPS / SWITCH transitions). Validated as the exact
  inverse of `mq::MqDecoder`: eight round-trip tests feed all-zero,
  all-one, alternating, pseudo-random, carry-heavy (~7/8 ones), and
  interleaved-multi-context decision streams (up to 8000 symbols)
  through encode + flush and assert the decoder reproduces every
  decision bit-for-bit, plus an empty-flush and a trailing-byte-never-
  `0xFF` invariant. This is the foundation for the tier-1 EBCOT encode
  passes.
* **Clean-room round 382 (2026-07-02).** **CPRL under non-power-of-two
  sub-sampling (T.800 §B.12.1.5).** §B.12.1.3 (RPCL) states `XRsiz` /
  `YRsiz` "must be powers of two" and §B.12.1.4 (PCRL) "shall be powers
  of two", but §B.12.1.5 (CPRL) carries no such restriction — the
  component-major sweep emits each component's precincts in its own
  (y, x, resolution) order, so an arbitrary integer sub-sampling only
  rescales that one component's reference-grid corners, which the
  `ref_grid_*` projection already handles for any factor. The
  power-of-two gate is now scoped to RPCL / PCRL only (as the COD
  default or inside a POC volume), so a `-s 3,3`-style CPRL stream that
  was previously rejected as `Error::NotImplemented` now decodes.
  Validated bit-exact against a committed black-box reference decode of
  a three-component XRsiz = YRsiz = 3 CPRL codestream, plus a companion
  test confirming the same non-power-of-two factor is still rejected
  under RPCL.
* **Clean-room round 382 (2026-07-02).** **Mixed wavelet kernels per
  component (T.800 §A.6.2 / Table A.17), MCT off.** A `COC` may now give
  one component the 5-3 reversible kernel and another the 9-7
  irreversible kernel in the same tile, provided no multiple-component
  transform is signalled (`Rmct = 0`). Table A.17 pairs the MCT with a
  single kernel shared across components 0–2, but with the MCT off
  §G.1.2 reduces to a per-component DC level-shift + clamp with no
  cross-component coupling, so the reassembly reconstructs each
  component in its own `i32` (5-3) or `f64` (9-7) lane and re-interleaves
  the lanes back into SIZ component order via a per-component lane tag. A
  mixed-kernel tile that *also* signals an MCT is rejected (previously
  *all* mixed-kernel tiles were rejected as `Error::NotImplemented`).
  Validated end-to-end by a clean-room assembler that splices a 5-3 and
  a 9-7 single-component stream into one CPRL two-component codestream
  (component-1 `COC` selecting the 9-7 kernel, `QCC` carrying its
  quantisation) and asserts each component reconstructs identically to
  its standalone single-component decode, plus a rejection test for the
  `Rmct = 1` mixed-kernel case.
* **Clean-room round 370 (2026-06-25).** **End-to-end validation of the
  relocated-header (`PPT` / `PPM`) decode path.** The tier-2 geometry +
  enumeration + walk half of `decode_tile` was factored into a reusable
  `build_tile_packet_plan` / `walk_tile_packet_headers` /
  `decode_tile_from_plan` split (no behavioural change — all prior
  fixtures stay pixel-exact). A clean-room transcoder built on the plan
  relocates a real single-tile-part fixture's in-stream packet headers
  into a `PPT` segment (and, separately, a main-header `PPM`); five new
  end-to-end tests decode the transcoded streams and assert **pixel-
  identical** output versus the in-stream originals across the 5-3
  lossless and 9-7 irreversible multi-resolution paths, plus a
  `PPM` + `PPT` mutual-exclusion rejection.
* **Clean-room round 370 (2026-06-25).** **Relocated packet headers —
  main-header `PPM` (T.800 §A.7.4).** Building on the `PPT` path, a
  `PPM` marker segment in the main header — which moves *all* tiles'
  packet headers into the main header — is now decoded. A
  `collect_main_header_ppm` re-scan gathers every `PPM` segment, orders
  them by `Zppm` (gap / duplicate rejected), concatenates their `Ippm`
  payloads, and splits the result into the per-tile-part
  `(Nppm, Ippm)` series — including the case where an `Nppm` length
  prefix or its `Ippm` run straddles a `PPM` segment boundary. The
  decode driver maps each tile's tile-parts to their relocated buffer
  by codestream ordinal, concatenates them in `TPsot` order, and feeds
  the result to the separate-buffer packet walk. `PPM` alongside `PPT`
  is rejected as malformed (§A.7.4 mutual exclusion). `PPM` no longer
  returns `Error::NotImplemented`. Six unit tests cover the
  single-segment / multi-tile-part split, `Nppm`-straddles-boundary
  reconstruction, `Zppm` ordering, and the gap / truncated-run faults.
* **Clean-room round 370 (2026-06-25).** **Relocated packet headers —
  `PPT` (T.800 §A.7.5).** The tier-2 packet-header walk gained a
  separate-buffer mode (`walk_packet_headers_separate`) for the case
  where a tile's packet headers have been moved out of the bit stream
  into one or more `PPT` marker segments. The decode driver now gathers
  every `PPT` `Ippt` payload across the tile's tile-parts, orders them
  by `Zppt` (a gap or duplicate in the `0..N` run is rejected as a lost
  / mis-ordered segment), concatenates them, and decodes each packet's
  header from that buffer while the tile body supplies only the packet
  data. The §A.8.1 / §A.8.2 framing split is honoured: when `SOP` is
  allowed it sits in the body before each packet's data (and its `Nsop`
  is still validated against the running ordinal), while a required
  `EPH` sits in the relocated header buffer after each header. `PPT` is
  no longer rejected with `Error::NotImplemented`. A walker-equivalence
  unit test proves the relocated walk reproduces the in-stream walk
  byte-for-byte (same contributions, same segment lengths) with correct
  per-packet body offsets, plus `SOP`-in-body / `EPH`-in-header framing,
  body-`Nsop` mismatch rejection, and the `Zppt` order / gap / duplicate
  checks.
* **Clean-room round 357 (2026-06-21).** **Decode-robustness:
  progression order change (`POC`), predictable termination, and SOP
  `Nsop` validation.** Three self-contained features wired into the
  decode driver:
  * **§A.6.6 `POC`.** The §B.12.2 progression-order-change volume
    enumerator (already implemented and unit-tested) now reaches the
    decode path: a `collect_main_header_poc` re-scan plus a tile-part
    `POC` resolver lower the governing marker — under the §A.6.6
    precedence `Tile-part POC > Main POC > Tile-part COD > Main COD` —
    into a `PocVolume` list that drives the per-tile packet enumeration.
    `POC` is no longer rejected with `Error::NotImplemented`. Five
    end-to-end fixture-injection tests prove pixel-exact decode across
    the layer-keyed (LRCP, multi-layer), position-keyed (RPCL),
    multi-component sub-range, and tile-part-precedence paths.
  * **§D.4.2 predictable termination (Table A.19 bit 4).** Each
    terminated MQ codeword segment is validated to land exactly on the
    §B.10.7 segment boundary; a stream that signals predictable
    termination but whose segments were not §D.4.2-flushed (or is
    truncated) is rejected rather than silently mis-decoded. Forced off
    for HT code-blocks per T.814 Table A.13.
  * **§A.8.1 `Nsop` validation.** When SOP framing is enabled, each
    SOP's `Nsop` is checked against the running per-tile packet ordinal
    (rolling over at 65 536), surfacing a desynchronised / lost packet;
    the per-packet-optional SOP rule is honoured.

* **Clean-room round 351 (2026-06-20).** **HTJ2K multi-code-block
  coverage + CxtVLC transcription audit.** Three new bit-exact HTJ2K
  fixtures exercise the previously-untested **multiple-HT-code-blocks-
  per-sub-band** path: a 64×64 / 1-decomposition image with 16×16
  blocks (a 32×32 band tiling into four 16×16 HT blocks), a 128×128 /
  4-decomposition image whose high-pass bands each carry several 32×32
  HT blocks, and an irreversible (9-7) 64×64 / 3-decomposition
  multi-block stream — all reconstruct sample-exact against
  `ojph_expand`. The Annex C CxtVLC tables in `src/ht_tables.rs` were
  audited against the T.814 spec listing and confirmed **byte-identical**
  (all 444 + 358 entries). Every §7.1–§7.3 procedure (the bit-stream
  readers, MEL decoder, U-VLC, quad contexts, predictors, MagSgn value
  recovery and the first-line-pair special case) was re-verified
  faithful to the spec text. One reproducible **HT corner bug** was
  characterised but not isolated: a *small, very-high-energy* HT
  code-block — as occurs in the high-pass sub-bands of a
  **non-power-of-two** image dimension — over-reads the §7.1.2 MagSgn
  bit-stream and surfaces `Error::HtCorruptSegment`. The minimal
  reproducer is a 7×9 (or 10×10) reversible HT sub-band block whose
  decoded per-quad `U_q` climbs above the sub-band `Mb` despite every
  individual procedure matching the spec; isolating the divergence needs
  a clean-room per-quad MagSgn / VLC bit-position reference trace (filed
  as a docs gap). Power-of-two block geometries (8/16/32/64) decode
  bit-exact regardless of energy.

* **Clean-room round 347 (2026-06-20).** **High-Throughput JPEG 2000
  (HTJ2K) block decoder** — ITU-T T.814 | ISO/IEC 15444-15:2019,
  decoded end-to-end. A new `src/ht.rs` module implements the full
  clause-7 HT block-decoding algorithm and a `src/ht_tables.rs` carries
  the Annex C CxtVLC tables (444 + 358 entries, transcribed verbatim
  from the spec). Landed:
  - §7.1.1 HT cleanup segment recovery (`Scup` / `Pcup`, the `modDcup`
    rewrite) and the §7.1.2–7.1.6 bit-stream recovery state machines:
    MagSgn (forward, little-endian), MEL (forward, big-endian), VLC
    (reverse byte order, little-endian), SigProp (forward) and MagRef
    (reverse) — each honouring the spec's `0xFF`-stuffing rule.
  - §7.3.3 MEL adaptive run-length symbol decoder + Table 2 `MEL_E`.
  - §7.3.5 context-adaptive VLC matcher; §7.3.6 U-VLC
    prefix/suffix/extension with the first-line-pair both-offset MEL
    special case (Formulae 3/4 and the `u_q1 > 2` raw-bit shortcut).
  - §7.3.5 / §7.3.7 quad coding contexts (Formulae 1/2) and exponent
    predictors (Formulae 5/6) over the §7.2 quad scan; §7.3.8 MagSgn
    value recovery (`m_n`, `i_n`, `μ_n` / `s_n`).
  - §7.4 SigProp + §7.5 MagRef refinement passes over the §7.4 stripe
    scan, folded into the §7.6 sample output.
  - Decode wiring: the `CAP` marker is parsed and accepted when it
    signals only HTJ2K (Pcap bit 15); the `SPcod` / `SPcoc` bit-6 flag
    (T.814 §A.4) routes each code-block to the HT decoder and forces the
    Annex D Table A.4 bypass / termination / context-reset /
    segmentation flags off (they do not apply to HT code-blocks).
  - New `Error::HtCorruptSegment` for the §7.1.1 `error()` state, and
    `CodeBlockStyle::high_throughput()` / `ht_mixed()`.

  Validated **bit-exact** against the `ojph_compress` / `ojph_expand`
  black-box validator across grayscale 8×8 (1 decomp), grayscale 32×24
  (3 decomp), RGB 24×24 (RCT, 2 decomp) and irreversible 9-7 lossy
  fixtures. Covers the SINGLEHT / HTONLY / single-HT-set case; MULTIHT
  and placeholder-pass (`P0 > 0`) variants are deferred.

* **Clean-room round 341 (2026-06-19).** **§D.6 selective
  arithmetic-coding bypass** (T.800 Table A.19 Scod bit 0). The
  code-block-style bypass bit is now decoded instead of rejected with
  `Error::NotImplemented`. From bit-plane 5 onward the
  significance-propagation and magnitude-refinement passes read raw
  (lazy) bits from a §D.6 bit-stuffed stream (§D.6 stuff-bit rule, the
  §D.6 Equation D-2 `signbit = raw_value` sign), while every cleanup
  pass stays arithmetic-coded. The code-block contribution carves into
  the §B.10.7.2 / Table D.9 AC + raw codeword segments via a new
  `SegmentSplit::Bypass`: the terminated-pass set `T` (fourth cleanup;
  from bit-plane 5 each MR raw and cleanup AC pass, plus the final
  included pass) is keyed off the **absolute** pass index, so it carries
  across layers (`SubBandState::passes_so_far`). A new
  `BitPlaneSequencer::decode_passes_raw` drives the raw spans through a
  `RawBitReader`; the tier-1 driver alternates a fresh `MqDecoder` (AC
  spans) and `RawBitReader` (raw spans) on one continuous §D.3 schedule.
  Bit-2 ("termination on each coding pass") composes with bypass per the
  §D.6 prose (every pass terminated, both raw passes included). The raw
  spans honour the §D.4.1 / §D.6-NOTE-2 `0xFF`-fill model via a new
  `RawBitReader::new_with_d4_1_fill`: once a span's stored bytes run out
  the reader extends it with synthesised `0xFF` (stuff-bit rule applied)
  so a truncated / in-progress raw pass still decodes. Pinned by new
  pixel-exact `gray-40x40-bypass-53.j2k` (5-3 lossless) and
  `gray-40x40-bypass-tiled-53.j2k` (2×2 tiles) fixtures, a black-box-
  tracked `gray-40x40-bypass-97.j2k` (9-7 irreversible) fixture, and
  Table D.9 span-split + `0xFF`-fill unit tests.
* **Clean-room round 338 (2026-06-19).** **Tile-part header coding
  overrides** (T.800 §A.6.1 / §A.6.2 / §A.6.4 / §A.6.5 / §A.6.3). A
  tile's first tile-part (`TPsot = 0`) `COD` / `COC` / `QCD` / `QCC` /
  `RGN` markers are now honoured per tile instead of being rejected
  wholesale with `Error::NotImplemented`. The coding parameters are
  resolved **per tile** by layering the tile-part overrides on the
  resolved main-header defaults along the §A.6 precedence chains
  `Tile-part COC > Tile-part COD > Main COC > Main COD` and
  `Tile-part QCC > Tile-part QCD > Main QCC > Main QCD`: a tile `COD`
  supersedes the main `COD` **and** the main `COC`s for the whole tile
  (only the tile `COC`s then refine it per component), and the
  quantisation chain mirrors that shape; a tile `RGN` overrides the main
  ROI shift for its component. A new `resolve_tile_coding` walks one
  tile's `TilePartMarker`s into a `ResolvedTileCoding`
  (`CodingParams` + per-component `ComponentCoding` / `ComponentQuant` +
  `roi_shift`) that `decode_tile` consumes unchanged; the
  `CodingParams` build is factored into `coding_params_from_cod` so a
  tile `COD` that changes the global progression / layers / SOP-EPH /
  Table A.19 style is re-derived, and the §D.6 bypass rejection follows
  the tile `COD`. The §A.6 "overrides only in `TPsot = 0`" rule is
  enforced (a `COD` / `COC` / `QCD` / `QCC` / `RGN` / `POC` in a later
  tile-part of the same tile is rejected as malformed), as are the §A.6
  "at most one `COD` / `QCD` per header" and the per-component
  duplicate / out-of-range / divergent-style faults. Tile-part `POC` /
  `PPT` overrides remain `NotImplemented`. 11 new `resolve_tile_coding`
  unit tests pin the precedence (no-override identity; tile `COD`
  supersedes; tile `COC` outranks tile `COD`; tile `COC` alone; tile
  `QCD` supersedes; tile `QCC` outranks tile `QCD`; tile `QCC` alone;
  tile `RGN` per-component override; bypass-style rejection; duplicate
  `COD` rejection; `POC` not-implemented), plus four end-to-end
  injection tests that splice a tile-part override into the gray 5-3
  fixture's first tile-part header (`Psot` grown to match): a redundant
  tile `COD` and a redundant tile `QCD` restating the main-header values
  decode **pixel-exact** (proving the override is honoured, not
  ignored-then-mis-decoded), a zero-shift Maxshift tile `RGN` is a §H.1
  identity, and a tile `COD` setting the §D.6 bypass style bit is
  rejected `NotImplemented`. Sourced only from `docs/image/jpeg2000/`
  (T.800 §A.6.1–§A.6.5, §A.4.2 Table A.5). Suite total 603 (581 lib + 22
  e2e, was 588).

* **Clean-room round 334 (2026-06-18).** **Main-header `RGN`
  region-of-interest (Maxshift) decode** (T.800 §A.6.3 / §H.1). A
  main-header `RGN` is now parsed and honoured instead of rejected with
  `Error::NotImplemented`. A new `collect_main_header_rgn` walker
  (mirroring `collect_main_header_qcc` / `_coc`) re-reads the
  length-skipped `RGN` segments, and `resolve_component_roi_shift`
  resolves a per-component implicit-ROI scaling value `s` (`SPrgn`),
  rejecting a duplicate or out-of-range `Crgn` and any non-Maxshift
  `Srgn ≠ 0` style. The tier-1 driver runs each ROI component's
  code-blocks against the **increased** coded bit budget
  `M'b = Mb + s` (zero-bit-plane bound and pass-count cap included),
  and a new `CodeBlock::apply_roi_maxshift(mb, s)` applies the §H.1
  three-branch de-scaling per coefficient before reassembly: §H.1
  step 2 (`Nb < Mb`) re-anchors the magnitude to the background `Mb`
  (`m >> s`) leaving `Nb` unchanged; step 3 (ROI, top `Mb` MSBs
  non-zero) keeps the top `Mb` bits and caps `Nb = Mb`; step 4
  (background, top `Mb` MSBs zero) leaves the magnitude and drops
  `Nb` to `max(0, Nb − s)` per Equation H-2. A new per-coefficient
  `roi_nb` override on `CodeBlock`, consulted by `effective_nb`,
  carries the §H.1-remapped `Nb(u, v)` into the §E.1 reconstruction.
  Five tier-1 unit tests pin the three §H.1 branches, the zero-shift
  identity, and the `Nb = P + decoded` gating; two e2e tests inject a
  main-header `RGN` into `gray-17x13-53` — a zero-shift Maxshift
  (`Srgn = SPrgn = 0`) decodes pixel-exact (§H.1 identity), and a
  `Srgn = 1` non-Maxshift style is rejected as `NotImplemented`.
  Sourced only from `docs/image/jpeg2000/` (T.800 §A.6.3, §H.1, §E.1,
  §D.2.1, §B.10.5).

* **Clean-room round 329 (2026-06-18).** **Main-header `COC`
  per-component coding-style override** (T.800 §A.6.2, `Main COC >
  Main COD`). A main-header `COC` is now parsed and honoured instead of
  rejected with `Error::NotImplemented`: each component's decomposition
  levels `NL`, code-block size (`xcb` / `ycb`), precinct partition and
  wavelet kernel are resolved independently and threaded through the
  per-component resolution-level geometry, precinct / code-block
  enumeration, quantisation-table derivation, tier-1 decode and the
  §F.3.1 inverse-DWT cascade. A new `collect_main_header_coc` walker
  (mirroring `collect_main_header_qcc`) re-reads the length-skipped
  `COC` segments, and `resolve_component_coding` applies the §A.6.2
  precedence, rejecting a duplicate or out-of-range `Ccoc`. The
  `CodingParams` struct now holds only the genuinely global `COD`
  knobs (layers, progression order, MCT, SOP/EPH); the per-component
  style lives in a resolved `Vec<ComponentCoding>`. The Table A.19
  code-block **style** byte is held global (a `COC` that diverges from
  the `COD` style is `NotImplemented`, since it would need a
  per-component §B.10.7 segment split), and a `COC` that gives
  different components different wavelet kernels is rejected before the
  Annex G MCT (which mixes the first three planes and so requires a
  single shared kernel). Two pixel-exact e2e tests inject a redundant
  `COC` restating the `COD` — one single-component (`gray-17x13-53`),
  one multi-component under RCT (`rgb-16x16-rct-53`, `Ccoc = 1`) — plus
  five `resolve_component_coding` unit tests (default / override /
  out-of-range / duplicate / divergent-style rejection).
* **Clean-room round 324 (2026-06-16).** **Table A.19 `termination on
  each coding pass` style bit** (Scod bit 2, `0x04`; T.800 §D.4.2). A
  code-block whose `COD.SPcod` code-block-style byte sets this bit is
  now decoded instead of being rejected with `Error::NotImplemented`.
  Every coding pass is flushed into its own terminated §C.3 codeword
  segment, so the §B.10.7.2 multiple-codeword-segment length signalling
  is honoured: the packet reader reads `K = passes` lengths per included
  contribution, with the increase-`Lblock` prefix signalled **once**
  before the first length and each width set to `Lblock`
  (`floor(log2 1) = 0` widening). A new `SegmentSplit` enum
  (`Single` / `PerPass`) threads the COD style decision through
  `walk_packet_headers` / `decode_packet_header`. The tier-1 driver now
  decodes each code-block across its per-segment byte slices, opening a
  fresh `MqDecoder` per terminated pass (§D.4.1 `0xFF`-fill synthesised
  per segment) while the Annex D context array persists across the
  per-pass boundaries; the default single-segment / context-reset path
  still concatenates a code-block's cross-layer contributions into one
  continuous MQ run. `decode_codestream` threads the flag through
  `CodingParams` and drops it from the rejected set; §D.6 selective
  arithmetic-coding bypass remains rejected (its raw-bit / lazy SP-MR
  region is not wired yet). One pixel-exact e2e fixture
  (`gray-40x40-termall-53.j2k`, lossless 5-3, COD bit 2 set, COM
  scrubbed, black-box-encoded) plus two §B.10.7.2 length-reader unit
  tests. Suite total 574 (560 lib + 14 e2e, was 572).
* **Clean-room round 320 (2026-06-16).** **Table A.19 `reset of context
  probabilities on coding pass boundaries` style bit** (Scod bit 1,
  `0x02`; T.800 §C.3.6 / §D.4, Annex J §J.18). A code-block whose
  `COD.SPcod` code-block-style byte sets this bit is now decoded instead
  of being rejected with `Error::NotImplemented`. Unlike the §C.3
  termination and §D.6 bypass bits — which split the code-block
  contribution into multiple §B.10.7.2 codeword segments — context reset
  leaves the MQ arithmetic stream continuous (a single §B.10.7.1
  segment), so only the Annex D context array is re-initialised to its
  Table D.7 states at every coding-pass boundary. `BitPlaneSequencer`
  gains a `reset_context_probabilities` toggle
  (`with_reset_context_probabilities`); `decode_passes` restores the
  context array after each pass when it is set. `decode_codestream`
  threads the flag through `CodingParams` and drops it from the rejected
  set; the §D.6 bypass and §D.4.2 per-pass-termination bits remain
  rejected. Five unit tests pin the builder, flag composition, the
  per-pass-reset oracle (matched against manual reset-between-passes
  calls over one shared MQ segment), and the observable divergence from a
  no-reset decode. Suite total 571 (558 lib + 13 e2e, was 566).
* **Clean-room round 315 (2026-06-15).** **Main-header `QCC`
  per-component quantization override** (T.800 §A.6.5). A main-header
  `QCC` segment is now honoured instead of being rejected with
  `Error::NotImplemented`: `decode_codestream` re-scans the main-header
  span (`collect_main_header_qcc`) and resolves each component's
  quantisation under the §A.6.5 `Main QCC > Main QCD` precedence
  (`resolve_component_quant`), so a stream that quantises one component
  differently from the rest decodes correctly. The per-component
  `(style, guard bits, step sizes)` triple drives `resolve_band_quant`,
  and the Table A.28 transform/style pairing check
  (reversible 5-3 ↔ no-quantisation, irreversible 9-7 ↔ scalar) now
  runs against each component's resolved style rather than one global
  value. A duplicate `QCC` for the same component or an out-of-range
  `Cqcc` is rejected as malformed (§A.6.5). `COC`, `RGN`, `POC`, `PPM`,
  `CAP` remain rejected. A new end-to-end test injects a `QCC` mirroring
  the gray 5-3 fixture's `QCD` byte-for-byte and confirms the decode
  stays pixel-exact; four unit tests pin the override / default /
  duplicate / out-of-range resolution. Suite total 566 (553 lib + 13
  e2e, was 561).

## [0.0.14](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.13...v0.0.14) - 2026-06-15

### Other

- pin multi-layer reassembly end-to-end (5-layer LRCP fixture)
- per-coefficient §D.2.1 Nb(u,v) for rate-truncated reconstruction
- fix inverted §B.7 Eq B-17/B-18 code-block-exponent branch (multi-precinct decode)
- wire §B.12.1.3–5 RPCL / PCRL / CPRL position-keyed progression orders
- state provenance positively across module heads, CHANGELOG, and fuzz harness
- top-level T.800 end-to-end wiring (decode_j2k) + §D.3.4 cleanup-pass π membership fix
- i64-widened §G.2 reversible-path threading (round 281)
- §G.3 multi-component irreversible reconstruction dispatcher
- §G.2 multi-component reversible reconstruction dispatcher
- §G.1.2 NOTE i64-widened dynamic-range clip (Ssiz ≥ 32)
- §G per-tile three-component reconstruction threading (Annex G)
- drop release-plz.toml — use release-plz defaults across the workspace
- §B.12 walker → BlockSource bridge (WalkerBlockSource)
- §D.4.2 predictable-termination check + Scod bit-4 toggle
- §D.4.2 termination dispatch + Table D.9 schedule classifier
- §D.6 selective arithmetic-coding bypass raw-bit reader + raw-mode SP/MR
- §D.7 vertically-causal context formation toggle
- §D.5 segmentation symbol + Table A.19 code-block-style flags
- §F.3.1 IDWT cascade across resolution levels
- complete §G.1 DC level-shifting surface (forward + i64 + signed-aware + clip)
- T.800 Annex G multi-component transform (inverse RCT + inverse ICT)

### Added

* **Clean-room round 309 (2026-06-15).** **Multi-layer decode pinned**
  — closes the follow-up named since round 295. The §B.10.4 inclusion
  tag tree, §B.10.7.1 `Lblock` state and per-code-block already-included
  flag are carried per precinct across the §B.12 layer passes by
  `packet::walk_packet_headers`; the top-level `decode::decode_tile`
  accumulates each code-block's coding passes (and the §B.10.5
  zero-bit-plane count on first inclusion) across every layer it
  contributes to, concatenating the codeword-segment bytes into the
  single §C.3 segment the tier-1 driver decodes. A code-block that first
  becomes included in a later layer and refines across the layers above
  it is therefore reconstructed exactly. No code change was needed — the
  path was already correct; the follow-up's "remains broken" note was
  stale. A new committed end-to-end fixture (`gray-64x64-multilayer-53`:
  64×64 gray, lossless 5-3, NL = 2, 16×16 code-blocks, single precinct,
  LRCP, five quality layers, deterministic source with a high-frequency
  `(x ^ y)` term that spreads each block's passes across all five layers
  — 22 cross-layer refinement events and 16 first-inclusions above layer
  0 observed on the stream) decodes **pixel-exact**. The fixture was
  encoded / COM-scrubbed with an opaque CLI codec used strictly as a
  black box. Suite total 561 (549 lib + 12 e2e, was 560).

### Fixed

* **Clean-room round 302 (2026-06-14).** **Per-coefficient `Nb(u, v)`**
  for rate-truncated reconstruction. The tier-1 decoder now tracks the
  §D.2.1 per-coefficient decoded-magnitude-bit count: every §D.3 coding
  pass (significance propagation, magnitude refinement, cleanup — AC
  and §D.6 raw variants) increments a per-coefficient counter whenever a
  magnitude MSB is drawn for that coefficient (including the zero bits a
  zero-context cleanup or a run-length-escape column decodes). Under a
  **completed** bit-plane every coefficient gains exactly one bit, so a
  non-truncated block keeps a uniform `Nb = Mb`; when a packet header
  cuts the decode mid-bit-plane the counts diverge — the coefficients
  the final partial pass reached carry one more decoded bit than those
  it did not, which is precisely the per-coefficient `Nb(u, v)` of the
  §E.1.1.2 NOTE. `CodeBlock::set_zero_bit_planes` records the §B.10.5
  `P`; `CodeBlock::effective_nb(u, v, fallback)` returns
  `P + decoded_bits(u, v)` (or the uniform fallback for a
  test-constructed block with no passes run). `reassemble_subband_5x3`
  / `_9x7` lift each coefficient by its own `r · 2^(Mb − Nb(u, v))`
  midpoint (Equation E-6 / E-8) instead of one per-block value. Effect:
  the committed rate-truncated 9-7 fixture (`gray-32x32-97.j2k`, 4:1
  truncation, passes cut mid-bit-plane) now decodes within the same
  ±1 floating-point latitude as the full-quality decode — its
  end-to-end test bound tightens from max ≤ 16 / mean ≤ 4 (the
  per-block-`Nb` approximation pinned through round 295) to
  max ≤ 1 / mean ≤ 0.05. 6 new tier-1 unit tests pin the decoded-bit
  counting (suite total 560: 549 lib + 11 e2e).

* **Clean-room round 295 (2026-06-14).** **Multi-precinct decode** —
  the §B.7 Equation B-17 / B-18 effective code-block exponent had its
  `r = 0` and `r > 0` branches inverted. Per the spec, `xcb' =
  min(xcb, PPx)` at the `NLLL` band (`r = 0`) and `xcb' =
  min(xcb, PPx - 1)` at every higher resolution level (`r > 0`); the
  implementation applied `PPx - 1` at `r = 0` and `PPx` at `r > 0`.
  Harmless while precincts stayed at the default maximum (`PPx = 15`),
  but with small user-defined precincts the `r = 0` LL band was split
  into the wrong number of code-blocks, desynchronising the §B.10.8
  packet-header walk and corrupting the image. `geometry::
  derive_code_block_dimensions` now matches the equation; the
  redundant second clamp in `derive_precinct_code_blocks` is documented
  as a defensive no-op. A new end-to-end fixture (40×40 gray, lossless
  5-3, NL = 2, 8×8 code-blocks, 16×16 precinct cells — multiple
  precincts per sub-band, 2×2 code-blocks per precinct) decodes
  pixel-exact; five inverted geometry unit tests were corrected to the
  spec branch (suite total 554). Multi-**layer** reassembly across
  precincts remains a separate known follow-up.

### Added

* **Clean-room round 288 (2026-06-13).** **Position-keyed progression
  orders wired into the top-level decode.** `decode::decode_j2k` now
  dispatches the three §B.12.1.3–5 position-keyed orders — **RPCL**
  (resolution level-position-component-layer), **PCRL**
  (position-component-resolution level-layer) and **CPRL**
  (component-position-resolution level-layer) — through the
  `progression::{rpcl,pcrl,cprl}_packet_order` drivers (already
  present, now reachable end-to-end) by building one
  `ComponentPositionInfo` per component alongside the existing
  LRCP / RLCP `ComponentProgressionInfo`. The per-resolution
  `ResolutionPrecinctLayout` is derived from the tile-component
  geometry (`num_wide` / `num_high` from the §B.6 precinct partition;
  the §B.6 anchor `floor(trx0 / 2^PPx)` = `trx0 >> ppx`; `trx0` /
  `try0` / `ppx` / `ppy`), and the component sub-sampling
  `XRsiz` / `YRsiz` comes from SIZ. Per the §B.12.1.3–5 requirement
  that `XRsiz` / `YRsiz` be powers of two for these orders, a
  non-power-of-two factor with a position-keyed order is rejected
  with `Error::NotImplemented` rather than mis-ordered. Three new
  fixture-driven end-to-end tests (suite total 553, was 550):
  48×32 three-component lossless 5-3, MCT off, 3 resolution levels,
  one each in RPCL / PCRL / CPRL — all **pixel-exact** on every plane
  (encoded / COM-scrubbed via an opaque CLI codec used strictly as a
  black box). Only LRCP / RLCP were wired before; RPCL / PCRL / CPRL
  previously returned `NotImplemented`.
* **Clean-room round 284 (2026-06-12).** **Top-level decode wiring**
  — `decode::decode_j2k(bytes) -> DecodedImage` (and
  `decode_codestream` for pre-parsed input) composes the §A parse,
  §B.12 LRCP / RLCP packet enumeration, §B.10 packet-header walk,
  §C/§D tier-1 decode, Annex E reassembly, §F.3.1 inverse-DWT
  cascade, and Annex G inverse MCT + DC level shift into one
  end-to-end raw-codestream decode: per-tile (any tile grid,
  multiple tile-parts in `TPsot` order), both kernels (5-3 +
  no-quant, 9-7 + scalar derived/expounded), MCT on/off,
  per-component `XRsiz` / `YRsiz` planes, SOP / EPH framing.
  Unsupported tools (`COC` / `QCC`, tile-part `COD` / `QCD`
  overrides, `RGN`, `POC`, `PPM` / `PPT`, RPCL / PCRL / CPRL,
  segmentation-changing Table A.19 style bits) are rejected with
  `NotImplemented` instead of mis-decoding. The historical
  `decode_jpeg2000` byte-vector entry point now decodes (interleaved
  8-bit output). The `registry` feature installs a real framework
  `Decoder` (`jpeg2000` id, `.j2k` / `.j2c` extension hints,
  Gray8 / Rgb24 / Rgba packed output) plus a `make_decoder` factory.
  Committed end-to-end fixtures pin the path: 5-3 lossless gray /
  multi-tile gray / RGB-with-RCT are pixel-exact against the
  deterministic sources; full-quality 9-7 is within ±1 of a
  black-box reference decode; a rate-truncated 9-7 stream is pinned
  at max ≤ 16 / mean ≤ 4 pending per-coefficient `Nb(u, v)`.

* **Clean-room round 281 (2026-06-12).** T.800 §G.2 **`i64`-widened
  reversible-path threading** — the `Ssiz ≥ 32` mirror of
  `reconstruct_tile_components_5x3`, closing the "i64 threading
  composition" followup. Table A.11 admits `Ssiz` up to 38 bits; the
  `i32` threading surface caps at 31 because the
  `1 << (Ssiz - 1)` level-shift constant and the `[0, 2^Ssiz - 1]`
  clamp endpoint stop being representable. The widened entry point
  composes the `*_i64` primitives that landed in earlier rounds into
  the same Figure G.1 / G.2 sequence one word wider.
  * `mct::inverse_rct_i64` / `mct::forward_rct_i64` — the §G.2.2 /
    §G.2.1 equation triples (G-6..G-8 / G-3..G-5) on `i64` slices,
    same arithmetic-right-shift `⌊·/4⌋` floor convention as the
    `i32` pair. The §G.2.1 NOTE's one-bit `Y1` / `Y2` precision
    growth means a 38-bit component needs 39-bit transform
    coefficients — far inside `i64`, so no wrapping can fire on any
    legal Table A.11 input.
  * `mct::reconstruct_tile_components_5x3_i64(c0, c1, c2,
    descriptors, mode)` — accepts the full Table A.11
    `precision ∈ 1..=38` window (a modest-precision component
    sharing an `i64` staging buffer flows through unchanged).
    `mode == Rct` enforces the §G.2 prologue "same separation and
    bit-depth" rule on the three descriptors then runs
    `inverse_rct_i64`; `mode == None` is the Figure G.2 path. Each
    component then takes the §G.1.2 Eq. G-2 inverse DC level shift
    (unsigned only, per the prologue) and the §G.1.2-NOTE
    `clamp_to_dynamic_range_i64` clip. `Ict` is rejected
    (`Error::NotImplemented` — 9-7 / `f32` surface); shape and
    precision preflight reject before anything mutates.
  * 13 new lib tests: §G.2.1 / §G.2.2 worked-example parity for the
    `i64` RCT pair; `i32`-vs-`i64` inverse-RCT sample parity across
    negative-sum floor probes; forward→inverse reversibility on
    `±2^37`-scale probes (unrepresentable on the `i32` surface);
    threading parity with the fixed-arity `i32` entry point on the
    8-bit worked example; full encoder-side round-trip at
    `Ssiz = 36` (forward shift + forward RCT → threading recovers
    exactly); 38-bit `None`-mode level-shift + clamp endpoints;
    signed 32-bit clamp-only path; RCT prologue
    unequal-precision / mixed-signedness rejections; ICT-mode
    rejection; slice-length + descriptor-count rejections;
    mixed `(8, 32, 38)` precision-window acceptance with `0` / `39`
    / `255` rejection. Suite total: 535 lib tests (was 522).

* **Clean-room round 278 (2026-06-11).** T.800 §G.3
  **multi-component irreversible reconstruction dispatcher** — the
  9-7 / `f32` mirror of round 273's
  `reconstruct_tile_components_5x3_multi`, closing the §G multi
  surface for both kernels. §G.3 carries the same "applied to the
  first three components of an image (indexed as 0, 1 and 2)"
  wording as §G.2, so the ICT runs on `(0, 1, 2)` while components
  with index `≥ 3` flow through the Figure G.2 placement (round +
  level-shift + clamp only).
  * `mct::reconstruct_tile_components_9x7_multi(components, outputs,
    descriptors, mode)` — `components: &mut [&mut [f32]]` paired
    `1:1` with `outputs: &mut [&mut [i32]]` and `descriptors`.
    `mode == Ict` runs the §G.3.2 inverse ICT on the first three
    components (enforcing the §G.3 prologue "same separation and
    bit-depth" rule on those three inputs only), then per component
    rounds ties-to-even into the `i32` output slot (saturating at
    the cast point), level-shifts and clamps per its own
    descriptor; index-`≥ 3` components are never touched by the
    transform. `mode == None` is the pure Figure G.2 path at any
    count `≥ 1`. `Ict` is rejected for `components.len() < 3` (a
    COD marker cannot legally signal an ICT on fewer than three
    components); `Rct` is rejected (`Error::NotImplemented` —
    `i32` / 5-3 surface). Empty collection, count mismatches
    (components vs outputs vs descriptors), ragged component
    lengths, short output slots, and out-of-range precision are all
    rejected up front, before the ICT mutates anything.
  * Shared `round_f32_into_i32` helper factored out of the
    fixed-arity 9-7 entry point — both paths now integerise through
    the same ties-to-even + saturating code.
  * 14 new lib tests: three-component output parity with the
    fixed-arity entry point on the §G.3.1 forward-ICT'd
    `(200, 100, 50)` sample (±1 LSB recovery per the §G.3.2 "no
    required precision" rule); four-component RGBA alpha
    pass-through (10-bit alpha distinct from the 8-bit ICT triple);
    single- / two-component `None`-mode round + level-shift;
    five-component multispectral `None`-mode loop past the
    three-component boundary; `Ict`-rejects-fewer-than-three;
    first-three unequal-precision and mixed-signedness rejections
    with a legal index-3 present; RCT-mode rejection; empty /
    count-mismatch (both flavours) / ragged-length / short-output /
    out-of-range-precision rejections; pathological `1e30` / `-1e30`
    saturation parity with the fixed-arity test. Suite total: 522
    lib tests (was 508).

* **Clean-room round 273 (2026-06-10).** T.800 §G.2
  **multi-component reversible reconstruction dispatcher** — the
  §G.2 generalisation of the fixed-arity three-component threading.
  §G.2 specifies that the RCT "is a decorrelating transformation
  applied to the first three components of an image (indexed as 0, 1
  and 2)"; an image may legally carry any component count `≥ 1`
  (greyscale, two-plane, RGBA, multispectral), so the transform must
  run on `(0, 1, 2)` while components with index `≥ 3` flow through
  the Figure G.2 placement (level-shift + clamp only).
  * `mct::reconstruct_tile_components_5x3_multi(components,
    descriptors, mode)` — `components: &mut [&mut [i32]]` paired
    `1:1` with `descriptors`. `mode == Rct` runs the §G.2.2 inverse
    RCT on the first three components (enforcing the §G.2 prologue
    "same separation and bit-depth" rule on those three inputs only)
    then level-shifts + clamps every component per its own
    descriptor; index-`≥ 3` components are never touched by the
    transform and may each carry a distinct
    `(precision_bits, is_signed)` pair. `mode == None` is the pure
    Figure G.2 path at any count `≥ 1`. `Rct` is rejected for
    `components.len() < 3` (a COD marker cannot legally signal an RCT
    on fewer than three components). `Ict` is rejected
    (`Error::NotImplemented` — wrong / `f32` surface). Empty
    collection, count mismatch, ragged per-component lengths, and
    out-of-range precision (any descriptor, including pass-through)
    are rejected up front.
  * 13 new lib tests: three-component parity with the fixed-arity
    §G.2.1 worked example; four-component RGBA alpha pass-through
    (10-bit alpha distinct from the 8-bit RCT triple); single-
    and two-component `None`-mode level-shift; five-component
    multispectral `None`-mode loop past the three-component
    boundary; `Rct`-rejects-fewer-than-three; first-three unequal
    precision rejection with a legal index-3 present; ICT-mode
    rejection; empty / count-mismatch / ragged-length / out-of-range
    precision rejections. Suite total: 508 lib tests (was 496).

* **Clean-room round 265 (2026-06-09).** T.800 §G.1.2 NOTE
  **`i64`-widened dynamic-range clip** — `Ssiz ≥ 32` mirror of
  `clamp_to_dynamic_range`, completing the `i64` §G.1 primitive set
  alongside the existing `*_dc_level_shift_unsigned_i64` pair.
  * `mct::clamp_to_dynamic_range_i64(samples, precision, is_signed)`
    — `precision ∈ 1..=38` (the full Table A.11 range); unsigned
    clip is `[0, 2^precision - 1]`, signed clip is
    `[-2^(precision - 1), 2^(precision - 1) - 1]`. Out-of-range
    `precision` (`0`, `> 38`) reports
    `Error::InvalidSamplePrecision`. Empty slices are accepted.
  * 11 new lib tests: i32 / i64 endpoint parity at 8-bit unsigned;
    12-bit signed; 32-bit unsigned + signed (the headline reason for
    the `i64` surface — `1_i32 << 32` would overflow); 38-bit
    unsigned + signed (Table A.11 upper bound); 1-bit unsigned
    corner; in-range passthrough; empty-slice ok; out-of-range
    `precision` rejection (`0`, `39`, `255`); composition with
    `inverse_dc_level_shift_unsigned_i64(_, 32)` showing the chain
    pulls overshoot back to `[0, 2^32 - 1]`. Suite total: 496 lib
    tests (was 485).

* **Clean-room round 252 (2026-06-08).** T.800 Annex G **per-tile
  three-component reconstruction threading** — the per-tile glue that
  sits between the §F.3.1 IDWT cascade (`dwt::idwt_5x3` /
  `dwt::idwt_9x7`) and the caller's final per-tile pixel buffer.
  Composes the inverse multi-component transform, the per-component
  inverse DC level shift, and the §G.1.2 NOTE dynamic-range clamp
  into one entry point per kernel.
  * `mct::ComponentDescriptor { precision_bits, is_signed }` — the
    smallest per-component invariant the §G pipeline reads from the
    SIZ marker. Built directly from a parsed `SizComponent` via
    `mct::ComponentDescriptor::from_siz_component(&siz_c)`. Drops the
    two SIZ sub-sampling factors because §G operates per `(x, y)`
    after §B / §F have realised the per-component grid.
  * `mct::InverseMctMode { None, Rct, Ict }` — the SGcod
    multi-component-transform-byte dispatch enum (Table A.17). `None`
    is Figure G.2; `Rct` is Figure G.1 paired with the 5-3 kernel;
    `Ict` is Figure G.1 paired with the 9-7 kernel.
  * `mct::reconstruct_tile_components_5x3(c0, c1, c2, descriptors,
    mode)` — the i32 5-3 / RCT threading entry point. When `mode ==
    Rct`, validates the §G.2 prologue "same separation and bit-depth"
    rule (uniform `(precision_bits, is_signed)` across all three
    descriptors → `Error::InvalidComponentCount` on mismatch), runs
    `inverse_rct`, then per-component runs `inverse_dc_level_shift`
    + `clamp_to_dynamic_range`. When `mode == None`, the inverse RCT
    is skipped and each component is independently level-shifted +
    clamped per its own descriptor (so a `(p, signedness)`-mixed
    tile is supported). `mode == Ict` is rejected with
    `Error::NotImplemented` (wrong kernel pairing — the 9-7 entry
    point owns ICT).
  * `mct::reconstruct_tile_components_9x7(c0, c1, c2, out0, out1,
    out2, descriptors, mode)` — the f32 9-7 / ICT threading entry
    point. Runs the inverse ICT when `mode == Ict` under the same
    "same separation and bit-depth" enforcement, then for each
    component rounds the f32 samples ties-to-even into i32 (with
    saturation at the cast point so a pathological ICT-amplified
    value is well-defined), level-shifts, and clamps. `mode == Rct`
    is rejected with `Error::NotImplemented`.
  * 17 new lib tests cover the threading layer. Recovery checks:
    `(R, G, B) = (200, 100, 50)` round-trips through the §G.2.1
    forward-RCT encoder side then the 5-3 / RCT threading layer back
    to `(200, 100, 50)`; the 256-entry grayscale diagonal `(k, k,
    k)` round-trips exactly across the same path; the analogous
    9-7 / ICT round-trip lands within ±1 LSB of the input (matching
    the §G.3.2 closing-paragraph "no required precision" rule).
    Per-component independence: a `(8, 10, 12)`-bit unsigned tile
    flows through `mode == None` with each component getting its
    own `+2^(p - 1)` shift. Clamp: an oversized DWT output is
    pulled to the unsigned-`[0, 255]` bound; a signed component
    skips the level-shift and gets clamped to `[-128, 127]`.
    Rejection paths: mismatched precision under MCT
    (`InvalidComponentCount`); mismatched signedness under MCT;
    cross-mode misrouting (`Ict` against the 5-3 entry / `Rct`
    against the 9-7 entry, `NotImplemented`); mismatched slice
    lengths (`InvalidMarkerLength`); non-three descriptor count
    (`InvalidMarkerLength`); out-of-range precision
    (`InvalidSamplePrecision`); 9-7 output-slot length mismatch
    (`InvalidMarkerLength`); 9-7 saturation of a 1e30 / -1e30
    pathological f32 input through the cast-saturate then
    wrapping-level-shift then NOTE-clamp chain. Suite total: 485
    lib tests (was 467).

* **Clean-room round 244 (2026-06-07).** T.800 **§B.12 walker →
  `BlockSource` bridge** — the `reassemble::WalkerBlockSource<'a>`
  adapter that fans the §B.12 packet-walker's per-precinct output
  into the per-orientation `Vec<CodedCodeBlock>` slots the §F.3.1
  IDWT cascade (`reassemble_resolution_5x3` / `_9x7`) consumes.
  * `reassemble::WalkerBlockEntry<'a>` — one tier-1 decoded
    code-block paired with its `(sub_band, cbx, cby)` precinct
    coordinate and caller-computed uniform `Nb`. Sub-band index is
    into the §B.9-ordered `PrecinctCodeBlocks::sub_bands` slice;
    `cbx` / `cby` index the `PrecinctSubBand::code_blocks` raster
    grid matching the packet header's §B.10.8 walk order.
  * `reassemble::PrecinctBlocks<'a>` — one precinct's geometry
    (`&PrecinctCodeBlocks`) paired with every tier-1 decoded
    `WalkerBlockEntry` it produced across every layer (§B.10.4 lets
    a block first appear in any layer; entries carry the merged
    final coefficients).
  * `reassemble::WalkerBlockSource::from_precincts(precincts)` —
    collects every `PrecinctBlocks` into per-orientation
    `Vec<CodedCodeBlock>` slots keyed by §B.5 `SubBandOrientation`
    (`LL` / `HL` / `LH` / `HH`). Cross-checks per entry: sub-band
    index + `cbx` / `cby` in bounds against the precinct geometry;
    tier-1 `CodeBlock` dimensions match the precinct's clipped
    placement (§B.7 NOTE); orientation matches Table B.1; no
    duplicate `(precinct_index, sub_band, cbx, cby)` triple. Returns
    `Error::InvalidPacketHeader` / `Error::InvalidMarkerLength` on
    constraint violations.
  * `WalkerBlockSource::len(orientation)` /
    `WalkerBlockSource::is_empty()` — population accessors.
  * `impl BlockSource<'a> for WalkerBlockSource<'a>` — `blocks_for`
    dispatches by `SubBand::orientation` into the matching
    pre-collected slot in O(1); the §F.3.1 cascade per-band
    reassembly call therefore sees a zero-copy slice of the same
    `&'a CodeBlock`s the caller pinned via `WalkerBlockEntry`.
  * 11 new lib tests cover the bridge end-to-end, including the
    rejection paths (out-of-range sub-band index, out-of-range
    `cbx` / `cby`, dimension mismatch, orientation mismatch,
    duplicate-triple), the multi-precinct concatenation order, and
    a byte-identity check against a hand-built direct
    `CodedCodeBlock` slice fed to `reassemble_subband_5x3`. Suite
    total: 467 lib tests (was 456).

* **Clean-room round 241 (2026-06-06).** T.800 §D.4.2 **predictable
  termination** check on `MqDecoder` plus the matching COD / COC
  Table A.19 bit-4 toggle on `BitPlaneSequencer`.
  * `MqDecoder::predictable_termination_satisfied(segment_len)` — the
    decoder-side §D.4.2 validator. Returns `true` iff no synthetic
    `0xFF`-fill was ever consumed and the byte pointer landed on
    exactly `segment_len`, **or** on `segment_len − 1` with `data[BP]
    == 0xFF` (the §C.3.4 BYTEIN rule that parks `BP` on the `0xFF`
    prefix of an end-of-segment marker). The encoder side of §D.4.2
    pushes out `k = (11 − CT) + 1` bits via repeated BYTEOUT calls
    and forbids the optional 0xFF tail-byte elision, so every bit the
    decoder asks for must be materialised in the codestream — the
    check rejects any decoder run that pulled the §C.3.4
    end-of-stream marker fill, which is mutually exclusive with a
    predictably-terminated segment.
  * `MqDecoder::synthetic_fill_used()` — the sticky internal flag
    surfaced for diagnostic introspection. Set the first time BYTEIN
    reads past the end of the input slice (either the `B` lookup or
    the `B1` peek that follows a `0xFF` prefix at end-of-segment) and
    never cleared. Also set by INITDEC when the input is empty.
  * `BitPlaneSequencer::with_predictable_termination(enabled)` /
    `BitPlaneSequencer::predictable_termination()` — builder +
    accessor for the COD / COC Table A.19 bit-4 flag. Default
    `false`. The bit composes with the §D.5 / §D.6 / §D.7 / bit-2
    toggles per the spec's §D.5 NOTE "this can be used with or
    without the predictable termination"; it does not influence
    `next_pass_is_terminated` or `raw_mode_for_next_pass` — those
    dispatch predicates are bit-2 / bit-0 driven.
  * 16 new lib tests covering: synthetic-fill clear on a non-empty
    input; synthetic-fill set by INITDEC on empty input; predictable
    accept when `BP == segment_len`; reject when `BP` is short of
    `segment_len`; reject when `BP > segment_len`; accept the
    BP-parked-on-0xFF-prefix marker case (segment_len = BP + 1);
    reject when synthetic-fill fired; reject `segment_len == 0` when
    `BP > 0`; reject the empty-input segment_len-zero degenerate
    case (synthetic-fill gate priority); synthetic-fill flag
    stickiness; the `0xFF 0xFF` marker stream does not trip
    synthetic-fill (BP parks on the prefix); sequencer bit-4 default
    off; builder monotonicity; bit-4 does not change
    `next_pass_is_terminated` / `raw_mode_for_next_pass` across the
    Table D.9 schedule rows; bit-4 composes with every other
    Table A.19 toggle; bit-4 is invariant across a `decode_packet`
    call. Suite is now 456 lib tests (was 440).

* **Clean-room round 235 (2026-06-05).** T.800 §D.4.2 **termination
  dispatch** surface on `BitPlaneSequencer` — the COD / COC Table A.19
  bit-2 (`termination_on_each_coding_pass`) toggle plus the combined
  classifier that tells a packet reader which passes own their own
  terminated codeword segment under bit-2 alone, bit-0 (§D.6 bypass)
  alone, both bits, or neither.
  * `BitPlaneSequencer::with_termination_on_each_coding_pass(enabled)`
    / `BitPlaneSequencer::termination_on_each_coding_pass()` — builder
    + accessor for the Table A.19 bit-2 flag. Default `false`.
  * `BitPlaneSequencer::next_pass_is_terminated()` — the §D.4.2 /
    Table D.9 dispatch predicate. Returns `true` iff the **next** pass
    (per `next_pass()` / `current_bitplane()`) owns its own terminated
    codeword segment, per the spec's three-way state space: bit-2 →
    every pass terminated (including every §D.6 raw pass); neither
    bit → the default single-segment packet of §D.4.1 (false for
    every pass); bit-0 alone → Table D.9 schedule with the fourth
    cleanup, every bp5+ MR raw, and every bp5+ Cleanup AC pass
    terminated, the bp5+ SP raw passes not, and the bp1/2/3 cleanups
    and pre-bypass SP/MR passes all unterminated.
  * The sequencer itself still drives every pass against the supplied
    `MqDecoder`; termination is a packet-reader-level concern (which
    decoder to feed each pass), not a sequencer-internal one. The
    lower-level `decode_passes` entry point lets a §D.4.2-aware
    caller construct one `MqDecoder` per terminated segment and
    drive the sequencer one pass at a time.
  * 12 new lib tests covering: bit-2 default off; builder
    monotonicity; predicate `false` for every state under no-flags;
    predicate `true` for every state under bit-2 alone; bit-2 wins
    over bit-0 at the bp5 SP boundary; the full Table D.9 row
    schedule under bit-0 alone for `passes_decoded == 0..=12`; the
    bp6 / bp7 SP/MR/Cleanup repeat pattern; bit-2 alone (no bypass)
    terminates every AC pass; the bp4-cleanup gate row isolated; the
    bp1/2/3 cleanups stay unterminated under bypass-only; the
    predicate consults `passes_decoded` and not just `next_pass`;
    §D.5 / §D.7 toggles do not affect the §D.4.2 classification.
    Suite is now 440 lib tests (was 428).

* **Clean-room round 227 (2026-06-04).** T.800 §D.6 **selective
  arithmetic-coding bypass** raw-bit reader plus the raw-mode SP /
  MR coding pass entry points and the sequencer-level toggle.
  * `RawBitReader<'a>` — bit-stuffed raw-bit reader. `read_bit()`
    returns one payload bit MSB-first per byte; after a `0xFF` byte
    the top bit of the next byte is the §D.6 stuff bit and is
    discarded before the next payload bit is produced.
    `bits_consumed()` / `bytes_consumed()` expose progress;
    exhausting the segment surfaces `Error::UnexpectedEof`.
  * `CodeBlock::significance_propagation_pass_raw(bitplane, raw)` —
    raw-mode SP pass. Same §D.1 scan, same "non-zero Table D.1
    context only" filter, same §D.3.3 newly-significant carry, but
    each per-coefficient decision (and sign on a `1`) is read from
    the supplied `RawBitReader`. §D.6 Equation D-2 collapses the
    sign-context XOR — the raw bit is the sign bit directly.
  * `CodeBlock::magnitude_refinement_pass_raw(bitplane, raw)` —
    raw-mode MR pass. Same scan + filter as the AC variant; one raw
    bit per refinable coefficient is OR-ed into `magnitude` at the
    bit-plane's positional weight.
  * `BitPlaneSequencer::with_selective_arithmetic_coding_bypass(enabled)`
    / `BitPlaneSequencer::selective_arithmetic_coding_bypass()` —
    builder + accessor for the §D.6 toggle. Default `false`.
  * `BitPlaneSequencer::raw_mode_for_next_pass()` — dispatch query.
    Returns `true` iff the toggle is on, the next pass is SP or MR,
    and the sequencer has driven at least 10 passes (i.e. the next
    SP / MR pass would fire on bit-plane 5 or later per Table D.9).
    The cleanup pass remains AC for every bit-plane.
  * 18 new lib tests covering: `RawBitReader` MSB-first byte
    packing, byte-boundary crossing, stuff-bit drop after a single
    `0xFF`, consecutive `0xFF` stuff bits, EoF paths (empty input,
    exhaustion, `0xFF`-then-EoF); raw SP pass decoding two
    significant coefficients with §D.6 Eq. D-2 sign reads; raw SP
    pass skipping zero-context coefficients; raw SP pass propagating
    `UnexpectedEof`; raw MR pass refining two already-significant
    coefficients; raw MR pass honouring the §D.3.3 newly-significant
    carry; raw MR pass on a fully-insignificant block; sequencer
    builder monotonicity; `raw_mode_for_next_pass` returning false
    while bypass is off; the pass-state walk from bit-plane 1
    cleanup through bit-plane 5 SP showing AC → AC → raw transition
    at the right place; the toggle-off `decode_packet` matching the
    bare `cleanup_pass` byte-for-byte; and the §D.3.3 carry-clearing
    behaviour on the raw SP pass. Suite is now 428 lib tests (was
    410).

* **Clean-room round 220 (2026-06-03).** T.800 §D.7
  **vertically-causal context formation** toggle wired into the tier-1
  decoder.
  * `CodeBlock::with_vertically_causal_context(enabled)` /
    `CodeBlock::vertically_causal_context()` — builder + accessor.
    When `true`, the §D.3 pass methods (significance propagation,
    magnitude refinement, cleanup) clip the three Figure D.2
    below-row neighbour slots `D2`, `V1`, `D3` to insignificant for
    any coefficient sitting on the **bottom row of its 4-row stripe**
    — exactly the §D.7 worked example ("Figure D.1 bit 15 is decoded
    assuming D2 = V1 = D3 = 0"). Coefficients above the stripe
    bottom retain the full Figure D.2 neighbour read.
  * `BitPlaneSequencer::with_vertically_causal_context(enabled)` /
    `BitPlaneSequencer::vertically_causal_context()` — the
    sequencer-level twin. `decode_passes` / `decode_packet` push the
    toggle onto the supplied `CodeBlock` at the start of every call
    so the COD / COC Table A.19 bit drives the entire packet-level
    pipeline from a single sequencer-level flag.
  * The §D.3.4 cleanup pass's run-length escape now consults the
    §D.7-clipped Table D.1 context label for the column's bottom
    coefficient via the same stripe-aware neighbour read, so the
    run-length decisions stay consistent with the per-coefficient
    SP pass under the toggle.
  * Default `false` everywhere — the round-208 (un-clipped)
    behaviour is byte-for-byte preserved when the toggle is clear.
  * 10 new lib tests covering: both constructor defaults, builder
    monotonicity on both `CodeBlock` and `BitPlaneSequencer`, the
    stripe-aware neighbour read matching the bare `neighbours()`
    everywhere when off, the bottom-row `D2 / V1 / D3` clip when on,
    above-stripe-bottom positions left untouched even with the
    toggle on, the short trailing-stripe corner, idempotent
    sequencer-to-block toggle sync, the `cleanup_pass` byte-for-byte
    baseline match with the toggle off, and a fixture demonstrating
    that the toggle does change the SP pass's coefficient grid when
    the next-stripe row carries significance. Suite is now 410 lib
    tests (was 400).

* **Clean-room round 214 (2026-06-03).** T.800 §D.5 **error-resilience
  segmentation symbol** decoding and the Table A.19 code-block-style
  flag surface.
  * `CodeBlockStyle::from_byte(u8)` decodes the SPcod / SPcoc
    code-block-style byte into six individually-queryable flags
    (`selective_arithmetic_coding_bypass`,
    `reset_context_probabilities`, `termination_on_each_coding_pass`,
    `vertically_causal_context`, `predictable_termination`,
    `segmentation_symbols`) per Table A.19. The two reserved high
    bits are preserved verbatim via `reserved_high_bits`.
  * `Cod::code_block_style_flags()` and `Coc::code_block_style_flags()`
    convenience accessors decode the raw byte that the parser stores.
  * `t1::SEGMENTATION_SYMBOL = 0xA` — the §D.5 reference symbol
    (binary `1010`).
  * `t1::decode_segmentation_symbol(decoder, ctx)` reads four UNIFORM
    decisions MSB-first and verifies the result against
    `SEGMENTATION_SYMBOL`. Returns `Ok(())` on match,
    `Err(Error::SegmentationSymbolMismatch)` otherwise (the §D.5
    "bit-plane carries a bit error" outcome).
  * `BitPlaneSequencer::with_segmentation_symbols(enabled)` builder
    threads the COD / COC flag through to the cleanup-pass branch:
    when on, the sequencer drains the four-bit symbol after every
    cleanup pass against the same `MqDecoder` / context array and
    propagates `SegmentationSymbolMismatch` up through
    `decode_packet` / `decode_passes`. Default off (the cleanup-pass
    flow is byte-for-byte unchanged when the COD / COC flag is
    clear).
  * `Error::SegmentationSymbolMismatch` — new variant carrying the
    §D.5 mismatch outcome.
  * 12 new lib tests covering Table A.19 per-bit decoding,
    all-flags-set, reserved-high-bit preservation, COD parser
    routing, the `0xA` constant, accept / reject sweep over all 16
    4-bit values, UNIFORM context consumption, the
    segmentation-off bit-for-bit oracle match against bare
    `cleanup_pass`, builder threading, and end-to-end sequencer
    propagation of the mismatch. Suite is now 400 lib tests
    (was 388).

* **Clean-room round 208 (2026-06-02).** §F.3.1 **IDWT cascade** added
  to the `reassemble` submodule. The cascade is the §F.3.1
  "iterate 2D_SR over the levLL band, NL times" loop that turns a
  per-resolution-level layout (from
  `geometry::derive_resolution_levels`) and a `BlockSource` into the
  reconstructed tile-component coefficient grid:
  * `reassemble::idwt_5x3(levels, source, mb_per_level, r)` — the
    reversible 5-3 path. Reassembles the NLLL band at `levels[0]`,
    then for each `k = 1..=NL` reassembles the `[HL, LH, HH]` triple
    at `levels[k]` and folds them through `dwt::sr_2d_5x3` with origin
    `(levels[k].trx0, levels[k].try0)`, carrying the resulting LL
    forward to the next iteration. Returns the final
    `Interleaved2D<i32>` at full tile-component resolution.
  * `reassemble::idwt_9x7(levels, source, quant_per_level, r)` — the
    irreversible 9-7 counterpart on `f64`. Same cascade structure;
    the per-band reassembly takes a `SubBandQuantization` rather than
    a bare `Mb` and the 2D sub-band reconstruction runs `sr_2d_9x7`.
  * Handles the NL = 0 corner (no decomposition was applied at the
    encoder) per §F.3.1's "the sub-band a0LL is the output array
    I(x, y)" rule: returns the LL band itself wrapped in an
    `Interleaved2D` of the same extent.
  * 7 new unit tests — NL = 0 / NL = 1 / NL = 2 constant-signal
    round-trips (proving the cascade's LL-carry-forward wiring lines
    up with the inverse 2D_SR's expected input shape), an `(i0, j0)`
    parity differentiation probe (two byte-identical NL = 1 cascades
    that differ only in `(trx0, try0)` — their outputs must diverge,
    proving the cascade forwards the resolution-level origin into
    `sr_2d_5x3`), `mb_per_level` length-vs.-levels-length rejection,
    empty-`levels` rejection, and the 9-7 NL = 0 path. Suite is now
    388 lib tests (was 381).

* **Clean-room round 201 (2026-06-01).** §G.1 **DC level-shifting**
  surface completed in `mct`. New entry points:
  * `mct::forward_dc_level_shift_unsigned(samples, precision)` —
    T.800 §G.1.1 Equation G-1 (`I'(x, y) = I(x, y) − 2^(Ssiz − 1)`).
    `i32` in / `i32` out, `precision ∈ 1..=31`.
  * `mct::forward_dc_level_shift_unsigned_i64(samples, precision)` /
    `mct::inverse_dc_level_shift_unsigned_i64(samples, precision)` —
    `i64`-widened pair covering the full Table A.11 range
    (`precision ∈ 1..=38`). Removes the prior round's `Ssiz ≤ 31`
    cap.
  * `mct::forward_dc_level_shift(samples, precision, is_signed)` /
    `mct::inverse_dc_level_shift(samples, precision, is_signed)` —
    signed-aware dispatchers. `is_signed == true` is a no-op per
    the §G.1.1 / §G.1.2 prologue "unsigned only" rule; otherwise
    forwards to the bare unsigned primitive. Validates `precision`
    against Table A.11 even on the signed pass-through branch.
  * `mct::clamp_to_dynamic_range(samples, precision, is_signed)` —
    the §G.1.2 NOTE's "typical solution" clip to the original
    dynamic range (`[0, 2^Ssiz − 1]` unsigned;
    `[-2^(Ssiz-1), 2^(Ssiz-1) − 1]` signed).
  * 17 new unit tests — §G.1.1 / §G.1.2 8-bit / 12-bit worked
    examples and round-trips, `i64` 32-bit + 38-bit round-trips,
    out-of-range precision rejection on every surface, signed-
    dispatcher no-op probes, and clip helper coverage across
    unsigned 8 / 12 / 31-bit and signed 8 / 16-bit ranges.

* **Clean-room round 195 (2026-05-31).** **Multi-component
  transformation** (T.800 Annex G). New `mct` submodule:
  * `mct::inverse_rct(c0, c1, c2)` — §G.2.2 inverse Reversible
    Component Transform. `i32` in / `i32` out, three slices in place;
    Equations G-6 / G-7 / G-8 with `⌊·/4⌋` realised as an
    arithmetic right-shift of two (floors toward minus infinity per
    the Annex F prologue).
  * `mct::forward_rct(c0, c1, c2)` — §G.2.1 forward RCT (Equations
    G-3 / G-4 / G-5). Encoder-only; exposed so the test battery can
    round-trip §G.2.1 → §G.2.2 without an encoder-side glue layer.
  * `mct::inverse_ict(c0, c1, c2)` — §G.3.2 inverse Irreversible
    Component Transform. `f32` in / `f32` out, the 3×3 inverse-
    Y'CbCr matrix of Equations G-12 / G-13 / G-14 (literals `1.402`,
    `0.34413`, `0.71414`, `1.772`); §G.3.2's closing precision note
    applies.
  * `mct::forward_ict(c0, c1, c2)` — §G.3.1 forward ICT (Equations
    G-9 / G-10 / G-11). Encoder-only; exposed for round-trip tests.
  * `mct::inverse_dc_level_shift_unsigned(samples, precision)` —
    §G.1.2 inverse DC level shift for unsigned tile-components
    (`+2^(Ssiz − 1)`). `precision` clamped to `1..=31` (the `i32`
    shift bound; Table A.11's full `Ssiz ≤ 38` range is deferred to
    an `i64`-widened surface in the tile-reconstruction round).
  * 12 new unit tests — §G.2.1 / §G.2.2 worked examples, RCT
    round-trip across the 8-bit unit axes + a 17-step `0..=255³`
    grid (3 375 triples), negative-sum `⌊·/4⌋` floor probes, ICT
    round-trip within `5e-3` ULPs, the textbook
    `(255, 0, 0) → (76.245, -43.031, 127.5)` Y'CbCr-601 red check,
    length-mismatch / out-of-range-precision rejection, empty-slice
    no-op.

### Fixed

* **§D.3.4 cleanup-pass membership (Table D.10 decision D9).** The
  cleanup pass skipped only *significant* coefficients; it must also
  skip coefficients whose bit was already coded by the same
  bit-plane's significance-propagation pass even when that bit
  decoded as 0. `t1::CodeBlock` now carries per-coefficient π
  pass-membership flags, set by both the MQ and the §D.6 raw SP
  passes, cleared at each SP pass start, honoured by the cleanup
  pass and by the Table D.10 D8 run-length eligibility check. Every
  real encoder stream with more than one coding pass per code-block
  desynchronised without this; the new fixture suite decodes
  bit-exactly with it.

## [0.0.13](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.12...v0.0.13) - 2026-05-30

### Other

- code-block → sub-band scatter + Annex E dequant bridge
- stand up cargo-fuzz harness for parser surface + MQ decoder

### Added

* **Clean-room round 192 (2026-05-30).** **Code-block → sub-band
  reassembly bridge** (T.800 §B.7 / §B.9 + Annex E). New `reassemble`
  submodule:
  * `reassemble::CodedCodeBlock<'a>` — one decoded code-block
    (borrowed `t1::CodeBlock` + its clipped sub-band placement from
    `geometry::PrecinctCodeBlock` + uniform `Nb` per the §B.10.5
    zero-bit-plane truncation model).
  * `reassemble::SubBandQuantization` + `::resolve(precision,
    guard_bits, orientation, step)` — bundles `(εb, µb, Mb, Rb)` so
    Equation E-2 (`Mb = G + εb − 1`) and Equation E-4 (`Rb = RI +
    log₂(gainb)`) are resolved once per (sub-band × component).
  * `reassemble::reassemble_subband_5x3(band, blocks, mb, r)` — the
    reversible path. Scatters each `CodedCodeBlock` into an `i32`
    array sized exactly `(tbx1 − tbx0) × (tby1 − tby0)` via
    `dequant::qb_signed` + `dequant::reconstruct_reversible`
    (Equations E-7 / E-8 — exact integer at `Nb = Mb`, midpoint
    `r · 2^(Mb − Nb)` lift otherwise), truncating toward zero into
    `i32` with saturation at `i32::MIN` / `i32::MAX`.
  * `reassemble::reassemble_subband_9x7(band, blocks, quant, r)` —
    the irreversible path. Equation E-6
    (`Rqb = (qb + sign(qb) · r · 2^(Mb − Nb)) · Δb`) through
    `dequant::reconstruct_irreversible`, output in `f64`.
  * `reassemble::BlockSource<'a>` trait + the blanket impl on
    `&[&[CodedCodeBlock<'a>]]` so the bridge picks the right group
    per `SubBandOrientation` regardless of insertion order.
  * `reassemble::reassemble_resolution_5x3` /
    `reassemble::reassemble_resolution_9x7` — assemble all sub-bands
    of one `ResolutionLevel` into the four-tuple of (slice, `(w, h)`)
    the `dwt::sr_2d_*` entry points consume.

  `t1::CodeBlock` grows a `from_coefficients(orientation, width,
  height, Vec<Coefficient>)` constructor — useful for the reassembly
  bridge's test suite to drive a known coefficient state into the
  scatter without first running the §D.3 passes.

  22 new unit tests cover the bridge (single-sub-band scatter, two-
  block side-by-side, non-zero band origin, Equation-E-8 truncated-
  block midpoint lift, four placement / dimension / orientation /
  overlap rejection paths, empty sub-band, irreversible scatter with
  non-unit `Δb`, Equation-E-6 midpoint at `r = 0.5` / `r = 0` /
  `qb = 0` corners, `r_qb_to_i32` saturation + NaN + truncate-toward-
  zero rounding, `SubBandQuantization::resolve` for LL / HH,
  `ResolutionArrays5x3` round-trip through `dwt::sr_2d_5x3` on a 4×4
  constant signal, `BlockSource` orientation matching independent of
  insertion order, and `mb_per_band` length validation).

## [0.0.12](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.11...v0.0.12) - 2026-05-29

### Other

- T.800 Annex F.3 inverse discrete wavelet transform submodule
- T.800 Annex E inverse quantisation submodule
- §B.12.2 POC progression-order volume iteration
- RPCL / PCRL / CPRL position-keyed iterators (T.800 §B.12.1.3–5)
- RLCP packet iterator (T.800 §B.12.1.2)
- LRCP packet iterator (T.800 §B.12.1.1)
- bit-plane sequencer chaining §D.3 three-pass order per code-block
- land the §D.3.4 cleanup pass (Annex D third coding pass)

### Added

* **Clean-room round 187 (2026-05-30).** **cargo-fuzz harness for the
  parser surface and the MQ arithmetic decoder.** Adds a standalone
  `fuzz/` sub-package (`oxideav-jpeg2000-fuzz`, outside the umbrella
  workspace via its own `[workspace]` table) with four panic-free
  libFuzzer targets:
  * `parse_codestream` — drives `parse_codestream` over arbitrary
    bytes, exercising T.800 §A.4 delimiting markers, §A.5.1 SIZ
    parsing (including the `Csiz`-driven per-component triple table),
    §A.6.1 COD parsing (including the `NL`-keyed variable-length
    precinct-byte tail), §A.6.4 QCD parsing (all three quantisation
    styles), and the §A.2 / Tables A.2 / A.3 marker allow-lists in the
    tile-part walker. 64 KiB input cap.
  * `parse_j2k_header` — drives the lower-level `parse_j2k_header`
    main-header entry point at a higher rate per second (no tile-part
    walk) so libFuzzer can steer mutations toward the SIZ
    component-table arithmetic and the COD precinct-byte tail without
    spending budget on the tile-part chain. 256 KiB input cap (allows
    exploration of the maximum-`Csiz = 16384` corner per Table A.10).
  * `parse_jp2` — drives `jp2::parse_jp2` over arbitrary bytes,
    exercising the T.800 Annex I ISO BMFF box-wrapper surface — §I.4
    box layout in all three length encodings (`LBox`, `LBox = 1 +
    XLBox`, `LBox = 0` = "until EOF"), §I.5.1 `jP  ` signature, §I.5.2
    `ftyp`, §I.5.3 `jp2h` superbox (`ihdr` + `bpcc` + `colr` in both
    `METH = 1` enumerated and `METH = 2` ICC-profile forms), and §I.5.4
    `jp2c` payload offset / length arithmetic. 256 KiB input cap.
  * `mq_decoder` — drives `mq::MqDecoder` for up to 4 096 decisions
    over arbitrary attacker-controlled bytes, cycling through the four
    Table D.7 initial contexts (`default`, `uniform`, `run_length`,
    `zero_neighbours`) so each context's §C.2.5 adaptive probability
    transition is exercised. Surfaces any bit-shift / integer-overflow
    / unbounded-loop corner the §C.3 spec's prose doesn't make obvious
    in the §C.3.5 INITDEC + §C.3.4 BYTEIN + §C.3.3 RENORMD + §C.3.2
    DECODE chain. 64 KiB input cap.
  Fixes the CI `Fuzz` workflow which has been red since the orphan
  rebuild (`no fuzz targets discovered under fuzz/fuzz_targets/`).

* **Clean-room round 181 (2026-05-29).** **Inverse discrete wavelet
  transform submodule** (T.800 Annex F.3). New `dwt::pseo(i, i0,
  il)` implements Equation F-4's closed-form periodic-symmetric-
  extension index, generalised to arbitrary out-of-range `i: i32`
  per the §F.3.7 higher-decomposition-level rider. New
  `dwt::extension_amounts_5x3` / `dwt::extension_amounts_9x7`
  transcribe Tables F.2 and F.3 (minimum left/right extension
  parameters keyed on `i0` / `il` parity). New
  `dwt::idwt_1d_5x3(y, x, i0, il)` implements 1D_SR for the 5-3
  reversible filter (§F.3.6 length-one parity rule + §F.3.7
  periodic-symmetric extension + §F.3.8.1 Equations F-5 and F-6
  with floor-division `⌊·/4⌋` / `⌊·/2⌋` per the §F prologue's
  round-toward-minus-infinity convention). New
  `dwt::idwt_1d_9x7(y, x, i0, il)` implements 1D_SR for the 9-7
  irreversible filter (§F.3.6 length-one + §F.3.7 extension +
  §F.3.8.2 Equation F-7's six-step lifting in the spec-mandated
  STEP1 → STEP6 order, with the `(α, β, γ, δ, K)` parameters of
  Table F.4 exposed as named `pub const`s: `ALPHA_9X7` =
  `-1.586_134_342_059_924`, `BETA_9X7` = `-0.052_980_118_572_961`,
  `GAMMA_9X7` = `0.882_911_075_530_934`, `DELTA_9X7` =
  `0.443_506_852_043_971`, `K_9X7` = `1.230_174_104_914_001`). The
  9-7 working buffer is sized dynamically to the actual spec-
  mandated intermediate-step access range — always ≥ Table F.3
  minimums per the §F.3.7 "values equal to or greater than … will
  produce the same array X" rider. New `dwt::interleave_2d_i32` /
  `dwt::interleave_2d_f64` implement §F.3.3 2D_INTERLEAVE: place
  LL / HL / LH / HH on the `(2u, 2v)` / `(2u+1, 2v)` / `(2u, 2v+1)`
  / `(2u+1, 2v+1)` lattice, with the §F.3.3 sub-band-dimension
  consistency check (`LL.w == LH.w`, `HL.w == HH.w`,
  `LL.h == HL.h`, `LH.h == HH.h`). New `dwt::hor_sr_{5x3,9x7}` /
  `dwt::ver_sr_{5x3,9x7}` implement §F.3.4 / §F.3.5 row-wise and
  column-wise applications of the 1D inverse filter. New
  `dwt::sr_2d_{5x3,9x7}` implement §F.3.2 single-level 2D_SR:
  `2D_INTERLEAVE` → `HOR_SR` → `VER_SR`. New `dwt::kernel_for(t)`
  dispatches a Table A.20 transformation byte to a `KernelKind`
  (`Reversible5x3` / `Irreversible9x7`). New
  `dwt::interleave_position(orientation, u, v)` round-trip helper
  computes the `(2u + d_u, 2v + d_v)` position of a sub-band sample
  in the interleaved 2D array. 32 new unit tests cover the §F.3
  surface: `pseo` reflection / period / length-one corner; Tables
  F.2 / F.3 extension amounts; 5-3 length-one parity and zero-
  signal and **bit-exact round-trip** through an in-test forward
  5-3 (constant, ramp, sawtooth, odd-length, odd-origin); 9-7
  length-one parity and zero-signal and structural properties
  (DC-coefficient → constant in interior across even/odd lengths
  and origins; linearity `f(s·y) = s·f(y)`; additivity
  `f(a + b) = f(a) + f(b)`; impulse-response decay); §F.3.3 lattice
  placement and validation failure; §F.3.2 5-3 round-trip on an 8×8
  image through forward 5-3 → inverse 2D_SR; Table A.20 dispatch.

* **Clean-room round 174 (2026-05-29).** Tier-2 **inverse-quantisation
  submodule** (T.800 Annex E). New `dequant::StepSize { epsilon,
  mantissa }` parses single `SPqcd` entries per Tables A.29 / A.30
  (reversible: 8-bit, εb in high 5 bits, low 3 reserved; irreversible:
  16-bit big-endian, εb in high 5 bits, µb in low 11 bits), with the
  full-payload helpers `parse_reversible_payload` /
  `parse_irreversible_payload` / `parse_derived_payload` matching the
  three `QuantizationStyle` variants of the existing QCD / QCC parser.
  New `dequant::subband_gain_log2(orientation)` transcribes Table E.1
  (`LL → 0`, `HL → 1`, `LH → 1`, `HH → 2`). New
  `dequant::nominal_dynamic_range(precision, orientation)` implements
  Equation E-4 `Rb = RI + log₂(gainb)`. New
  `dequant::derive_from_nlll(nlll, nl, nb)` implements Equation E-5
  derived-quantisation expansion: `(εb, µb) = (ε₀ − NL + nb, µ₀)`,
  with `Error::InvalidDecompositionLevels` on `nb > nl` and
  `Error::InvalidMarkerLength` on the `εb` underflow corner. New
  `dequant::mb(guard_bits, epsilon)` implements Equation E-2
  `Mb = G + εb − 1`. New
  `dequant::irreversible_step_size(rb, step)` implements Equation
  E-3 `Δb = 2^(Rb − εb) · (1 + µb / 2^11)` as `f64` (the negative-
  exponent corner `εb > Rb` is handled). New
  `dequant::qb_signed(coeff)` implements Equation E-1's `(1 − 2·sb)`
  sign multiplication from a tier-1 [`t1::Coefficient`]. New
  `dequant::reconstruct_irreversible(qb, mb, nb, step, r)` implements
  Equation E-6 with `r` (the §E.1.1.2 reconstruction parameter,
  typically 0.5) and the `qb == 0` dead-zone-bin → 0 branch. New
  `dequant::reconstruct_reversible(qb, mb, nb, r)` implements Equations
  E-7 (full decode: `Rqb = qb` exact integer pass-through) and E-8
  (truncated bit-plane: `Rqb = qb ± r · 2^(Mb − Nb)` with `Δb = 1`).
  Informative encoder-side `dequant::quantise_irreversible(ab, step)`
  implements Equation E-9 (§E.2) for round-trip validation; the
  decoder never calls it. 42 new unit tests cover the SPqcd byte /
  word decoders, the gain table, the dynamic-range / derived-εb /
  Mb / step-size equations, qb_signed, both reconstruction modes
  (positive / negative / zero qb, full and truncated decode), the
  worked example (8-bit grayscale, NL = 1, ScalarDerived NLLL =
  (8, 0) → (Δ_LL, Δ_HL, Δ_HH) = (1.0, 2.0, 4.0)), the Equation-E-9
  round-trip error bound (|Rqb − ab| ≤ Δb in the dead-zone bin, ≤
  Δb/2 in every other bin under r = 0.5), the malformed-payload
  rejection paths (odd-length irreversible payload →
  `InvalidMarkerLength`; out-of-range `nb` →
  `InvalidDecompositionLevels`), and the boundary corners (εb = 0,
  εb = 31, µb = 0 / 1024 / 2047, `nb = nl`, `nb = 0`). Built solely
  against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` Annex E
  (§E.1 prologue + Equations E-1 / E-2; §E.1.1.1 + Equations E-3 /
  E-4 / E-5 + Table E.1; §E.1.1.2 + Equation E-6; §E.1.2.1; §E.1.2.2
  + Equations E-7 / E-8; §E.2 + Equation E-9) and §A.6.4 + Tables
  A.28 / A.29 / A.30 (SPqcd byte / 16-bit-word layouts).

* **Clean-room round 143 (2026-05-26).** Tier-2 **§B.12.2 POC
  progression-order volume iteration** layered on the five §B.12.1
  base orders. New `progression::PocVolume {
  component_start, component_end, resolution_start, resolution_end,
  layer_end, order }` runtime descriptor mirroring one row of the
  POC marker segment (T.800 §A.6.6 / Table A.32) under Equation B-21's
  half-open bounds `CSpoc ≤ i < CEpoc`, `RSpoc ≤ r < REpoc`,
  `0 ≤ l < LYEpoc`; `PocVolume::from_poc(&PocProgression)` adapts a
  parsed marker entry (the `CEpoc = 0 → 256 / 16 384` footnote is
  already resolved by `parse_poc` so the conversion is a pure copy).
  New driver `progression::poc_volume_packet_order(volumes,
  layers_total, components_lrcp, components_position) ->
  Result<Vec<PacketDescriptor>, Error>` walks a sequence of volumes
  in order; for each volume it dispatches to whichever of the five
  §B.12.1 orders the volume's `Ppoc` selects (LRCP / RLCP consume
  the same `ComponentProgressionInfo` slice as the base iterators;
  RPCL / PCRL / CPRL consume the `ComponentPositionInfo` slice and
  reuse the same `ordered_precinct_visits` reference-grid sorter
  filtered by Equation B-21's component / resolution rectangle).
  The §B.12.2 "no packet ever repeated in the codestream" /
  "the layer always starts with the next one for a given
  tile-component, resolution level and precinct" invariants are
  enforced via a per-`(component, resolution, precinct)` "next
  unsent layer" cursor that crosses volume boundaries (so a later
  volume revisiting the same triple emits only layers
  `cursor..LYEpoc`, never any layer that an earlier volume already
  emitted). Per the spec's "the POC marker segments may describe
  more progression order volumes than exist in the codestream" the
  driver clamps each volume's `LYEpoc` to `layers_total` before
  iteration, and clamps `REpoc` / `CEpoc` to the achievable
  per-`Nmax` / `Csiz` range so an overlong volume stays bounded.
  Reserved `Ppoc` bytes (Table A.16 reserves `0x05..=0xFF`) are
  rejected with `Error::InvalidPacketHeader`; empty-axis volumes
  (`CSpoc >= CEpoc`, `RSpoc >= REpoc`, `LYEpoc == 0`) contribute
  nothing and do not advance any cursor. Validation propagates the
  underlying base-order checks: empty / unbalanced component slices
  return `Error::InvalidComponentCount`, malformed
  `ComponentProgressionInfo` / `ComponentPositionInfo` return
  `Error::InvalidPacketHeader`. 24 new unit tests cover the
  full-cube identity vs every base order, the Equation B-21
  half-open bounds on each axis, the layer-cursor advance across
  chained LRCP / mixed-order / RPCL-partition volumes (including
  the "cursor is per-triple, not global" property), the spec's
  `LYEpoc > L` / `REpoc > Nmax + 1` / `CEpoc > Csiz` clamps, all
  empty-axis combinations, the `PocVolume::from_poc` relabel, and
  the reserved-`Ppoc` / empty-/unbalanced-slice / malformed-component
  rejection paths. Built solely against
  `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` §B.12.2 (Equation
  B-21 + the no-repeat / next-layer invariants + the
  more-volumes-than-codestream allowance) and §A.6.6 / Table A.32
  (POC marker, layout already parsed in lib.rs).

* **Clean-room round 133 (2026-05-25).** The three remaining
  **position-keyed §B.12.1 progression orders** — §B.12.1.3 **RPCL**,
  §B.12.1.4 **PCRL** and §B.12.1.5 **CPRL** — completing all five base
  progression orders. New `progression::rpcl_packet_order`,
  `progression::pcrl_packet_order` and `progression::cprl_packet_order`,
  each `(layers, components) -> Result<Vec<PacketDescriptor>, Error>`.
  Unlike LRCP / RLCP these interleave packets by **reference-grid
  position** rather than per-(resolution, component) raster index.
  Per the §B.12.1.3 NOTE ("Most of the (x, y) pairs generated by this
  loop will generally result in the inclusion of no packets … More
  efficient iterations can be found based upon the minimum of the
  dimensions of the various precincts, mapped into the reference grid"),
  the drivers compute each precinct's reference-grid top-left corner
  directly — Equation B-20's `2^(PP + NL − r)` precinct step scaled by
  the component sub-sampling `XRsiz` / `YRsiz`, anchored at the §B.6
  partition origin and clipped to the tile origin — then order the
  visits by that corner (RPCL: `resolution → y → x → component`; PCRL:
  `y → x → component → resolution`; CPRL: `component → y → x →
  resolution`), expanding each precinct over the `L` layers
  (layer-innermost in all three). New input types
  `progression::ComponentPositionInfo { num_decomposition_levels,
  xrsiz, yrsiz, resolutions }` and
  `progression::ResolutionPrecinctLayout { num_wide, num_high,
  anchor_x, anchor_y, trx0, try0, ppx, ppy }` (one layout per
  resolution level, validated `length == NL + 1` via
  `Error::InvalidPacketHeader`; zero sub-sampling factors rejected via
  `Error::InvalidComponentCount`). 26 new unit tests cover the loop
  nesting, cross-component / cross-resolution position interleaving,
  sub-sampling scaling, partition-origin clipping, the shared-multiset
  invariant across all five orders, empty-resolution and layer-zero
  corners, and the validation paths.

* **Clean-room round 128 (2026-05-25).** Tier-2 **§B.12.1.2 RLCP
  progression-order packet iterator** as a sibling of round 125's LRCP
  driver. New `progression::rlcp_packet_order(layers, components) ->
  Result<Vec<PacketDescriptor>, Error>` walks the verbatim §B.12.1.2
  four-nested loop:

  ```text
  for each r = 0..=Nmax         Nmax = max_i(NL_i)
    for each l = 0..L
      for each i = 0..Csiz
        for each k = 0..numprecincts(r, i)
          emit (l, r, i, k)
  ```

  RLCP differs from LRCP only in the relative order of the outer two
  loops (resolution-first vs. layer-first). The inner two loops, the
  per-component `ComponentProgressionInfo { num_decomposition_levels,
  precincts_per_resolution }` input shape (`length == NL + 1`,
  validated via `Error::InvalidPacketHeader`), the §B.12 NOTE rule
  that a component with `NL_i < r` contributes no packet at that `r`,
  the §B.6 / §B.9 rule that empty precincts (`numprecincts(r, i) = 0`)
  still produce packets, and the defensive empty-components check
  (`Error::InvalidComponentCount` per T.800 Table A.9 / §A.5's
  `Csiz ∈ 1..=16384` bound) are all shared verbatim with the round-125
  LRCP driver. `layers = 0` is a valid empty progression (the inner
  `l`-loop runs `0..0` for every `r`). The `Vec::with_capacity` hint
  is shared with LRCP — total packet count is invariant under the r↔l
  swap.

  Fourteen new RLCP-specific unit tests mirror the LRCP coverage
  (minimal one-packet input, resolution-outermost / layer-inner
  ordering, three-component interleave, raster-order precinct emission,
  full nested `(L=2, Nmax=1, Csiz=2, K=2) → 16 packet` shape, the
  §B.12 NOTE worked example with two layers — `(NL=6, NL=2)` →
  20 packets across both layers, empty-precinct corner, zero-layers
  empty-output, defensive `Error::InvalidComponentCount` /
  `Error::InvalidPacketHeader` checks, single-component
  `(r, l, k)`-lexicographic order, capacity-estimate-equals-output for
  no-skip inputs) plus two cross-iterator equivalence tests proving
  (a) LRCP and RLCP emit the same multiset of descriptors on a
  non-trivial `(L=3, NL=2, NL=1)` input and (b) the two diverge at the
  outermost loop on a small `(L=2, NL=1)` input.

* **Clean-room round 125 (2026-05-25).** Tier-2 **§B.12.1.1 LRCP
  progression-order packet iterator** in a new `progression` submodule
  — the structural bridge between the §B.6 / §B.7 / §B.9 precinct +
  code-block enumeration of round 9 and the §B.10 per-precinct
  packet-header reader of round 5. New types:

  - `progression::PacketDescriptor { layer, resolution, component,
    precinct }` — one descriptor per packet in codestream order, with
    `precinct` matching the raster index handed to
    `geometry::derive_precinct_code_blocks` and bounded by
    `geometry::PrecinctPartition::num_precincts()`.
  - `progression::ComponentProgressionInfo {
    num_decomposition_levels, precincts_per_resolution }` — per-component
    input describing `NL_i` from the component's `COD` / `COC` marker and
    `numprecincts(r, i)` for `r = 0..=NL_i`. `precincts_per_resolution`
    is indexed by `r`; its length must equal `NL_i + 1` (`validate()`
    enforces this and returns `Error::InvalidPacketHeader` otherwise).
    Accessors `max_resolution()` and `precincts_at(r)` surface the
    component's resolution range; `precincts_at(r)` returns 0 for
    `r > NL_i` (the §B.12 NOTE rule).
  - `progression::lrcp_packet_order(layers, components) -> Result<
    Vec<PacketDescriptor>, Error>` — drives the verbatim §B.12.1.1
    four-nested loop:

    ```text
    for each l = 0..L
      for each r = 0..=Nmax       Nmax = max_i(NL_i)
        for each i = 0..Csiz
          for each k = 0..numprecincts(r, i)
            emit (l, r, i, k)
    ```

    Components with `NL_i < r` contribute no packet at that `r` per
    the §B.12 NOTE on synchronising resolution-level indices across
    components with different decomposition depth. Empty precincts
    (zero code-blocks) still produce one packet each per §B.6 / §B.9.
    Defensive: empty `components` slice → `Error::InvalidComponentCount`
    (T.800 Table A.9 constrains `Csiz` to `1..=16384`); `layers = 0` is
    a valid empty progression (the `POC` start/end pair can carve a
    sub-range out of a higher `L`).

  Sixteen new unit tests: the minimal `(L = 1, Csiz = 1, NL = 0)`
  single-packet case; resolution-level order within one layer
  (`r = 0, 1, 2`); layers-outermost ordering across two layers; the
  component-interleave within one resolution level; raster precinct
  order within one `(l, r, i)`; a full nested `(2 × 2 × 2 × 2)` order
  matched against a hand-built reference sequence; the §B.12 NOTE
  worked example transcribed verbatim (two components with 7 + 3
  resolution levels — both interleave at `r = 0..=2`, only component 0
  at `r = 3..=6`); the zero-precinct resolution-level corner; the
  `layers = 0` empty corner; the empty-components rejection
  (`Error::InvalidComponentCount`); the per-component length-mismatch
  rejection (`Error::InvalidPacketHeader`); the `precincts_at(r)`
  past-top-resolution returning zero; the `max_resolution()`
  echo-NL check; a single-component LRCP ordering sanity check
  (lexicographic `(layer, resolution, precinct)`); and a capacity-hint
  match check (the `estimate_packet_count` upper bound equals the actual
  output length for non-degenerate inputs). 195 tests total pass (179
  prior + 16 new); cargo fmt-check + clippy `-D warnings` clean (both
  default + `--no-default-features` builds). No new `Error` variants
  beyond the two `InvalidComponentCount` and `InvalidPacketHeader`
  reuses.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  §B.12 (§B.12.1.1 the LRCP four-nested `for l for r for i for k`
  loop body, with `L` from the `COD` `SGcod` layers field and `Nmax`
  the maximum `NL` over all components; the §B.12 NOTE on
  synchronising the resolution-level index across components with
  different decomposition depth; §B.6 / §B.9 on empty precincts still
  producing packets so they remain counted in the driver's
  `precincts_per_resolution`).

  The next tier-2 rounds: the remaining four progression orders
  (RLCP / RPCL / PCRL / CPRL) share the §B.12.1.3 / Equation B-20
  position-iteration machinery and land separately; §B.8 layer
  formation + §B.9 packet assembly that drives the per-precinct
  `PrecinctState` against the emitted descriptor sequence; §F.4.4
  inverse 9/7 + §F.4.3 inverse 5-3 wavelet; §E.1 / §E.2 dequantisation;
  Annex G MCT.

* **Clean-room round 122 (2026-05-25).** Tier-1 **bit-plane sequencer**
  (T.800 §D.3) that chains the three Annex D coding passes across a
  code-block from the packet reader's per-packet pass counts. New types
  in the `t1` submodule:

  - `t1::Pass` — the three §D.3 passes (`Sp` / `Mr` / `Cleanup`),
    exposed so callers (and tests) can introspect the sequencer's
    next-pass state without reproducing the §D.3 control flow
    themselves.
  - `t1::BitPlaneSequencer` — per-code-block state machine that drives
    the §D.3 three-pass order. Constructed with
    `BitPlaneSequencer::new(starting_bitplane)` where
    `starting_bitplane` is the first non-empty bit-plane index
    (`Mb − 1 − P` per §B.10.5: `Mb` from the QCD / QCC quantisation
    marker, `P` from the §B.10.5 zero-bit-plane tag tree carried by
    the packet header). Per §D.3 the initial pass is **cleanup only**;
    after that, each subsequent bit-plane runs significance propagation
    → magnitude refinement → cleanup, then drops one bit-plane and
    starts over with significance propagation.
  - `BitPlaneSequencer::decode_packet(block, bytes, passes, ctx)` —
    the high-level entry point. Builds a fresh [`MqDecoder`] over the
    single codeword segment the packet header reserved for this
    code-block (`CodeBlockContribution::segment_lengths[0]` bytes) and
    drives exactly `passes` Annex D passes
    (`CodeBlockContribution::coding_passes`). `passes = 0` is a valid
    no-op (the contribution's `included` was false and no body bytes
    were drawn). State is **per code-block**, not per packet: a
    multi-packet code-block resumes from the prior call's
    `(current_bitplane, next_pass)`.
  - `BitPlaneSequencer::decode_passes(block, decoder, ctx, passes)` —
    lower-level entry point that takes a caller-owned [`MqDecoder`],
    the right shape when COD bit-4 "termination on each pass" requires
    one decoder per pass (each pass gets its own codeword segment per
    Tables D.8 / D.9).
  - Accessors `next_pass()` / `current_bitplane()` / `passes_decoded()`
    surface the sequencer state for higher layers (e.g. the future
    progression-order driver decides whether to keep advancing a
    code-block based on its `passes_decoded` vs the per-layer
    coding-pass total).

  The MQ decoder's §C.3.4 / §D.4.1 `0xFF`-fill end-of-stream behaviour
  means the sequencer does **not** track a per-pass byte budget — the
  byte budget is the packet's responsibility (every pass's
  in-progress symbols are decoded against the synthesised `0xFF` fill
  past the signalled byte count). The sequencer also does not yet
  implement §D.4.2 / §D.5 / §D.6 termination, segmentation symbol, or
  raw-bit bypass — `decode_passes` runs every pass against the same
  caller-supplied decoder.

  Ten new unit tests: a fresh sequencer reports `Pass::Cleanup` at
  `current_bitplane()`; a single-pass call advances bit-plane K → K−1
  with the next pass = `Pass::Sp`; a three-pass call after the initial
  cleanup completes the bit-plane and returns to `Pass::Sp` on K−1; a
  `passes = 0` call is a noop on every accessor; a multi-packet
  scenario (2 + 2 passes across two `decode_packet` calls) preserves
  state across the boundary; the first cleanup-only call produces
  byte-for-byte identical coefficient state to a direct
  `cleanup_pass()` call; a four-pass run (cleanup-only first + SP / MR
  / cleanup) matches a manual three-direct-calls oracle on coefficient
  state; the lower-level `decode_passes` runs against the caller's
  `MqDecoder` correctly; running N passes in one call equals N
  single-pass calls on the same decoder (state-machine independence
  from the call boundary); and a saturating bit-plane-0 corner so a
  buggy caller still gets defined behaviour. 179 tests total pass
  (169 prior + 10 new); cargo fmt-check + clippy `-D warnings` clean
  (both default + `--no-default-features` builds). No new `Error`
  variants — the sequencer reuses the existing `Result<usize, Error>`
  shape of the per-pass methods.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  Annex D (§D.3 — the three-pass order: cleanup-only on the first
  non-empty bit-plane, then SP → MR → cleanup on each subsequent
  bit-plane from MSB toward LSB; §D.4.1 — the decoder extends the
  input bit stream with `0xFF` bytes as needed so each pass can
  decode its residual symbols past the signalled byte count, the
  basis for "the sequencer does not track a per-pass byte budget")
  and Annex B (§B.10.5 — the `Mb − 1 − P` starting bit-plane from
  the zero-bit-plane tag tree; §B.10.6 — the §B.10.6 / Table B.4
  Huffman that produces the per-packet pass count `coding_passes` the
  sequencer consumes).

  The next tier-1 rounds: §D.4.2 predictable-termination + §D.5
  segmentation-symbol + §D.6 selective arithmetic-coding bypass (raw
  bit mode); §B.12 progression-order packet iteration (LRCP / RLCP /
  RPCL / PCRL / CPRL); and the §F inverse 9/7 / 5-3 wavelet transform
  that consumes the sequencer's reconstructed code-block magnitudes
  through §E dequantisation.

## [0.0.11](https://github.com/OxideAV/oxideav-jpeg2000/compare/v0.0.10...v0.0.11) - 2026-05-24

### Other

- implement §D.3.3 magnitude refinement pass (Table D.4)
- Annex D significance-propagation coding pass (§D.3.1 + §D.3.2)
- tier-1 MQ arithmetic decoder (T.800 Annex C §C.3)
- precinct → code-block enumeration (T.800 §B.7 / §B.9)
- §B.6 precinct + §B.7 code-block partition (Eq B-16/B-17/B-18)
- round 7: per-resolution-level + per-sub-band geometry (T.800 §B.5 / Eq B-14 / Eq B-15 / Table B.1)
- round 6: SIZ-derived per-tile + per-component geometry (T.800 §B.3 / §B.5)
- round 5: tier-2 packet-header reading primitives (T.800 §B.10)
- round 4: JP2 ISO BMFF box wrapper parser (T.800 Annex I)
- round 3: typed COC/QCC/POC/RGN/PLT/PPT tile-part markers
- round 2: SOT/SOD tile-part walker
- round 1: clean-room main-header parser (SOC/SIZ/COD/QCD)
- orphan rebuild: clean-room scaffold post 2026-05-20 audit

### Added

* **Clean-room round 118 (2026-05-24).** Third and final Annex D Tier-1
  coding pass — the **cleanup pass** (T.800 §D.3.4 + Table D.5) — on top
  of the significance-propagation + sign and magnitude-refinement passes.
  Extends the `t1` submodule:

  - `t1::CodeBlock::cleanup_pass(bitplane, decoder, ctx)` runs one cleanup
    pass over the **§D.1 stripe-major scan order**, coding every
    coefficient the SP and MR passes left insignificant. It applies the
    **run-length shortcut** of Table D.5 when a column inside a full
    (4-row) stripe has all four coefficients still insignificant and each
    carrying the Table D.1 context label `0`: one MQ decision against the
    run-length context (label 17); on a `1`, two UNIFORM-context bits
    (label 18, MSB-then-LSB) give the 0-based first-significant index,
    that coefficient's sign is decoded per §D.3.2, and the followers down
    the column are coded "in the manner of §D.3.1". Ineligible columns (a
    short bottom stripe, an already-coded coefficient, or any non-zero
    context) fall back to per-coefficient significance + sign coding with
    the Table D.1 contexts. Already-significant coefficients are skipped.
    Returns the newly-significant count.
  - A shared `make_significant_with_sign` helper (set σ, accumulate the
    bit-plane weight, decode the sign via §D.3.2, flag newly-significant)
    drives both the run-length and normal-mode arms, and a
    `column_run_length_eligible` predicate encodes the §D.3.4 four-zero-
    context gate.
  - `t1::RUN_LENGTH_CTX` (17) and `t1::UNIFORM_CTX` (18) are now consumed;
    the `[MqContext; 19]` array drives **every** Annex D context.

  Seven new unit tests: run-length symbol-0 leaves a 1×4 column
  insignificant; run-length symbol-1 + UNIFORM first-index decode matched
  bit-for-bit against a reference MQ replay (including the followers down
  the column); the short-stripe path never consulting the run-length
  context; the symbol-0 path never consulting the UNIFORM context;
  skipping an already-significant / non-zero-context column; a
  cleanup-only first-bit-plane isolated-coefficient decode; and a
  three-pass (SP → MR → cleanup) significance-monotonicity self-check.
  169 tests total pass (162 prior + 7 new); cargo fmt-check + clippy
  `-D warnings` clean. No new `Error` variants — the cleanup pass returns
  the existing `Result<usize, Error>`.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  Annex D (§D.3.4 + Table D.5 the cleanup-pass run-length / UNIFORM logic;
  §D.3.1 + Table D.1 re-applied for ineligible columns; §D.3.2 sign
  subroutine; §D.1 scan pattern; §D.4 + Table D.7 initial states). Table
  D.5 is transcribed verbatim.

  The bit-plane **sequencer** that drives the §D.3 three-pass order
  (cleanup-only first bit-plane, then SP → MR → cleanup) per code-block
  from the packet reader's byte ranges is the next tier-1 round.

* **Clean-room round 115 (2026-05-24).** Second Annex D Tier-1 coding
  pass — the **magnitude refinement pass** (T.800 §D.3.3) — on top of the
  significance-propagation + sign passes. Extends the `t1` submodule:

  - `t1::CodeBlock::magnitude_refinement_pass(bitplane, decoder, ctx)`
    runs one MR pass over the **§D.1 stripe-major scan order** (the same
    walk as the SP pass). It refines exactly the coefficients that are
    **already significant** *and* did **not** just become significant in
    the immediately preceding SP pass (tracked via the `newly_significant`
    carry — §D.3.3). For each eligible coefficient one MQ decision is
    drawn against the **Table D.4 context**, the decoded bit is OR-ed into
    `magnitude` at the bit-plane weight `1 << bitplane`, and
    `already_refined` is set. Returns the refined-coefficient count.
  - `t1::refinement_context_label(nb, already_refined)` — Table D.4
    mapping: context 16 once a coefficient has been refined at least once
    (neighbour state is a don't-care), else context 14 / 15 for the first
    refinement keyed on whether `∑(Hi+Vi+Di)` over the *current*
    significance states is `0` or `≥ 1`. The neighbour summation merges
    all three axes into one count (§D.3.3).
  - `t1::REFINEMENT_CTX_OFFSET` is now consumed (labels `14..=16`); the
    `[MqContext; 19]` array's significance (`0..=8`), sign (`9..=13`) and
    refinement (`14..=16`) slots are all driven, leaving only `17` / `18`
    for the cleanup pass.

  Twelve new unit tests: the three Table D.4 label cases (first-no-
  neighbours → 14, first-with-neighbour → 15, already-refined → 16
  regardless of neighbours); the pass skipping insignificant + newly-
  significant coefficients; the no-eligible-coefficient no-MQ-decision /
  no-byte-consumption case; a first-refinement bit matching a reference MQ
  decoder against context 14; the first→subsequent context transition
  (14/15 → 16) verified via adaptive-context state movement; the context-15
  path when a neighbour is significant; and the stripe-major scan-order
  exhaustiveness check. 162 tests total pass (150 prior + 12 new); cargo
  fmt-check + clippy `-D warnings` clean (both default +
  `--no-default-features` builds). No new `Error` variants — the MR pass
  returns the existing `Result<usize, Error>` (the refined count).

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  Annex D (§D.3.3 + Table D.4 the 3 magnitude-refinement contexts; §D.1
  the scan pattern; §D.3 the σ-significance state + Figure D.2 neighbour
  layout). Table D.4 is transcribed verbatim.

* **Clean-room round 11 (2026-05-24).** First Annex D Tier-1 coding pass —
  the **significance propagation pass** (T.800 §D.3.1) plus the §D.3.2
  **sign-bit subroutine** — on top of the round-10 MQ decoder. New `t1`
  submodule:

  - `t1::CodeBlock::new(orientation, width, height)` — an
    all-insignificant coefficient grid in raster-major order. Each
    `t1::Coefficient` carries `magnitude` (reconstructed MSB-first), the
    §D.3 significance state `sigma`, the §D.2 sign bit `sign` (`true` =
    negative), and the `already_refined` carry the future §D.3.3 pass
    reads.
  - `t1::CodeBlock::significance_propagation_pass(bitplane, decoder, ctx)`
    runs one SP pass over the bit-plane with positional weight
    `1 << bitplane`. It walks the **§D.1 stripe-major scan order** (height-4
    horizontal stripes top-to-bottom; column-by-column top-to-bottom within
    each stripe — Figure D.1), and for each currently-insignificant
    coefficient with a non-zero **Table D.1 significance context** draws one
    MQ decision against context `0..=8`. A `1` flips `sigma`, accumulates the
    bit-plane weight into `magnitude`, marks the coefficient newly-significant
    (the §D.3.3 carry), and runs the **§D.3.2 sign subroutine**: the Table
    D.2 vertical/horizontal contributions reduce to a Table D.3 context
    (`9..=13`) + XORbit, and the MQ decision XORed with the XORbit recovers
    the sign per Equation D-1 (`signbit = D ⊕ XORbit`).
  - `t1::significance_context_label(orientation, nb)` — Table D.1 mapping
    from the eight Figure D.2 neighbour σ-states: LL/LH read directly, HL
    with the H/V axes swapped, HH from `(∑(Hi+Vi), ∑Di)`. Out-of-block
    neighbours are insignificant per §D.3.
  - `t1::sign_context_label(nb)` — Table D.2 → Table D.3 sign-context +
    XORbit. `t1::Neighbours` is the 8-slot σ/sign snapshot;
    `t1::reset_contexts()` builds the `[MqContext; 19]` array in its Table
    D.7 initial states (label 0 → index 4, run-length label 17 → index 3,
    UNIFORM label 18 → index 46, all others index 0), reserving slots
    `14..=16` (refinement) and `17` / `18` so the refinement / cleanup passes
    drop in without a layout shift.

  Twenty-two new unit tests: Table D.7 context-array reset + length; Table
  D.1 spot checks (zero-neighbours label 0 on all four orientations, the
  LL/LH `∑Hi=2` top row, the HL `∑Vi=2` top row vs the LL `∑Vi=2` label 4,
  the HH three-diagonal top row, labels 5 / 1 on LL, label 1 on HH) and a
  full Table D.1 round-trip across LL / HL / HH for every row; Table D.2 /
  D.3 sign-context spot checks (the `(0, 0)` label-9 row, positive/negative
  horizontal → label 12 XORbit 0/1, pos-pos / neg-neg → label 13, the
  mixed-sign-cancels-to-0 row) and the XORbit top/bottom-half symmetry; the
  §D.1 scan order (all-zero-context pass makes no MQ decision and consumes
  no bytes); a single-significant-neighbour end-to-end SP decode against a
  reference MQ decoder; the newly-significant carry clearing between passes;
  and out-of-block / corner neighbour clipping. 153 tests total pass (131
  prior + 22 new); cargo fmt-check + clippy `-D warnings` clean (both
  default + `--no-default-features` builds). No new `Error` variants — the
  SP pass returns the existing `Result<usize, Error>` (the count of
  newly-significant coefficients).

  Built solely against
  `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` Annex D (§D.1 the
  code-block scan pattern; §D.2 the coefficient-bit / sign-bit notations;
  §D.3 the σ-significance definition + Figure D.2 eight-neighbour layout +
  out-of-block-is-insignificant rule; §D.3.1 + Table D.1 the 9 significance
  contexts per orientation; §D.3.2 + Table D.2 + Table D.3 + Equation D-1 the
  sign contexts + XORbit; §D.4 / Table D.7 the initial context states).
  Tables D.1 / D.2 / D.3 are transcribed verbatim; Figures D.1 / D.2 are
  transcribed to scan order + neighbour offsets.

  The §D.3.3 magnitude refinement pass (Table D.4 contexts 14–16) and the
  §D.3.4 cleanup pass (Table D.1 re-applied + run-length context + UNIFORM
  escape + Table D.5 four-zero-column shortcut) are the next tier-1 rounds,
  followed by the bit-plane sequencing that drives all three passes per
  code-block.

* **Clean-room round 10 (2026-05-24).** Tier-1 **MQ arithmetic decoder**
  (T.800 Annex C §C.3) — the first tier-1 code, the byte-consuming
  engine the future significance / refinement / cleanup coding passes
  (Annex D) will drive. New `mq` submodule:

  - `mq::MqDecoder<'a>` over a compressed-byte slice, holding the §C.3.1
    register state (`A`, `C`, `CT`, `BP`). `MqDecoder::new` is INITDEC
    (§C.3.5, Figure C.20): primes `C` with the first byte, runs BYTEIN,
    shifts `C` left 7 and `CT -= 7` to align with the starting
    `A = 0x8000`. `MqDecoder::decode(&mut MqContext) -> u8` is DECODE
    (§C.3.2, Figure C.15) with the MPS-path (Figure C.16) and LPS-path
    (Figure C.17) conditional MPS/LPS exchange and the §C.2.5 adaptive
    probability update embedded. Private `renormd` (RENORMD, §C.3.3,
    Figure C.18) and `bytein` (BYTEIN, §C.3.4, Figure C.19) handle
    renormalization and the `0xFF`-prefixed stuff-bit / end-of-stream
    marker (`0xFF` followed by `> 0x8F`, or off the end of the slice →
    feed `0xFF00`, `CT = 8`, `BP` parked on the prefix, per §C.3.4 /
    §D.4.1). The whole 32-bit `Chigh:Clow` code register lives in one
    `u32`; the §C.3.2 comparison uses `c >> 16` (Chigh) against `Qe`.
  - `mq::QE` — T.800 Table C.2 transcribed as 47 `QeEntry { qe, nmps,
    nlps, switch }` rows (indices `0..=46`). Index 35's OCR `0x02Al` is
    resolved to `0x02A1` from its binary column `0000 0010 1010 0001`.
  - `mq::MqContext` — the per-context adaptive state `(I(CX), MPS(CX))`
    with Table D.7 reset constructors (`default` index 0 / `uniform`
    index 46 / `run_length` index 3 / `zero_neighbours` index 4, all
    MPS 0) plus `index()` / `mps()` / `reset_to`. The decoder is
    stateless w.r.t. contexts — the caller (the Annex D coding-pass
    round) owns the `CX → MqContext` array, exactly mirroring the spec's
    "I(CX) / MPS(CX) stored at CX" model.

  Eighteen new unit tests: Table C.2 length / index-range / SWITCH-only-
  at-{0,6,14} / spot values (including the resolved 0x02A1 row) / the
  self-looping index-45 and index-46 rows; Table D.7 initial states +
  accessors + `reset_to`; INITDEC `A = 0x8000` alignment with a
  hand-traced known-byte case (`[0x12, 0x34]` → `C = 0x091A_0000`,
  `CT = 1`) and the empty-input `0xFF`-fill case (`C = 0x7FFF_8000`);
  BYTEIN stuff-bit and end-of-stream-marker handling; DECODE
  binary-output, determinism across two decoders, the `0x8000 ≤ A <
  0x10000` renormalization invariant over 300 decisions, UNIFORM-context
  index stability, and `0xFF`-fill deterministic-tail behaviour. 131
  tests total pass (113 prior + 18 new); cargo fmt-check + clippy
  `-D warnings` clean (both default + `--no-default-features` builds).
  No new `Error` variants — the MQ engine is infallible per §C.3.4 /
  §D.4.1 (it never errors; it synthesises the `0xFF` end-of-stream
  fill).

  Built solely against
  `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` Annex C (§C.1.2 the
  `0x8000 ≈ 0.75` fixed-point convention and the `A ∈ [0.75, 1.5)`
  renormalization range; §C.2.5 the probability-estimation state
  machine; §C.3.1 / Table C.3 the Chigh:Clow register split; §C.3.2 /
  Figures C.15–C.17 DECODE + MPS/LPS exchange; §C.3.3 / Figure C.18
  RENORMD; §C.3.4 / Figure C.19 BYTEIN + the stuff-bit / marker rule;
  §C.3.5 / Figure C.20 INITDEC; Table C.2 the Qe/NMPS/NLPS/SWITCH rows)
  and Annex D (§D.4 / Table D.7 the initial context states; §D.4.1 the
  decoder's `0xFF`-fill extension of the input bit stream). The
  figures are images in the PDF; the register operations are the
  Figures' prose descriptions transcribed to integer ops.

  The Annex D context formation (significance / sign / magnitude / run-
  length / UNIFORM context labelling that decides which `MqContext` each
  decision uses) is the next tier-1 round; this round is the pure §C.3
  engine it sits on. The MQ **encoder** (§C.2) and the §D.6 raw-bit
  bypass mode land later.

* **Clean-room round 9 (2026-05-24).** Precinct → code-block enumeration
  (T.800 §B.7 / §B.9) on top of the round-8 `PrecinctPartition` +
  `CodeBlockDimensions` (`geometry` submodule). New
  `geometry::derive_precinct_code_blocks(level, pp, xcb, ycb,
  precinct_index)` returns a `PrecinctCodeBlocks { r, precinct_index,
  px, py, sub_bands: Vec<PrecinctSubBand> }` — one `PrecinctSubBand`
  per sub-band of the `ResolutionLevel` in §B.9 packet order (just `LL`
  at `r = 0`; `[HL, LH, HH]` at `r ≥ 1`). Each `PrecinctSubBand`
  carries `grid_wide` × `grid_high` (exactly the
  `packet::SubBandGeometry { width, height }` the round-5 packet
  reader consumes) plus a raster-order `Vec<PrecinctCodeBlock>` matching
  the §B.10.8 walk order. Each `PrecinctCodeBlock { cbx, cby, x0, y0,
  x1, y1 }` records its in-precinct grid index and its sample corners
  on the sub-band domain, **clipped to both** the precinct projection
  and the sub-band's own bounds per §B.7 NOTE (a partition cell may
  extend past the sub-band edge; only the inside coefficients are
  coded, so `width()` / `height()` give the real coefficient count for
  rectangular interior blocks and a smaller-than-`2^xcb'` rectangle for
  edge blocks).

  The precinct projection onto each sub-band follows from §B.6 (precinct
  anchored at `(0, 0)` on the resolution-level domain, step `2^PPx`),
  §B.5 (the high-pass sub-bands at resolution level `r ≥ 1` sit at
  decomposition level `nb = NL - r + 1`, one wavelet level finer than
  the resolution-level domain at scale `2^(NL - r)`), and Equation B-20
  (the reference-grid precinct step `2^(PPx + NL - r)`): dividing by the
  sub-band scale `2^(NL - r + 1)` gives projected exponent `PPx - 1` at
  `r ≥ 1`. At `r = 0` the LL sub-band coincides with the resolution-
  level domain and the projection is the identity (exponent `PPx`). The
  enumeration anchors the projected precinct partition at `(0, 0)` on
  each sub-band (`anchor = floor(tb_lo / 2^pcb_exp)`, precinct cell `p`
  covers `[(anchor + p)·2^pcb_exp, (anchor + p + 1)·2^pcb_exp)` clipped
  to `[tb_lo, tb_hi)`), then enumerates the §B.7 code-block cells (step
  `2^xcb'`, anchored at `(0, 0)`) intersecting each precinct cell.

  Per §B.9 ("code-blocks confined to the relevant precinct") each
  code-block must belong to exactly one precinct, so the enumeration
  clamps the §B.7 effective exponent to the projected footprint
  exponent. In a conformant stream this is a no-op (default `PPx = 15`
  → footprint `2^14`, real code-blocks ≤ `2^6`); it matters only at the
  degenerate literal-§B.7 edge where `r ≥ 1` and `xcb' = min(xcb, PPx)
  = PPx > PPx - 1`, where without the clamp a single code-block would
  span two adjacent precincts. The clamp is the only reading of §B.9
  under which "confined to the precinct" remains well-defined and is
  flagged in the doc comment for downstream auditors.

  Ten new unit tests against the aligned 64×64 NL = 1 tile-component
  with `PPx = PPy = 4` (4 r=0 precincts each with a 2×2 grid of 8×8 LL
  blocks; 16 r=1 precincts each with one 8×8 block per HL/LH/HH
  sub-band; first + last precinct corner anchoring), a tiling-coverage
  check (all 16 precincts × all code-blocks across the HL band cover
  every sub-band sample exactly once), an offset `[5, 37)×[5, 37)`
  tile-component exercising left-edge clipping (precinct 0 anchored at
  resolution-level zero, first code-block clipped to a 3-wide block at
  `[5, 8)`), a `[0, 20)×[0, 20)` max-precinct sub-band exercising right-
  edge §B.7-NOTE clipping (bottom-right block clipped to `[16, 20)²`),
  the `SubBandGeometry` bridge (grid sums == `(32/8)² = 16`), max-
  precinct single-precinct mode (one 64×64 code-block), out-of-range
  index → `Error::InvalidTilePartIndex`, and the empty-resolution-level
  corner. 113 tests total pass (103 prior + 10 new); cargo fmt-check +
  clippy `-D warnings` clean (both default + `--no-default-features`
  builds). No new error variants — the function reuses the existing
  `Error::InvalidTilePartIndex` for the out-of-range precinct index.

  Built solely against
  `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` (§B.5 — lead-in
  describing the high-pass sub-bands at decomposition level `nb = NL -
  r + 1`, Equation B-15 sub-band corners on the sub-band domain; §B.6 —
  precinct partition anchored at `(0, 0)`, step `2^PPx`; §B.7 —
  Equation B-17 / B-18 effective code-block exponents, code-block
  partition anchored at `(0, 0)`, §B.7 NOTE on code-blocks extending
  past the sub-band edge; §B.9 — "the code-block contributions appear
  in raster order, confined to the bounds established by the relevant
  precinct" and "only code-blocks that contain samples from the
  relevant sub-band, confined to the precinct, have any representation
  in the packet"; §B.10.8 — the raster order the packet header walks
  the per-precinct code-blocks in; §B.12.1.3 / Equation B-20 — the
  `2^(PP + NL - r)` reference-grid precinct step that establishes the
  projected precinct exponent on each sub-band when divided by the
  sub-band scale `2^(NL - r + 1)`).

  §B.12 progression-order packet iteration (Equation B-20 / B-21
  across all five orders LRCP / RLCP / RPCL / PCRL / CPRL) and §B.8
  layer / §B.9 packet assembly land in a later round.

* **Clean-room round 8 (2026-05-24).** Precinct partitioning (T.800
  §B.6 — Equation B-16) and code-block partitioning (§B.7 — Equation
  B-17 / Equation B-18) on top of the round-7 `ResolutionLevel`
  (`geometry` submodule). New
  `geometry::derive_precinct_partition(level, exponents)` takes a
  `ResolutionLevel` and a `PrecinctExponents { ppx, ppy }` and returns
  a `PrecinctPartition { exponents, num_wide, num_high }` whose
  `num_wide` / `num_high` follow Equation B-16:
  `numprecinctswide = ceil(trx1/2^PPx) - floor(trx0/2^PPx)` when
  `trx1 > trx0` (else 0), symmetrically for `numprecinctshigh`.
  `PrecinctPartition::num_precincts()` returns
  `num_wide * num_high` widened to `u64`. The partition is anchored at
  `(0, 0)` on the reduced-resolution tile-component domain, so the
  origin term is `floor(trx0/2^PPx)` (not `ceil`), which is what lets
  an offset tile-component straddle one extra precinct cell.
  `geometry::precinct_exponents_at(precincts, r)` decodes the `(PPx,
  PPy)` in force at resolution level `r` from a `COD` / `COC` precinct
  byte vector per Table A.21 (low nibble = `PPx`, high nibble = `PPy`,
  first byte → `r = 0` / NLLL band); an empty vector returns the
  maximum-precinct default `PPx = PPy = 15` per Table A.13 (`Scod`
  bit 0 clear). New
  `geometry::derive_code_block_dimensions(r, xcb, ycb, exponents)`
  returns `CodeBlockDimensions { xcb, ycb }` (the effective `xcb'` /
  `ycb'`) per Equation B-17 / B-18: `xcb' = min(xcb, PPx - 1)` at
  `r = 0`, `min(xcb, PPx)` at `r > 0` (symmetrically for `ycb'`), with
  the `PP - 1` computed via saturating subtraction so the
  Table-A.21-legal `PPx = PPy = 0` at the NLLL band clamps to a `1×1`
  partition rather than wrapping. `xcb` / `ycb` are the **real**
  exponents (Table A.18: the `COD` / `COC` stored byte `+ 2`); the
  caller adds the `+ 2`, the function applies the §B.7 clamp only.
  `CodeBlockDimensions::{width, height}` expose `2^xcb'` / `2^ycb'`.
  Eleven new unit tests: max-precinct default; Table A.21 nibble
  decode; aligned 64×64 precinct count (`NL = 1`, 16×16 precinct → 4
  precincts at `r = 0`, 16 at `r = 1`); offset tile-component
  exercising the `floor` origin term; single-precinct max-precinct
  mode; empty-resolution-level zero count; code-block exponents
  unclamped / clamped at `r > 0`, the `PP - 1` shave at `r = 0`, the
  `PP = 0` saturation corner, and asymmetric per-axis clamping. 103
  tests total pass (92 prior + 11 new); cargo fmt-check + clippy
  `-D warnings` clean (both default + `--no-default-features` builds).
  No new error variants — both functions are total (the precinct count
  and code-block clamp never fail; geometry validity is established by
  the `COD` / SIZ parsers upstream).

  Built solely against
  `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf` (§B.6 — Equation B-16
  precinct count, precinct anchoring at `(0, 0)`; §B.7 — Equation B-17
  / B-18 effective code-block exponents, code-block partition anchored
  at `(0, 0)`, §B.7 NOTE on code-blocks extending past the sub-band
  edge; Table A.18 — `xcb = value + 2`; Table A.21 — precinct nibble
  layout; Table A.13 — maximum-precinct `PPx = PPy = 15` default).

  §B.8 layer formation, §B.9 packet assembly, and the §B.12
  progression-order packet iterator (Equation B-20 / B-21) land in
  round 9. The precinct → code-block enumeration (which actual
  code-blocks fall in a given precinct of a given sub-band, clipped
  to both the sub-band and precinct bounds) is the bridge between this
  round's counts and the round-5 `packet` reader's `PacketGeometry`
  input; it lands in round 9.

* **Clean-room round 7 (2026-05-22).** Per-resolution-level +
  per-sub-band geometry on top of the round-6 `TileComponentGeometry`
  (`geometry` submodule, T.800 §B.5 — Equation B-14 / Equation B-15 /
  Table B.1). New `geometry::derive_resolution_levels(tc, NL)` takes a
  `TileComponentGeometry` plus the `NL` (number of decomposition
  levels) signalled by the `COD` or `COC` marker for that component
  and returns a typed `Vec<ResolutionLevel>` of length `NL + 1`,
  indexed by resolution level `r = 0..=NL`. Each `ResolutionLevel
  { r, n_l, trx0, try0, trx1, try1, sub_bands: Vec<SubBand> }` carries
  its own bounding-sample rectangle on the tile-component domain per
  Equation B-14 (`trx0 = ceil(tcx0 / 2^(NL - r))`, symmetrically for
  the other three corners), implemented via a `ceil_div_pow2(tc, n)`
  helper that uses the closed-form `(tc + (1 << n) - 1) >> n` for
  `n < 32` and a saturating branch for `n = 32` to dodge `1u64 << 32`
  overflow. Each `SubBand { orientation: SubBandOrientation, nb,
  tbx0, tby0, tbx1, tby1 }` carries its corners per Equation B-15
  (`tbx0 = ceil((tcx0 - 2^(nb-1)·xob) / 2^nb)`, symmetrically), with
  the orientation displacements `(xob, yob)` looked up from Table B.1
  (`LL = (0, 0)`, `HL = (1, 0)`, `LH = (0, 1)`, `HH = (1, 1)`).
  Sub-band corners are computed in signed `i64` arithmetic to surface
  the `tcx0 - 2^(nb-1)·xob < 0` corner, then clamped to zero per
  §B.5's implicit non-negativity assumption for sub-band coordinates.
  `SubBandOrientation::{xob, yob}` expose the Table B.1 entries as
  `u32`. The `sub_bands` vector follows §B.5's lead-in ("The lowest
  resolution level, r = 0, is represented by the NLLL band"): a
  **single** `SubBand` with orientation `LL` and `nb = NL` at `r = 0`,
  and **three** sub-bands `[HL, LH, HH]` at decomposition level
  `nb = NL - r + 1` for every `r ≥ 1`. The `NL = 0` corner (no
  wavelet decomposition) emits a single resolution level with one
  `LL` sub-band identical to the tile-component. `NL = 32` (the
  Table A.15 upper bound) is handled without overflow. Twelve new
  unit tests against the geometry of an aligned `64×64` tile-component
  (`NL = 1`, `NL = 3`) plus an offset `[1, 5)×[1, 5)` tile-component
  exercising the signed-corner math (HL → `(0, 1)..(2, 3)`, LH →
  `(1, 0)..(3, 2)`, HH → `(0, 0)..(2, 2)`), plus Table B.1 lookup,
  `NL = 0` corner, `NL = 32` no-overflow corner, and resolution-level
  counting + LL-only-at-r=0 + HL/LH/HH-at-r>=1 + dimension-halving
  invariants. Ninety-two tests total pass (80 prior + 12 new); cargo
  fmt-check + clippy `-D warnings` clean (both default +
  `--no-default-features` builds). No new error variants — the
  function never fails; `NL` is bounded by the `COD` parser at parse
  time (Table A.15: `0..=32`) and the function's `debug_assert!`
  guards on `NL ≤ 32` reflect that invariant.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (§B.5 lead-in describing `r = 0` as the NLLL band; Equation B-14
  resolution-level corners; Equation B-15 sub-band corners; Table B.1
  sub-band orientation displacements `(xob, yob)`; §B.5 closing
  paragraph on sub-band width = `tbx1 - tbx0` and height =
  `tby1 - tby0`).

  §B.6 precinct partitioning (Equation B-16 `numprecinctswide` /
  `numprecinctshigh` from the `COD` / `COC` `PPx` / `PPy` bytes),
  §B.7 sub-band → code-block partitioning (Equations B-17 / B-18
  with `xcb` / `ycb` exponent offsets), and §B.12 progression-order
  packet iteration land in round 8.

* **Clean-room round 6 (2026-05-22).** Per-tile + per-component
  coordinate-geometry derivation (`geometry` submodule, T.800 §B.2 /
  §B.3 / §B.5). New `geometry::derive_tile_geometry(siz, t)` takes a
  parsed `Siz` and a tile-grid index `t` (the `Isot` from a `SOT`
  marker) and returns a typed `TileGeometry { tile_index, p, q, tx0,
  ty0, tx1, ty1, components: Vec<TileComponentGeometry> }`. Reference-
  grid corners follow T.800 Equations B-6 (`p = t mod numXtiles`,
  `q = floor(t / numXtiles)`), B-7 (`tx0 = max(XTOsiz + p*XTsiz,
  XOsiz)`), B-8 (`ty0` symmetric), B-9 (`tx1 = min(XTOsiz +
  (p+1)*XTsiz, Xsiz)`), B-10 (`ty1` symmetric). Per-component bounds
  follow Equation B-12 with ceiling division (`tcx0 =
  ceil(tx0/XRsizi)`, etc.). `geometry::image_area(siz)` exposes the
  per-component image-area bounding box per Equation B-1 (`x0 =
  ceil(XOsiz/XRsizc)`, `x1 = ceil(Xsiz/XRsizc)`, …), and
  `geometry::tile_grid_extent(siz)` returns `(numXtiles, numYtiles)`
  per Equation B-5. `geometry::validate_siz(siz)` checks the
  inter-field invariants from Equations B-3 (`XTOsiz <= XOsiz`,
  `YTOsiz <= YOsiz`), B-4 (`XTsiz + XTOsiz > XOsiz`, `YTsiz + YTOsiz
  > YOsiz`), and §B.2's non-empty image-area requirement (`Xsiz >
  XOsiz`, `Ysiz > YOsiz`). Internal `ceil_div_u32` uses
  `(a + b - 1) / b` with `checked_add` overflow guard. Tile-grid
  arithmetic widens to `u64` for the `XTOsiz + (p+1)*XTsiz` term to
  preserve correctness on extreme-corner `XTsiz` values near
  `u32::MAX` before clipping back to `min(Xsiz)`. Sixteen new unit
  tests, all driven by spec-quoted numeric examples: image-area
  matches §B.4's two-component 1432×954 worked example (component 0
  → 1280×720 at (152, 234)..(1432, 954); component 1 → 640×360 at
  (76, 117)..(716, 477)); tile-grid extent matches §B.4's 4×4 = 16
  tiles; per-tile derivation matches §B.4's quoted tx0 / tx1 / ty0 /
  ty1 quartets across all sixteen tile indices; interior-tile
  per-component dims match §B.4's "interior tiles are 396×297 on
  component 0 but (198×148, 198×149) on component 1 depending on
  q-parity" observation; first-tile clamping to image offset and
  last-tile clamping to image extent both verified; out-of-range
  tile index rejected as `InvalidTilePartIndex`; single-tile
  single-component grid; three-to-one sub-sampling exercising the
  per-component ceiling-divide corner; and three `validate_siz`
  rejection cases (XTOsiz > XOsiz, XTsiz + XTOsiz <= XOsiz, empty
  image area). Eighty tests total pass (64 prior + 16 new); cargo
  fmt-check + clippy `-D warnings` clean (both default +
  `--no-default-features` builds). No new error variants — geometry
  failures are surfaced via the existing `Error::InvalidMarkerLength`
  (invariant violation) and `Error::InvalidTilePartIndex` (out-of-
  range `t`).

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (§B.2 — Equation B-1 / B-2 image-area + per-component bounds; §B.3
  — Equations B-3 / B-4 invariants, B-5 tile-grid extent, B-6 tile
  index to `(p, q)`, B-7 / B-8 / B-9 / B-10 per-tile reference-grid
  bounds, B-11 dimensions; §B.4 worked example for test corpus; §B.5
  — Equation B-12 / B-13 per-component tile mapping).

  Resolution-level + sub-band + precinct partitioning (T.800 §B.5
  Equation B-14 / Table B.1 for sub-band corners, §B.6 Equation B-16
  for precinct counts, §B.7 Equations B-17 / B-18 for code-block
  dims) and the §B.12 progression-order packet iterator lands in
  round 7.

* **Clean-room round 5 (2026-05-22).** Tier-2 packet-header reading
  primitives (`packet` submodule, T.800 §B.10). New
  `packet::PacketBitReader` implements the §B.10.1 bit-stuffing rule
  (MSB-first; after every `0xFF` byte the next byte's MSB is a
  stuffed zero, stripped on read). `packet::TagTree` is a stateful
  2-D hierarchical-minimum tag-tree decoder per §B.10.2: levels are
  built root-first by halving the leaf grid, each node carries a
  `(current_value, fully_decoded)` pair, and the
  `decode_below_threshold(x, y, T, reader)` / `decode_value(x, y,
  reader)` query forms commit only as many bits as needed and preserve
  causality across calls so adjacent code-blocks / layers do not
  re-read bits the spec already committed. `packet::decode_coding_passes`
  decodes the §B.10.6 / Table B.4 Huffman for 1..164 coding passes
  (`0` → 1; `10` → 2; `1100`/`1101`/`1110` → 3/4/5; prefix `1111`
  + 5 bits → 6..36; prefix `1111 11111` + 7 bits → 37..164).
  `packet::LblockState` + `packet::decode_segment_length` implement
  the §B.10.7.1 codeword-segment length read: leading `k` ones plus
  terminating zero increment `Lblock` by `k` (initial 3, monotone
  non-decreasing), then `(Lblock + floor(log2 passes))` bits encode
  the length. `packet::PrecinctState` + `packet::SubBandState`
  carry the per-(precinct, sub-band) inclusion + zero-bitplane tag
  trees, the per-block `already_included` flag, and the per-block
  `Lblock` state across the layers of one precinct's packet
  sequence; layout is initialised from the first packet's
  `PacketGeometry` and a mismatch on subsequent packets is
  rejected. `packet::decode_packet_header(bytes, geometry, state,
  sop_eph)` reads one full packet header per the §B.10.8 master
  order — zero-length bit; for each sub-band, for each code-block in
  raster order: inclusion-tag-tree query (or 1-bit signal if
  already included), zero-bitplane tag-tree value (on first
  inclusion only), coding-passes Huffman, Lblock increment + segment
  length — and returns a typed `PacketHeader { non_zero_length,
  contributions: Vec<CodeBlockContribution>, bytes_consumed,
  num_code_blocks }`. Optional SOP / EPH framing per `SopEphMode`
  (T.800 §A.8.1 / §A.8.2, COD `Scod` bits `0x02` / `0x04`).
  `packet::walk_packet_headers(body, packets, sop_eph)` composes the
  per-packet reader across a tile-part body (typically
  `TilePart::body_offset .. body_offset + body_len`): given a slice
  of `(precinct_index, PacketGeometry)` tuples in codestream order it
  decodes each header, advances `bytes_consumed + total_body_bytes`
  bytes for the packet's body, and returns `Vec<PacketHeader>`.
  Twenty-four new unit tests cover the bit reader (MSB-first ordering
  + `0xFF`-stuffing + pack/unpack round-trip), tag tree (1×1
  decode_value, 1×1 threshold partial + threshold true, state
  retention, 2×2 with shared root), the coding-passes Huffman
  across all three ranges (1..5, 6..36, 37..164), Lblock-incremented
  segment lengths (initial, +2 increment, multi-pass extra bits),
  packet-header happy paths (empty, single-block first inclusion,
  already-included one-bit, not-yet-included partial tag tree,
  three-sub-band packet at resolution > 0), two-packet walker
  retaining inclusion across layers, overrun rejection against a
  short body, SOP+EPH consumption, and precinct-state layout
  mismatch rejection. Sixty-four tests total pass; cargo fmt-check +
  clippy `-D warnings` clean (both default + `--no-default-features`
  builds). Two new error variants `Error::InvalidPacketHeader`
  (malformed bit sequence or geometry mismatch) and
  `Error::PacketHeaderOverrun` (walker exhausted body before
  geometry's packet count was satisfied). The codestream parser
  (rounds 1-3) and JP2 wrapper (round 4) are untouched.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (T.800 §B.10.1 — bit-stuffing, §B.10.2 + Figure B.12 — tag trees,
  §B.10.3 — zero-length packet bit, §B.10.4 — code-block inclusion,
  §B.10.5 — zero bit-plane information, §B.10.6 + Table B.4 —
  coding-passes Huffman, §B.10.7.1 — single codeword-segment
  length, §B.10.8 — master order, §A.8.1 — SOP marker, §A.8.2 —
  EPH marker).

  Geometry computation (T.800 §B.6 precinct partitioning, §B.7
  sub-band → code-block partitioning, §B.12 progression-order
  iteration) lands in round 6; round 5 takes the geometry as caller
  input. §B.10.7.2 multi-codeword-segment splitting is also deferred
  — round 5 emits one segment length per included code-block.

* **Clean-room round 4 (2026-05-21).** JP2 ISO BMFF box wrapper
  parser (`jp2` submodule, T.800 / ISO/IEC 15444-1 Annex I). New
  `jp2::parse_jp2(&[u8]) -> Result<Jp2Container, Error>` walks the
  top-level box chain — `jP  ` signature (§I.5.1), `ftyp` (§I.5.2 /
  Tables I.3 / I.4), `jp2h` superbox (§I.5.3 / Figure I.7) carrying
  `ihdr` (§I.5.3.1 / Tables I.5 / I.6) + optional `bpcc` (§I.5.3.2 /
  Tables I.7 / I.8) + one or more `colr` (§I.5.3.3 / Tables I.9 /
  I.10 / I.11), and the first `jp2c` Contiguous Codestream box
  (§I.5.4) — into a typed `Jp2Container { ftyp: Ftyp, header:
  Jp2Header, codestream_offset, codestream_len }`. `Ftyp` preserves
  brand + minor version + the compatibility-list `CLi` entries and
  exposes `is_jp2_compatible()` (true iff one CLi is `'jp2 '`).
  `Ihdr` preserves the raw `BPC` byte plus convenience accessors
  `bit_depth()` / `is_signed()` / `varies_in_bit_depth()`. `Colr`
  decodes both enumerated (`METH = 1`, EnumCS 16 = sRGB, 17 =
  greyscale, 18 = sYCC, other = `Reserved(u32)`) and ICC-profile
  (`METH = 2`, raw bytes preserved) methods; reserved methods are
  accepted-and-skipped per T.800 §I.5.3.3. All three box-length
  encodings handled per T.800 §I.4: standard `LBox`, extended
  `LBox = 1` + 8-byte `XLBox`, and `LBox = 0` ("until end of file").
  Spec invariants enforced: `jp2h` first-child-is-`ihdr`, at most
  one `bpcc`, at least one `colr`, `bpcc` required when `BPC =
  0xFF`. Optional `xml ` / `jp2i` / `uuid` etc. boxes appearing
  between `ftyp` and `jp2c` are tolerated and skipped by length.
  Fourteen new unit tests against synthetic JP2 byte buffers
  covering happy path, ICC-profile colr, 3-component `bpcc`,
  extended-length `jp2c`, `LBox = 0` last-box framing, intermediate
  unknown box skip, plus rejection cases (missing signature, bad
  signature magic, missing ftyp, `BPC = 0xFF` without `bpcc`,
  `jp2h` with no `colr`, truncated box, reserved `LBox` value, and
  brand-compatibility recognition). Forty tests total pass; cargo
  fmt-check + clippy `-D warnings` clean. The codestream parser
  (rounds 1-3) is untouched.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (T.800 Annex I §I.4, §I.5.1, §I.5.2 + Tables I.3 / I.4, §I.5.3 +
  Figure I.7, §I.5.3.1 + Tables I.5 / I.6, §I.5.3.2 + Tables I.7 /
  I.8, §I.5.3.3 + Tables I.9 / I.10 / I.11, §I.5.4).

* **Clean-room round 3 (2026-05-21).** Typed tile-part marker parsers.
  Six new typed marker structs — `Coc` (T.800 §A.6.2), `Qcc`
  (§A.6.5), `Rgn` (§A.6.3), `Poc` + `PocProgression` (§A.6.6),
  `Plt` (§A.7.3), `Ppt` (§A.7.5) — plus a new `TilePartMarker` enum
  exposing them along with the existing `Cod` / `Qcd` and a `Com`
  catch-all (§A.9.2). `TilePart` now surfaces a
  `markers: Vec<TilePartMarker>` field carrying the marker chain
  parsed out of each tile-part header in codestream order; the
  walker no longer length-skips these segments. 8-bit vs 16-bit
  component-index width is selected from the codestream's `Csiz`
  per T.800 (`Csiz < 257` → 8 bits, `Csiz >= 257` → 16 bits) for
  COC, QCC, RGN, and POC. PLT decodes its `Iplt` 7-bit
  variable-length packet-length stream (T.800 Table A.36) into a
  `Vec<u32>`, validates that every PLT segment ends with a
  completed packet length (`A.7.3`), and rejects 32-bit overflow.
  `TilePart` is now `Clone` (no longer `Copy`) because it owns a
  `Vec` of marker payloads. Ten new unit tests covering COC, QCC,
  RGN, POC (with `CEpoc = 0` → 256 interpretation), PLT (single
  and multi-segment with distinct `Zplt`), PLT VLQ overrun
  rejection, PPT, full-marker-chain ordering across all 9 typed
  variants, and an out-of-range COC `NL` rejection. Twenty-six
  tests total pass.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (T.800 §A.6.2 / Table A.22 / A.23 / A.15 (COC), §A.6.3 / Table
  A.24 / A.25 / A.26 (RGN), §A.6.5 / Table A.31 (QCC), §A.6.6 /
  Table A.32 (POC), §A.7.3 / Table A.37 / Table A.36 (PLT), §A.7.5 /
  Table A.39 (PPT), §A.9.2 (COM)).

* **Clean-room round 2 (2026-05-21).** SOT / SOD tile-part walker.
  New `Sot` / `TilePart` / `J2kCodestream` types and
  `walk_tile_parts(bytes, header)` / `parse_codestream(bytes)` entry
  points return an ordered list of tile-parts with the parsed
  `(Isot, Psot, TPsot, TNsot)` quartet plus byte offsets of the SOT
  marker, SOD marker, and bit-stream body inside the input slice.
  Both fixed-`Psot` and `Psot == 0` ("body until EOC") framings are
  supported per T.800 §A.4.2. Tile-part-header markers are
  validated against T.800 Table A.2's per-header allow-list — main-
  header-only markers (`SOC`, `SIZ`, `CAP`, `PRF`, `CRG`, `TLM`,
  `PLM`, `PPM`) trigger `Error::UnexpectedMainHeaderMarker`; legal
  in-tile-part markers (`COD`, `COC`, `RGN`, `QCD`, `QCC`, `POC`,
  `PLT`, `PPT`, `COM`) are skipped by length. Nine new unit tests
  covering single/multi-tile-part happy paths, Psot-zero streaming,
  overrun rejection, missing-EOC, illegal-marker-in-tile-part, COM
  injection, wrong-Lsot, and offset reporting against synthetic
  buffers. Sixteen tests total pass.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (T.800 §A.2 / Table A.2 / §A.4.2 / Table A.5 / Table A.6 /
  §A.4.3 / Table A.7 / §A.4.4 / Table A.8).

* **Clean-room round 1 (2026-05-20).** Initial JPEG 2000 Part-1
  main-header parser: `SOC`, `SIZ`, `COD`, `QCD` marker segments are
  recognised, length-checked, and decoded into a typed `J2kHeader`
  struct (image extent, tile layout, per-component sample precision +
  sign + sub-sampling, progression order, decomposition levels,
  code-block geometry exponents, wavelet kernel, quantisation style,
  guard bits). Optional `CAP` / `PRF` / `COM` / `COC` / `QCC` / `RGN`
  / `POC` / `PLM` / `PPM` / `TLM` markers are skipped by length.
  Seven unit tests against synthesised byte buffers covering the
  happy path, multi-component case, optional-marker skip, missing
  `SOC` / `COD`, and invalid `Csiz`.

  Built solely against `docs/image/jpeg2000/T-REC-T.800-201906-S.pdf`
  (ITU-T T.800 / ISO/IEC 15444-1, §A.4 / §A.5 / §A.6 — Tables A.4,
  A.9–A.11, A.12–A.21, A.27–A.30).

  `decode_jpeg2000` and `encode_jpeg2000` still return
  `Error::NotImplemented`; body-decode (tier-1, tier-2, wavelet,
  dequant, MCT) is queued for future rounds.

### Changed

* **Orphan rebuild (2026-05-20).** The crate was reset to a clean-room
  scaffold. The prior implementation contained module-level docstrings
  and inline comments whose provenance could not be defended against
  the workspace clean-room rule (