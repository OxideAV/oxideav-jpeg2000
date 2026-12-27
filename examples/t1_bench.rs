//! Block-coder micro-benchmark: the Annex D passes on their own, with
//! no codestream, wavelet or packet work around them.
//!
//! ```text
//! cargo run --release --no-default-features --example t1_bench -- [reps [blocks]]
//! ```
//!
//! Three sets of 64×64 code-blocks are synthesised (deterministic
//! pseudo-random magnitudes under a smooth spatial envelope, so that
//! significance comes in clusters as it does in a sub-band): `shallow`
//! (about 6 bit-planes), `mid` (about 9) and `deep` (about 14, where
//! the magnitude refinement pass dominates). Each set is encoded once
//! per repetition and decoded once per repetition; the fastest
//! repetition is reported, as nanoseconds per sample and per coded
//! byte, so that a busy machine disturbs the figure as little as
//! possible. The FNV-1a hashes cover the codewords and the decoded
//! coefficients: two builds can be compared for identical output.

#![forbid(unsafe_code)]

use oxideav_jpeg2000::geometry::SubBandOrientation;
use oxideav_jpeg2000::mq::MqDecoder;
use oxideav_jpeg2000::mqenc::MqEncoder;
use oxideav_jpeg2000::t1::{BitPlaneSequencer, CodeBlock, Coefficient, reset_contexts};
use std::time::Instant;

const SIDE: usize = 64;

fn fnv(hash: &mut u64, bytes: &[u8]) {
    for &byte in bytes {
        *hash = (*hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3);
    }
}

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
}

/// One block: magnitudes with a two-sided geometric distribution whose
/// scale follows a smooth envelope across the block.
fn synthetic_block(random: &mut Random, scale: u32) -> Vec<Coefficient> {
    let (cx, cy) = (random.next() % 64, random.next() % 64);
    let mut block = Vec::with_capacity(SIDE * SIDE);
    for y in 0..SIDE as u64 {
        for x in 0..SIDE as u64 {
            let distance = x.abs_diff(cx) + y.abs_diff(cy);
            // Envelope between 1/16 and 1 of the scale.
            let local = u64::from(scale) * (128 - distance).max(8) / 128;
            // Sum of two uniforms minus their mean, cubed towards
            // zero: mostly small values with a long tail.
            let a = random.next() % 1024;
            let b = random.next() % 1024;
            let spread = a.abs_diff(b);
            let magnitude = (local * spread * spread / (1024 * 1024)) as u32;
            block.push(Coefficient {
                magnitude,
                sigma: false,
                sign: magnitude != 0 && random.next() & 1 == 1,
                already_refined: false,
            });
        }
    }
    block
}

struct Coded {
    orientation: SubBandOrientation,
    targets: Vec<Coefficient>,
    planes: u32,
}

fn encode_block(block: &Coded) -> Vec<u8> {
    let mut state = CodeBlock::new(block.orientation, SIDE, SIDE);
    let mut encoder = MqEncoder::new();
    let mut ctx = reset_contexts();
    for plane in (0..block.planes).rev() {
        if plane + 1 != block.planes {
            state.significance_propagation_encode(plane, &block.targets, &mut encoder, &mut ctx);
            state.magnitude_refinement_encode(plane, &block.targets, &mut encoder, &mut ctx);
        }
        state.cleanup_encode(plane, &block.targets, &mut encoder, &mut ctx);
    }
    encoder.flush()
}

fn decode_block(block: &Coded, bytes: &[u8], state: &mut CodeBlock) {
    *state = CodeBlock::new(block.orientation, SIDE, SIDE);
    let mut decoder = MqDecoder::new(bytes);
    let mut ctx = reset_contexts();
    let mut sequencer = BitPlaneSequencer::new(block.planes - 1);
    sequencer
        .decode_passes(state, &mut decoder, &mut ctx, 3 * block.planes - 2)
        .expect("the benchmark codewords decode");
}

fn main() {
    if cfg!(debug_assertions) {
        eprintln!("benchmark requires --release");
        std::process::exit(1);
    }
    let mut arguments = std::env::args().skip(1);
    let reps: usize = arguments.next().map_or(40, |a| a.parse().expect("reps"));
    let blocks: usize = arguments.next().map_or(48, |a| a.parse().expect("blocks"));
    println!(
        "{blocks} blocks of {SIDE}x{SIDE}, fastest of {reps} repetitions\n\
         set       bytes   dec ns/sample  dec ns/byte  enc ns/sample  enc ns/byte        stream fnv      samples fnv"
    );
    for (name, scale) in [("shallow", 40u32), ("mid", 400), ("deep", 12_000)] {
        let mut random = Random(0x9e37_79b9_7f4a_7c15 ^ u64::from(scale));
        let orientations = [
            SubBandOrientation::HL,
            SubBandOrientation::LH,
            SubBandOrientation::HH,
            SubBandOrientation::LL,
        ];
        let set: Vec<Coded> = (0..blocks)
            .map(|i| {
                let targets = synthetic_block(&mut random, scale);
                let peak = targets.iter().map(|c| c.magnitude).max().unwrap_or(0);
                Coded {
                    orientation: orientations[i % 4],
                    targets,
                    planes: (32 - peak.leading_zeros()).max(1),
                }
            })
            .collect();
        let mut streams: Vec<Vec<u8>> = Vec::new();
        let mut encode_best = u128::MAX;
        for _ in 0..reps {
            let start = Instant::now();
            let coded: Vec<Vec<u8>> = set.iter().map(encode_block).collect();
            encode_best = encode_best.min(start.elapsed().as_nanos());
            streams = coded;
        }
        let mut state = CodeBlock::new(SubBandOrientation::LL, SIDE, SIDE);
        let mut decode_best = u128::MAX;
        let mut sample_hash = 0u64;
        for rep in 0..reps {
            let mut hash = 0xcbf2_9ce4_8422_2325_u64;
            let mut elapsed = 0u128;
            for (block, bytes) in set.iter().zip(&streams) {
                let start = Instant::now();
                decode_block(block, bytes, &mut state);
                elapsed += start.elapsed().as_nanos();
                if rep == 0 {
                    for v in 0..SIDE {
                        for u in 0..SIDE {
                            let c = state.coefficient(u, v);
                            assert_eq!(
                                (c.magnitude, c.sign && c.magnitude != 0),
                                {
                                    let t = block.targets[v * SIDE + u];
                                    (t.magnitude, t.sign)
                                },
                                "decode differs from the encoded block"
                            );
                            fnv(&mut hash, &c.magnitude.to_le_bytes());
                            fnv(&mut hash, &[u8::from(c.sign)]);
                        }
                    }
                }
            }
            if rep == 0 {
                sample_hash = hash;
            }
            decode_best = decode_best.min(elapsed);
        }
        let mut stream_hash = 0xcbf2_9ce4_8422_2325_u64;
        let mut bytes = 0usize;
        for stream in &streams {
            fnv(&mut stream_hash, stream);
            bytes += stream.len();
        }
        let samples = (blocks * SIDE * SIDE) as f64;
        println!(
            "{name:<8} {bytes:>7} {:>14.2} {:>12.2} {:>14.2} {:>12.2}  {stream_hash:016x} {sample_hash:016x}",
            decode_best as f64 / samples,
            decode_best as f64 / bytes as f64,
            encode_best as f64 / samples,
            encode_best as f64 / bytes as f64,
        );
    }
}
