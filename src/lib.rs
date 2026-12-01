#![forbid(unsafe_code)]
#![doc = include_str!("../README.md")]

mod fixed;
mod graph;
mod solver;

pub use fixed::{Fixed, FixedError, Vec3};
pub use graph::{
    Bond, BondId, Error, MAX_BONDS, MAX_PIECES, Piece, PieceId, Snapshot, SupportGraph,
};
pub use solver::{DetachedIsland, FractureEvent, Impact, MAX_STRESS_HOPS};
