use std::collections::BTreeSet;
use std::sync::Arc;

use crate::{DetachedIsland, Fixed, Vec3};

pub const MAX_PIECES: usize = 4_096;
pub const MAX_BONDS: usize = 16_384;

/// Caller-assigned stable piece identifier.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Hash)]
pub struct PieceId(pub u32);

/// Caller-assigned stable bond identifier.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Hash)]
pub struct BondId(pub u32);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Piece {
    pub id: PieceId,
    /// Positive mass. The sum of all piece masses must fit in Q32.32.
    pub mass: Fixed,
    /// Position in the graph's coordinate frame.
    pub center: Vec3,
    /// An anchor remains supported even if all its bonds break.
    pub anchored: bool,
    /// How much stress this piece transmits, in the range 0 through 1.
    pub integrity: Fixed,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Bond {
    pub id: BondId,
    /// One end of an undirected bond.
    pub a: PieceId,
    /// The other end. Each unordered pair may have at most one bond.
    pub b: PieceId,
    /// Nonnegative impulse per unit area required to reach the break threshold.
    pub strength: Fixed,
    /// Positive area in the caller's squared length units.
    pub area: Fixed,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, thiserror::Error)]
pub enum Error {
    #[error("{0} pieces exceeds the limit of {MAX_PIECES}")]
    TooManyPieces(usize),
    #[error("{0} bonds exceeds the limit of {MAX_BONDS}")]
    TooManyBonds(usize),
    #[error("duplicate piece {0:?}")]
    DuplicatePiece(PieceId),
    #[error("piece {0:?} must have positive mass")]
    InvalidMass(PieceId),
    #[error("piece {0:?} must have integrity in [0, 1]")]
    InvalidIntegrity(PieceId),
    #[error("total mass exceeds the Q32.32 range")]
    MassOverflow,
    #[error("duplicate bond {0:?}")]
    DuplicateBond(BondId),
    #[error("bond {0:?} connects a piece to itself")]
    SelfBond(BondId),
    #[error("bond {bond:?} references unknown piece {piece:?}")]
    UnknownPiece { bond: BondId, piece: PieceId },
    #[error("multiple bonds connect {0:?} and {1:?}")]
    DuplicateConnection(PieceId, PieceId),
    #[error("bond {0:?} must have nonnegative strength")]
    InvalidStrength(BondId),
    #[error("bond {0:?} must have positive area")]
    InvalidArea(BondId),
    #[error("impact radius must be nonnegative")]
    InvalidRadius,
    #[error("impact falloff must be in [0, 1]")]
    InvalidFalloff,
    #[error("snapshot belongs to a different graph definition")]
    IncompatibleSnapshot,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Edge {
    pub(crate) bond: Bond,
    pub(crate) ends: [usize; 2],
}

#[derive(Debug)]
pub(crate) struct Definition {
    pub(crate) pieces: Vec<Piece>,
    pub(crate) edges: Vec<Edge>,
    pub(crate) incident: Vec<Vec<usize>>,
    total_mass: Fixed,
    fingerprint: [u8; 32],
}

/// Opaque in-memory rollback state. Equivalent graph definitions can share snapshots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Snapshot {
    fingerprint: [u8; 32],
    pub(crate) broken: Vec<bool>,
    pub(crate) supported: Vec<bool>,
    pub(crate) detached: Vec<DetachedIsland>,
}

/// Authored graph and its current damage. Clones share the immutable definition.
#[derive(Clone, Debug)]
pub struct SupportGraph {
    pub(crate) definition: Arc<Definition>,
    pub(crate) state: Snapshot,
}

impl SupportGraph {
    /// Validates and canonicalizes the inputs.
    ///
    /// Unsupported components start detached at rest. An empty graph is valid.
    pub fn build(pieces: &[Piece], bonds: &[Bond]) -> Result<Self, Error> {
        if pieces.len() > MAX_PIECES {
            return Err(Error::TooManyPieces(pieces.len()));
        }
        if bonds.len() > MAX_BONDS {
            return Err(Error::TooManyBonds(bonds.len()));
        }

        let mut pieces = pieces.to_vec();
        pieces.sort_unstable_by_key(|piece| piece.id);
        let total_mass = validate_pieces(&pieces)?;

        let mut bonds = bonds.to_vec();
        bonds.sort_unstable_by_key(|bond| bond.id);
        for pair in bonds.windows(2) {
            if pair[0].id == pair[1].id {
                return Err(Error::DuplicateBond(pair[0].id));
            }
        }
        let mut edges = Vec::with_capacity(bonds.len());
        let mut incident = vec![Vec::new(); pieces.len()];
        let mut endpoints = BTreeSet::new();
        for bond in bonds {
            let edge = resolve_bond(bond, &pieces)?;
            if !endpoints.insert((edge.bond.a, edge.bond.b)) {
                return Err(Error::DuplicateConnection(edge.bond.a, edge.bond.b));
            }
            for end in edge.ends {
                incident[end].push(edges.len());
            }
            edges.push(edge);
        }

        let fingerprint = definition_digest(&pieces, &edges, total_mass);
        let state = Snapshot {
            fingerprint,
            broken: vec![false; edges.len()],
            supported: vec![true; pieces.len()],
            detached: Vec::new(),
        };
        let mut graph = Self {
            definition: Arc::new(Definition {
                pieces,
                edges,
                incident,
                total_mass,
                fingerprint,
            }),
            state,
        };
        graph.state.detached = graph.detach_unsupported(None);
        Ok(graph)
    }

    /// Captures the current damage and detachment history.
    pub fn snapshot(&self) -> Snapshot {
        self.state.clone()
    }

    /// Restores state from an equivalent definition. A rejected restore leaves the graph intact.
    pub fn restore(&mut self, state: &Snapshot) -> Result<(), Error> {
        if state.fingerprint != self.definition.fingerprint {
            return Err(Error::IncompatibleSnapshot);
        }
        self.state.clone_from(state);
        Ok(())
    }

    /// Returns whether the piece still has a path to an anchor, or `None` for an unknown ID.
    pub fn is_supported(&self, id: PieceId) -> Option<bool> {
        let index = self
            .definition
            .pieces
            .binary_search_by_key(&id, |piece| piece.id)
            .ok()?;
        Some(self.state.supported[index])
    }

    /// Returns the bond's break flag, or `None` for an unknown ID.
    pub fn is_broken(&self, id: BondId) -> Option<bool> {
        let index = self
            .definition
            .edges
            .binary_search_by_key(&id, |edge| edge.bond.id)
            .ok()?;
        Some(self.state.broken[index])
    }

    /// Exact mass of every authored piece.
    pub fn initial_mass(&self) -> Fixed {
        self.definition.total_mass
    }

    /// Exact mass of pieces still connected to anchors, including the anchors.
    pub fn anchored_mass(&self) -> Fixed {
        let bits = self
            .definition
            .pieces
            .iter()
            .zip(&self.state.supported)
            .filter(|&(_, supported)| *supported)
            .map(|(piece, _)| piece.mass.to_bits())
            .sum();
        Fixed::from_bits(bits)
    }

    /// All detached islands, ordered by their smallest piece ID.
    pub fn detached_islands(&self) -> &[DetachedIsland] {
        &self.state.detached
    }

    /// BLAKE3 digest of the canonical definition, damage, and island history.
    pub fn digest(&self) -> [u8; 32] {
        let mut digest = Digest::new(b"fracture-graph/state/v1\0");
        digest.0.update(&self.definition.fingerprint);
        digest.flags(&self.state.broken);
        digest.flags(&self.state.supported);
        digest.count(self.state.detached.len());
        for island in &self.state.detached {
            digest.count(island.pieces.len());
            for id in &island.pieces {
                digest.u32(id.0);
            }
            digest.fixed(island.total_mass);
            digest.vec3(island.center_of_mass);
            digest.vec3(island.linear_velocity);
            digest.vec3(island.angular_kick);
        }
        digest.finish()
    }
}

fn validate_pieces(pieces: &[Piece]) -> Result<Fixed, Error> {
    for pair in pieces.windows(2) {
        if pair[0].id == pair[1].id {
            return Err(Error::DuplicatePiece(pair[0].id));
        }
    }
    let mut total_mass = Fixed::ZERO;
    for piece in pieces {
        if piece.mass <= Fixed::ZERO {
            return Err(Error::InvalidMass(piece.id));
        }
        if !(Fixed::ZERO..=Fixed::ONE).contains(&piece.integrity) {
            return Err(Error::InvalidIntegrity(piece.id));
        }
        total_mass = total_mass
            .checked_add(piece.mass)
            .ok_or(Error::MassOverflow)?;
    }
    Ok(total_mass)
}

fn resolve_bond(mut bond: Bond, pieces: &[Piece]) -> Result<Edge, Error> {
    if bond.a == bond.b {
        return Err(Error::SelfBond(bond.id));
    }
    if bond.strength < Fixed::ZERO {
        return Err(Error::InvalidStrength(bond.id));
    }
    if bond.area <= Fixed::ZERO {
        return Err(Error::InvalidArea(bond.id));
    }
    if bond.a > bond.b {
        std::mem::swap(&mut bond.a, &mut bond.b);
    }
    let index = |id| {
        pieces
            .binary_search_by_key(&id, |piece| piece.id)
            .map_err(|_| Error::UnknownPiece {
                bond: bond.id,
                piece: id,
            })
    };
    Ok(Edge {
        bond,
        ends: [index(bond.a)?, index(bond.b)?],
    })
}

fn definition_digest(pieces: &[Piece], edges: &[Edge], total_mass: Fixed) -> [u8; 32] {
    let mut digest = Digest::new(b"fracture-graph/definition/v1\0");
    digest.fixed(total_mass);
    digest.count(pieces.len());
    for piece in pieces {
        digest.u32(piece.id.0);
        digest.fixed(piece.mass);
        digest.vec3(piece.center);
        digest.flag(piece.anchored);
        digest.fixed(piece.integrity);
    }
    digest.count(edges.len());
    for edge in edges {
        digest.u32(edge.bond.id.0);
        digest.u32(edge.bond.a.0);
        digest.u32(edge.bond.b.0);
        digest.fixed(edge.bond.strength);
        digest.fixed(edge.bond.area);
    }
    digest.finish()
}

struct Digest(blake3::Hasher);

impl Digest {
    fn new(domain: &[u8]) -> Self {
        let mut hasher = blake3::Hasher::new();
        hasher.update(domain);
        Self(hasher)
    }

    fn count(&mut self, value: usize) {
        self.u32(value as u32);
    }

    fn u32(&mut self, value: u32) {
        self.0.update(&value.to_le_bytes());
    }

    fn fixed(&mut self, value: Fixed) {
        self.0.update(&value.to_bits().to_le_bytes());
    }

    fn vec3(&mut self, value: Vec3) {
        for axis in [value.x, value.y, value.z] {
            self.fixed(axis);
        }
    }

    fn flag(&mut self, value: bool) {
        self.0.update(&[u8::from(value)]);
    }

    fn flags(&mut self, values: &[bool]) {
        self.count(values.len());
        for &value in values {
            self.flag(value);
        }
    }

    fn finish(self) -> [u8; 32] {
        *self.0.finalize().as_bytes()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn digest_tracks_state_flags_independently_of_the_definition() {
        let piece = Piece {
            id: PieceId(15),
            mass: Fixed::ONE,
            center: Vec3::ZERO,
            anchored: true,
            integrity: Fixed::ONE,
        };
        let other = Piece {
            id: PieceId(16),
            anchored: false,
            ..piece
        };
        let bond = Bond {
            id: BondId(17),
            a: piece.id,
            b: other.id,
            strength: Fixed::ONE,
            area: Fixed::ONE,
        };

        let graph = SupportGraph::build(&[piece, other], &[bond]).unwrap();
        let mut damaged = graph.clone();
        damaged.state.broken[0] = true;
        assert_ne!(graph.digest(), damaged.digest());

        let mut unsupported = graph.clone();
        unsupported.state.supported[1] = false;
        assert_ne!(graph.digest(), unsupported.digest());
    }
}
