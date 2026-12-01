# fracture-graph

Deterministic fracture for authored structures in games and simulations. Define pieces, anchor points, and bonds. Each impact reports newly broken bonds and detached islands with mass, center of mass, and initial velocity. Keep the snapshot before an impact to roll back and replay it.

```rust
use fracture_graph::{Bond, BondId, Fixed, Impact, Piece, PieceId, SupportGraph, Vec3};

let anchor = Piece {
    id: PieceId(1),
    mass: Fixed::ONE,
    center: Vec3::ZERO,
    anchored: true,
    integrity: Fixed::ONE,
};
let slab = Piece {
    id: PieceId(2),
    center: Vec3::new(Fixed::ONE, Fixed::ZERO, Fixed::ZERO),
    anchored: false,
    ..anchor
};
let bond = Bond {
    id: BondId(1),
    a: anchor.id,
    b: slab.id,
    strength: Fixed::ONE,
    area: Fixed::ONE,
};

let mut graph = SupportGraph::build(&[slab, anchor], &[bond])?;
let checkpoint = graph.snapshot();
let hit = Impact {
    point: slab.center,
    impulse: Vec3::new(Fixed::ZERO, Fixed::from_i32(-2), Fixed::ZERO),
    radius: Fixed::ZERO,
    falloff: Fixed::ZERO,
};
let event = graph.apply_impact(hit)?;
assert_eq!(event.broken_bonds, [bond.id]);
assert_eq!(event.detached[0].pieces, [slab.id]);

let digest = graph.digest();
graph.restore(&checkpoint)?;
assert_eq!(graph.apply_impact(hit)?, event);
assert_eq!(graph.digest(), digest);
# Ok::<(), fracture_graph::Error>(())
```

## Stone bridge demo

```sh
cargo run --example bridge_collapse
```

```text
Three stone spans between four anchored piers
'=' supported deck, 'v' falling deck. Anchor paths: 1-2 / 2-3 / 3-4
Stage         Deck      Anchored Detached
Before        == == ==         28        0
  broken bonds: []
  digest: 9b896fa612173b727e4db41e2f39adeb6a21a956eca8d2054f3d308ff92a2f9b
Impact at pier 2 (downward impulse 12)
After         vv vv ==         20        8
  broken bonds: [101, 103, 201, 203]
  island    pieces       mass     center x    velocity y
  1         [10, 11]        4         1.50       -0.7869
  2         [20, 21]        4         4.50       -0.7869
  digest: f78ea42cf7fb5faa4dda2ec065f61ac05f6ade7530c6476d589f1f2a41f2e6bf
Surviving anchor path: span 3 between piers 3 and 4
  replay: f78ea42cf7fb5faa4dda2ec065f61ac05f6ade7530c6476d589f1f2a41f2e6bf
```

## Solver contract

- Use consistent units, such as meters, kilograms, and seconds. Bond strength is impulse per unit area. Falloff and integrity are dimensionless. Q32.32 stores a signed 64-bit integer scaled by 2^-32. Square roots round down, division truncates toward zero, and out-of-range velocity components clamp to the fixed-point range.
- The impact seeds load at supported piece centers inside its radius. Radius zero selects coincident centers. Over eight passes, a bond conducts half the sender's load times integrity, and each receiver retains only its strongest arrival for that pass. The solver breaks a bond only when the load strictly exceeds strength times area. It applies marked breaks together after propagation.
- Island impulse shares use member peak loads divided by the greater of the incoming magnitude and the sum of all peaks. Anchored pieces absorb their share. The solver divides each island's share by its mass to get linear velocity. The angular kick is the cross product of the lever arm and linear velocity. The caller handles rendering and subsequent motion.
- The graph accepts up to 4,096 pieces and 16,384 bonds. IDs and undirected pairs must be unique. Components without an anchor start detached at rest, and detached pieces stop receiving stress. The stress and spin rules are game mechanics.
- The versioned BLAKE3 digest covers the authored graph, break flags, support flags, and detachment history with fixed-width little-endian fields in canonical ID order. Equivalent definitions can restore each other's opaque in-memory snapshots.

Licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.
