#![forbid(unsafe_code)]

use fracture_graph::{
    Bond, BondId, Fixed, FractureEvent, Impact, Piece, PieceId, SupportGraph, Vec3,
};

fn record(out: &mut Vec<u8>, graph: &SupportGraph, event: &FractureEvent) {
    fn word(out: &mut Vec<u8>, value: u32) {
        out.extend(value.to_le_bytes());
    }

    out.extend(graph.digest());
    word(out, event.broken_bonds.len() as u32);
    for id in &event.broken_bonds {
        word(out, id.0);
    }
    word(out, event.detached.len() as u32);
    for island in &event.detached {
        word(out, island.pieces.len() as u32);
        for id in &island.pieces {
            word(out, id.0);
        }
        out.extend(island.total_mass.to_bits().to_le_bytes());
        for vector in [
            island.center_of_mass,
            island.linear_velocity,
            island.angular_kick,
        ] {
            for value in [vector.x, vector.y, vector.z] {
                out.extend(value.to_bits().to_le_bytes());
            }
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let at = |x| Vec3::new(Fixed::from_i32(x), Fixed::ZERO, Fixed::ZERO);
    let pieces = [
        Piece {
            id: PieceId(1),
            mass: Fixed::ONE,
            center: at(0),
            anchored: true,
            integrity: Fixed::ONE,
        },
        Piece {
            id: PieceId(9),
            mass: Fixed::from_ratio(3, 2)?,
            center: at(1),
            anchored: false,
            integrity: Fixed::ONE,
        },
        Piece {
            id: PieceId(31),
            mass: Fixed::from_ratio(5, 4)?,
            center: at(2),
            anchored: false,
            integrity: Fixed::ONE,
        },
        Piece {
            id: PieceId(4),
            mass: Fixed::ONE,
            center: at(3),
            anchored: true,
            integrity: Fixed::ONE,
        },
        Piece {
            id: PieceId(7),
            mass: Fixed::from_bits(1),
            center: at(-7),
            anchored: false,
            integrity: Fixed::ZERO,
        },
    ];
    let bond = |id, a, b, strength| Bond {
        id: BondId(id),
        a: PieceId(a),
        b: PieceId(b),
        strength: Fixed::from_i32(strength),
        area: Fixed::ONE,
    };
    let bonds = [bond(25, 1, 9, 2), bond(12, 9, 31, 9), bond(14, 31, 4, 4)];
    let first = Impact {
        point: at(0),
        impulse: at(4),
        radius: Fixed::ZERO,
        falloff: Fixed::ONE,
    };
    let second = Impact {
        point: at(3),
        impulse: Vec3::new(Fixed::from_i32(3), Fixed::from_i32(-4), Fixed::ZERO),
        ..first
    };
    let mut graph = SupportGraph::build(&pieces, &bonds)?;
    let mut bytes = Vec::new();
    record(&mut bytes, &graph, &FractureEvent::default());
    let event = graph.apply_impact(first)?;
    assert_eq!(event.broken_bonds, [BondId(25)]);
    assert!(event.detached.is_empty());
    record(&mut bytes, &graph, &event);

    let checkpoint = graph.snapshot();
    let event = graph.apply_impact(second)?;
    assert_eq!(event.broken_bonds, [BondId(14)]);
    assert_eq!(event.detached[0].pieces, [PieceId(9), PieceId(31)]);
    record(&mut bytes, &graph, &event);

    let mut reversed = SupportGraph::build(
        &pieces.into_iter().rev().collect::<Vec<_>>(),
        &bonds
            .into_iter()
            .rev()
            .map(|bond| Bond {
                a: bond.b,
                b: bond.a,
                ..bond
            })
            .collect::<Vec<_>>(),
    )?;
    reversed.restore(&checkpoint)?;
    let replay = reversed.apply_impact(second)?;
    assert_eq!(event, replay);
    assert_eq!(graph.digest(), reversed.digest());

    let hash = blake3::hash(&bytes).to_hex();
    assert_eq!(
        hash.as_str(),
        "58f8e18b2e1cb1fc944f0340d9d721d4342ddae7e1c1c446537b965e82dce199"
    );
    println!("portable state and event corpus: {hash}");
    Ok(())
}
