#![forbid(unsafe_code)]

use fracture_graph::{
    Bond, BondId, Fixed, FractureEvent, Impact, Piece, PieceId, SupportGraph, Vec3,
};

fn stone(id: u32, x: i32, y: i32, mass: i32, anchored: bool) -> Piece {
    Piece {
        id: PieceId(id),
        mass: Fixed::from_i32(mass),
        center: Vec3::new(Fixed::from_i32(x), Fixed::from_i32(y), Fixed::ZERO),
        anchored,
        integrity: Fixed::ONE,
    }
}

fn joint(id: u32, a: u32, b: u32, strength: i32) -> Bond {
    Bond {
        id: BondId(id),
        a: PieceId(a),
        b: PieceId(b),
        strength: Fixed::from_i32(strength),
        area: Fixed::ONE,
    }
}

fn show(label: &str, graph: &SupportGraph, event: &FractureEvent) {
    let supported = graph.anchored_mass().to_bits();
    let fallen = graph.initial_mass().to_bits() - supported;
    let draw = |id| {
        if graph.is_supported(PieceId(id)) == Some(true) {
            '='
        } else {
            'v'
        }
    };
    println!(
        "{label:<12}  {}{} {}{} {}{}   {:>8} {:>8}",
        draw(10),
        draw(11),
        draw(20),
        draw(21),
        draw(30),
        draw(31),
        supported >> 32,
        fallen >> 32
    );
    let broken: Vec<_> = event.broken_bonds.iter().map(|id| id.0).collect();
    println!("  broken bonds: {broken:?}");
    if !event.detached.is_empty() {
        println!("  island    pieces       mass     center x    velocity y");
        for (index, island) in event.detached.iter().enumerate() {
            let ids: Vec<_> = island.pieces.iter().map(|id| id.0).collect();
            let center_x = island.center_of_mass.x.to_bits() as f64 / (1_u64 << 32) as f64;
            let velocity_y = island.linear_velocity.y.to_bits() as f64 / (1_u64 << 32) as f64;
            println!(
                "  {:<9} {:<12} {:>4} {:>12.2} {:>13.4}",
                index + 1,
                format!("{ids:?}"),
                island.total_mass.to_bits() >> 32,
                center_x,
                velocity_y
            );
        }
    }
    println!(
        "  digest: {}",
        blake3::Hash::from_bytes(graph.digest()).to_hex()
    );
}

fn main() -> Result<(), fracture_graph::Error> {
    let piers = [
        stone(1, 0, 0, 4, true),
        stone(2, 3, 0, 4, true),
        stone(3, 6, 0, 4, true),
        stone(4, 9, 0, 4, true),
    ];
    let deck = [
        stone(10, 1, 1, 2, false),
        stone(11, 2, 1, 2, false),
        stone(20, 4, 1, 2, false),
        stone(21, 5, 1, 2, false),
        stone(30, 7, 1, 2, false),
        stone(31, 8, 1, 2, false),
    ];
    let pieces = [piers.as_slice(), deck.as_slice()].concat();
    let bonds = [
        joint(101, 1, 10, 2),
        joint(102, 10, 11, 128),
        joint(103, 11, 2, 5),
        joint(201, 2, 20, 5),
        joint(202, 20, 21, 128),
        joint(203, 21, 3, 2),
        joint(301, 3, 30, 7),
        joint(302, 30, 31, 128),
        joint(303, 31, 4, 7),
    ];
    let mut bridge = SupportGraph::build(&pieces, &bonds)?;
    println!("Three stone spans between four anchored piers");
    println!("'=' supported deck, 'v' falling deck. Anchor paths: 1-2 / 2-3 / 3-4");
    println!("Stage         Deck      Anchored Detached");
    show("Before", &bridge, &FractureEvent::default());

    let checkpoint = bridge.snapshot();
    let hit = Impact {
        point: piers[1].center,
        impulse: Vec3::new(Fixed::ZERO, Fixed::from_i32(-12), Fixed::ZERO),
        radius: Fixed::ZERO,
        falloff: Fixed::ZERO,
    };
    let event = bridge.apply_impact(hit)?;
    println!("Impact at pier 2 (downward impulse 12)");
    show("After", &bridge, &event);
    let digest = bridge.digest();
    bridge.restore(&checkpoint)?;
    assert_eq!(bridge.apply_impact(hit)?, event);
    assert_eq!(bridge.digest(), digest);
    println!("Surviving anchor path: span 3 between piers 3 and 4");
    println!(
        "  replay: {}",
        blake3::Hash::from_bytes(bridge.digest()).to_hex()
    );
    Ok(())
}
