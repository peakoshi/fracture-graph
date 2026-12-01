#![forbid(unsafe_code)]

use std::collections::BTreeSet;

use fracture_graph::{
    Bond, BondId, DetachedIsland, Error, Fixed, FractureEvent, Impact, MAX_BONDS, MAX_PIECES,
    MAX_STRESS_HOPS, Piece, PieceId, SupportGraph, Vec3,
};

fn xyz(x: i32, y: i32, z: i32) -> Vec3 {
    Vec3::new(Fixed::from_i32(x), Fixed::from_i32(y), Fixed::from_i32(z))
}

fn piece(id: u32, x: i32, anchored: bool) -> Piece {
    Piece {
        id: PieceId(id),
        mass: Fixed::ONE,
        center: xyz(x, 0, 0),
        anchored,
        integrity: Fixed::ONE,
    }
}

fn bond(id: u32, a: u32, b: u32, strength: i32) -> Bond {
    Bond {
        id: BondId(id),
        a: PieceId(a),
        b: PieceId(b),
        strength: Fixed::from_i32(strength),
        area: Fixed::ONE,
    }
}

fn hit(x: i32, strength: i32) -> Impact {
    Impact {
        point: xyz(x, 0, 0),
        impulse: xyz(0, -strength, 0),
        radius: Fixed::ZERO,
        falloff: Fixed::ZERO,
    }
}

#[test]
fn a_two_anchor_span_falls_only_after_both_supports_fail() {
    let pieces = [
        piece(1, 0, true),
        piece(2, 1, false),
        piece(3, 2, false),
        piece(4, 3, true),
    ];
    let bonds = [bond(8, 1, 2, 3), bond(1, 2, 3, 9), bond(4, 3, 4, 3)];
    let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
    assert_eq!(graph.anchored_mass(), Fixed::from_i32(4));
    let checkpoint = graph.snapshot();
    let before = graph.digest();
    let first = graph.apply_impact(hit(0, 4)).unwrap();
    assert_eq!(first.broken_bonds, [BondId(8)]);
    assert!(first.detached.is_empty());
    assert_eq!(graph.anchored_mass(), Fixed::from_i32(4));

    let second = graph.apply_impact(hit(3, 4)).unwrap();
    assert_eq!(second.broken_bonds, [BondId(4)]);
    let [span] = second.detached.as_slice() else {
        panic!("expected one span")
    };
    assert_eq!(span.pieces, [PieceId(2), PieceId(3)]);
    assert_eq!(span.total_mass, Fixed::from_i32(2));
    assert_eq!(span.center_of_mass.x, Fixed::from_ratio(3, 2).unwrap());
    let share = Fixed::from_ratio(3, 7).unwrap().to_bits();
    assert_eq!(span.linear_velocity.y.to_bits(), -2 * share);
    assert_eq!(span.angular_kick.z.to_bits(), -3 * share);
    assert_eq!(graph.anchored_mass(), Fixed::from_i32(2));
    let after = graph.digest();
    assert_eq!(
        graph.apply_impact(hit(1, 100)).unwrap(),
        FractureEvent::default()
    );
    assert_eq!(graph.digest(), after);
    assert_eq!(graph.is_broken(BondId(1)), Some(false));

    let mut fork = graph.clone();
    fork.restore(&checkpoint).unwrap();
    assert_eq!(fork.digest(), before);
    assert_eq!(fork.apply_impact(hit(0, 4)).unwrap(), first);
    assert_eq!(fork.apply_impact(hit(3, 4)).unwrap(), second);
    assert_eq!(fork.digest(), after);
    assert_eq!(fork.snapshot(), graph.snapshot());
    fork.restore(&checkpoint).unwrap();
    assert_ne!(fork.apply_impact(hit(3, 4)).unwrap(), first);
    assert_ne!(fork.digest(), graph.digest());
}

#[test]
fn initial_islands_are_canonical_and_at_rest() {
    let pieces = [
        piece(9, 0, true),
        piece(6, -3, false),
        piece(4, 2, false),
        piece(1, 1, false),
    ];
    let bonds = [bond(2, 4, 1, 0)];
    let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
    let islands = graph.detached_islands();
    assert_eq!(islands.len(), 2);
    assert_eq!(islands[0].pieces, [PieceId(1), PieceId(4)]);
    assert_eq!(islands[1].pieces, [PieceId(6)]);
    assert!(islands.iter().all(|island| island.linear_velocity == Vec3::ZERO && island.angular_kick == Vec3::ZERO));
    assert_eq!(graph.anchored_mass(), Fixed::ONE);
    assert_eq!(graph.initial_mass(), Fixed::from_i32(4));
    assert_eq!(graph.is_broken(BondId(2)), Some(false));
    assert_eq!(graph.is_supported(PieceId(999)), None);
    assert_eq!(graph.is_broken(BondId(999)), None);
    assert_eq!(
        graph.apply_impact(hit(1, 100)).unwrap(),
        FractureEvent::default()
    );

    let mut empty = SupportGraph::build(&[], &[]).unwrap();
    assert_eq!(empty.initial_mass(), Fixed::ZERO);
    assert!(empty.detached_islands().is_empty());
    assert_eq!(
        empty.apply_impact(hit(0, 100)).unwrap(),
        FractureEvent::default()
    );
}

#[test]
fn range_falloff_and_area_apply_before_the_strict_break_threshold() {
    let pieces = [piece(1, 3, true), piece(2, 4, false)];
    let bonds = [Bond {
        area: Fixed::from_i32(2),
        ..bond(1, 1, 2, 2)
    }];
    let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
    let before = graph.digest();
    let impact = hit(0, 8);
    for (radius, falloff, impulse) in [
        (2, Fixed::ZERO, impact.impulse),
        (3, Fixed::ONE, impact.impulse),
        (6, Fixed::ONE, impact.impulse),
        (6, Fixed::ZERO, Vec3::ZERO),
    ] {
        assert_eq!(
            graph
                .apply_impact(Impact {
                    radius: Fixed::from_i32(radius),
                    falloff,
                    impulse,
                    ..impact
                })
                .unwrap(),
            FractureEvent::default()
        );
        assert_eq!(graph.digest(), before);
    }
    let event = graph
        .apply_impact(Impact {
            radius: Fixed::from_i32(3),
            ..impact
        })
        .unwrap();
    assert_eq!(event.broken_bonds, [BondId(1)]);
    assert_eq!(event.detached[0].pieces, [PieceId(2)]);

    let raw_bit = Fixed::from_bits(1);
    let mut thin = SupportGraph::build(
        &pieces,
        &[Bond {
            area: raw_bit,
            ..bond(1, 1, 2, 1)
        }],
    )
    .unwrap();
    let exactly = Impact {
        impulse: Vec3::new(raw_bit, Fixed::ZERO, Fixed::ZERO),
        ..hit(3, 0)
    };
    assert!(thin.apply_impact(exactly).unwrap().broken_bonds.is_empty());
    let above = Impact {
        impulse: Vec3::new(Fixed::from_bits(2), Fixed::ZERO, Fixed::ZERO),
        ..exactly
    };
    assert_eq!(thin.apply_impact(above).unwrap().broken_bonds, [BondId(1)]);
}

#[test]
fn propagation_counts_hops_and_uses_the_strongest_arrival() {
    let limit = MAX_STRESS_HOPS as u32;
    let pieces: Vec<_> = (0..=limit + 1)
        .map(|id| piece(id, id as i32, id == 0))
        .collect();
    let bonds: Vec<_> = (1..=limit + 1)
        .map(|id| bond(id, id - 1, id, if id < limit { 100 } else { 0 }))
        .collect();
    let mut line = SupportGraph::build(&pieces, &bonds).unwrap();
    let event = line.apply_impact(hit(0, 8)).unwrap();
    assert_eq!(event.broken_bonds, [BondId(limit)]);
    assert_eq!(
        event.detached[0].pieces,
        [PieceId(limit), PieceId(limit + 1)]
    );
    assert_eq!(line.is_broken(BondId(limit + 1)), Some(false));

    let mut pieces = [
        piece(0, 0, true),
        piece(1, 1, false),
        piece(2, 2, false),
        piece(3, 3, false),
        piece(4, 4, false),
    ];
    let mut bonds = [
        bond(0, 0, 1, 2),
        bond(1, 0, 2, 100),
        bond(2, 1, 3, 100),
        bond(3, 2, 3, 100),
        bond(4, 3, 4, 3),
    ];
    let mut diamond = SupportGraph::build(&pieces, &bonds).unwrap();
    assert_eq!(
        diamond.apply_impact(hit(0, 8)).unwrap().broken_bonds,
        [BondId(0)]
    );

    bonds[4].strength = Fixed::ONE;
    pieces[2].integrity = Fixed::ZERO;
    let mut conducting = SupportGraph::build(&pieces, &bonds).unwrap();
    assert_eq!(
        conducting.apply_impact(hit(0, 8)).unwrap().broken_bonds,
        [BondId(0), BondId(4)]
    );

    pieces[1].integrity = Fixed::ZERO;
    let mut insulated = SupportGraph::build(&pieces, &bonds).unwrap();
    assert_eq!(
        insulated.apply_impact(hit(0, 8)).unwrap().broken_bonds,
        [BondId(0)]
    );
}

#[test]
fn extreme_inputs_keep_wide_comparisons_and_clamp_only_the_result() {
    let anchor = Piece {
        center: Vec3::new(Fixed::MAX, Fixed::MAX, Fixed::MAX),
        mass: Fixed::from_bits(1),
        ..piece(1, 0, true)
    };
    let slab = Piece {
        center: Vec3::new(Fixed::MIN, Fixed::MIN, Fixed::MIN),
        mass: Fixed::from_bits(1),
        ..piece(2, 1, false)
    };
    let bonds = [Bond {
        strength: Fixed::MAX,
        ..bond(1, 1, 2, 0)
    }];
    let mut graph = SupportGraph::build(&[anchor, slab], &bonds).unwrap();
    let impulse = Vec3::new(Fixed::MAX, Fixed::MAX, Fixed::MIN);
    assert!(
        graph
            .apply_impact(Impact {
                radius: Fixed::MAX,
                impulse,
                ..hit(0, 0)
            })
            .unwrap()
            .broken_bonds
            .is_empty()
    );

    let mut hit = Impact {
        point: anchor.center,
        impulse: Vec3::new(Fixed::MAX, Fixed::ZERO, Fixed::ZERO),
        ..hit(0, 0)
    };
    assert!(graph.apply_impact(hit).unwrap().broken_bonds.is_empty());
    hit.impulse = impulse;
    let event = graph.apply_impact(hit).unwrap();
    assert_eq!(event.broken_bonds, [BondId(1)]);
    assert_eq!(event.detached[0].center_of_mass, slab.center);
    assert_eq!(event.detached[0].total_mass, slab.mass);
    assert_eq!(event.detached[0].linear_velocity, impulse);
    assert_eq!(
        event.detached[0].angular_kick,
        Vec3::new(Fixed::MIN, Fixed::MAX, Fixed::ZERO)
    );
}

#[test]
fn invalid_inputs_and_foreign_snapshots_have_typed_errors() {
    let left = piece(1, 0, true);
    let right = piece(2, 1, false);
    let link = bond(3, 1, 2, 1);
    for (pieces, error) in [
        ([left, left], Error::DuplicatePiece(left.id)),
        (
            [
                Piece {
                    mass: Fixed::ZERO,
                    ..left
                },
                right,
            ],
            Error::InvalidMass(left.id),
        ),
        (
            [
                Piece {
                    mass: Fixed::MAX,
                    ..left
                },
                right,
            ],
            Error::MassOverflow,
        ),
        (
            [
                Piece {
                    integrity: Fixed::from_bits(-1),
                    ..left
                },
                right,
            ],
            Error::InvalidIntegrity(left.id),
        ),
        (
            [
                Piece {
                    integrity: Fixed::MAX,
                    ..left
                },
                right,
            ],
            Error::InvalidIntegrity(left.id),
        ),
    ] {
        assert_eq!(SupportGraph::build(&pieces, &[]).unwrap_err(), error);
    }
    for (links, error) in [
        (vec![link, link], Error::DuplicateBond(link.id)),
        (
            vec![link, bond(4, 2, 1, 2)],
            Error::DuplicateConnection(left.id, right.id),
        ),
        (vec![Bond { b: left.id, ..link }], Error::SelfBond(link.id)),
        (
            vec![Bond {
                b: PieceId(8),
                ..link
            }],
            Error::UnknownPiece {
                bond: link.id,
                piece: PieceId(8),
            },
        ),
        (
            vec![Bond {
                strength: Fixed::MIN,
                ..link
            }],
            Error::InvalidStrength(link.id),
        ),
        (
            vec![Bond {
                area: Fixed::ZERO,
                ..link
            }],
            Error::InvalidArea(link.id),
        ),
    ] {
        assert_eq!(
            SupportGraph::build(&[left, right], &links).unwrap_err(),
            error
        );
    }

    let mut graph = SupportGraph::build(&[left, right], &[link]).unwrap();
    graph.apply_impact(hit(0, 2)).unwrap();
    let before = graph.snapshot();
    let digest = graph.digest();
    for (impact, error) in [
        (
            Impact {
                radius: Fixed::MIN,
                ..hit(0, 2)
            },
            Error::InvalidRadius,
        ),
        (
            Impact {
                falloff: Fixed::from_bits(-1),
                ..hit(0, 2)
            },
            Error::InvalidFalloff,
        ),
        (
            Impact {
                falloff: Fixed::MAX,
                ..hit(0, 2)
            },
            Error::InvalidFalloff,
        ),
    ] {
        assert_eq!(graph.apply_impact(impact), Err(error));
        assert_eq!(graph.snapshot(), before);
    }
    let foreign = SupportGraph::build(
        &[left, right],
        &[Bond {
            area: Fixed::from_i32(2),
            ..link
        }],
    )
    .unwrap();
    assert_eq!(
        graph.restore(&foreign.snapshot()),
        Err(Error::IncompatibleSnapshot)
    );
    assert_eq!(graph.snapshot(), before);
    assert_eq!(graph.digest(), digest);
}

#[test]
fn graph_limits_admit_full_capacity_and_reject_one_more() {
    let n = MAX_PIECES as u32;
    let mut pieces: Vec<_> = (0..n).map(|id| piece(id, id as i32, id == 0)).collect();
    let mut bonds: Vec<_> = (1..=4)
        .flat_map(|offset| {
            (0..n).map(move |id| bond((offset - 1) * n + id, id, (id + offset) % n, 4))
        })
        .collect();
    assert_eq!(bonds.len(), MAX_BONDS);
    let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
    assert_eq!(graph.anchored_mass(), Fixed::from_i32(n as i32));
    let event = graph
        .apply_impact(Impact {
            radius: Fixed::MAX,
            ..hit(0, 8)
        })
        .unwrap();
    assert_eq!(event.broken_bonds.len(), MAX_BONDS);
    assert_eq!(event.detached.len(), MAX_PIECES - 1);
    assert_eq!(graph.anchored_mass(), Fixed::ONE);
    assert_eq!(event.detached.last().unwrap().pieces, [PieceId(n - 1)]);
    bonds.push(bond(MAX_BONDS as u32, 0, 5, 4));
    assert_eq!(
        SupportGraph::build(&pieces, &bonds).unwrap_err(),
        Error::TooManyBonds(MAX_BONDS + 1)
    );
    pieces.push(piece(n, n as i32, true));
    assert_eq!(
        SupportGraph::build(&pieces, &[]).unwrap_err(),
        Error::TooManyPieces(MAX_PIECES + 1)
    );
}

fn flood(mut reached: BTreeSet<PieceId>, intact: &[Bond]) -> BTreeSet<PieceId> {
    loop {
        let before = reached.len();
        for bond in intact {
            if reached.contains(&bond.a) {
                reached.insert(bond.b);
            }
            if reached.contains(&bond.b) {
                reached.insert(bond.a);
            }
        }
        if reached.len() == before {
            return reached;
        }
    }
}

fn agrees_with_oracle(
    pieces: &[Piece],
    bonds: &[Bond],
    breaks: &BTreeSet<BondId>,
    graph: &SupportGraph,
    islands: &[DetachedIsland],
) -> bool {
    let intact: Vec<_> = bonds
        .iter()
        .copied()
        .filter(|bond| !breaks.contains(&bond.id))
        .collect();
    let supported = flood(
        pieces
            .iter()
            .filter(|piece| piece.anchored)
            .map(|piece| piece.id)
            .collect(),
        &intact,
    );
    if pieces
        .iter()
        .any(|piece| graph.is_supported(piece.id) != Some(supported.contains(&piece.id)))
        || bonds
            .iter()
            .any(|bond| graph.is_broken(bond.id) != Some(breaks.contains(&bond.id)))
    {
        return false;
    }
    let anchored_mass: i64 = pieces
        .iter()
        .filter(|piece| supported.contains(&piece.id))
        .map(|piece| piece.mass.to_bits())
        .sum();
    if anchored_mass != graph.anchored_mass().to_bits() {
        return false;
    }

    let mut unsupported: BTreeSet<_> = pieces
        .iter()
        .map(|piece| piece.id)
        .filter(|id| !supported.contains(id))
        .collect();
    let mut accounted = i128::from(anchored_mass);
    for island in islands {
        let Some(&first) = unsupported.first() else {
            return false;
        };
        let members = flood(BTreeSet::from([first]), &intact);
        if !members.iter().copied().eq(island.pieces.iter().copied()) {
            return false;
        }
        let mass: i128 = pieces
            .iter()
            .filter(|piece| members.contains(&piece.id))
            .map(|piece| i128::from(piece.mass.to_bits()))
            .sum();
        if mass != i128::from(island.total_mass.to_bits()) {
            return false;
        }
        for (axis, center) in [
            island.center_of_mass.x,
            island.center_of_mass.y,
            island.center_of_mass.z,
        ]
        .into_iter()
        .enumerate()
        {
            let moment: i128 = pieces
                .iter()
                .filter(|piece| members.contains(&piece.id))
                .map(|piece| {
                    let coordinate =
                        [piece.center.x, piece.center.y, piece.center.z][axis].to_bits();
                    i128::from(piece.mass.to_bits()) * i128::from(coordinate)
                })
                .sum();
            if moment / mass != i128::from(center.to_bits()) {
                return false;
            }
        }
        accounted += mass;
        unsupported.retain(|id| !members.contains(id));
    }
    unsupported.is_empty() && accounted == i128::from(graph.initial_mass().to_bits())
}

#[test]
fn oracle_detects_a_missing_member_and_a_flipped_support() {
    let pieces = [piece(1, 0, true), piece(2, 2, false), piece(3, 3, false)];
    let bonds = [bond(1, 1, 2, 1), bond(2, 2, 3, 10)];
    let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
    graph.apply_impact(hit(0, 4)).unwrap();
    let breaks = BTreeSet::from([BondId(1)]);
    let mut reported = graph.detached_islands().to_vec();
    assert!(agrees_with_oracle(
        &pieces, &bonds, &breaks, &graph, &reported
    ));
    reported[0].pieces.pop();
    assert!(!agrees_with_oracle(
        &pieces, &bonds, &breaks, &graph, &reported
    ));

    let mut wrong_pieces = pieces;
    wrong_pieces[2].anchored = true;
    let mut wrong_graph = SupportGraph::build(&wrong_pieces, &bonds).unwrap();
    wrong_graph.apply_impact(hit(0, 4)).unwrap();
    assert_ne!(graph.digest(), wrong_graph.digest());
    assert!(!agrees_with_oracle(
        &pieces,
        &bonds,
        &breaks,
        &wrong_graph,
        wrong_graph.detached_islands()
    ));
}

fn next(seed: &mut u32) -> u32 {
    *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
    *seed >> 8
}

fn shuffle<T>(items: &mut [T], seed: &mut u32) {
    for end in (1..items.len()).rev() {
        items.swap(end, next(seed) as usize % (end + 1));
    }
}

#[test]
fn seeded_lattices_match_reachability_and_mass_after_every_impact() {
    const WIDTH: u32 = 6;
    const HEIGHT: u32 = 5;
    for trial in 0..24 {
        let mut seed = trial;
        let mut pieces = Vec::new();
        let mut bonds = Vec::new();
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let id = x + y * WIDTH;
                pieces.push(Piece {
                    center: xyz(x as i32 - 3, y as i32 - 2, -1),
                    mass: Fixed::from_ratio(1 + i64::from(next(&mut seed) % 8), 3).unwrap(),
                    integrity: Fixed::from_ratio(i64::from(next(&mut seed) % 5), 4).unwrap(),
                    ..piece(id, x as i32, y == 0 && (x == 0 || x == WIDTH - 1))
                });
                for neighbor in [
                    x.checked_sub(1).map(|_| id - 1),
                    y.checked_sub(1).map(|_| id - WIDTH),
                ]
                .into_iter()
                .flatten()
                {
                    bonds.push(bond(
                        bonds.len() as u32,
                        neighbor,
                        id,
                        1 + (next(&mut seed) % 8) as i32,
                    ));
                }
            }
        }

        let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
        let mut alternate_bonds: Vec<_> = bonds
            .iter()
            .map(|bond| Bond {
                a: bond.b,
                b: bond.a,
                ..*bond
            })
            .collect();
        let mut alternate_pieces = pieces.clone();
        shuffle(&mut alternate_bonds, &mut seed);
        shuffle(&mut alternate_pieces, &mut seed);
        let mut alternate = SupportGraph::build(&alternate_pieces, &alternate_bonds).unwrap();
        assert_eq!(graph.digest(), alternate.digest());
        let mut breaks = BTreeSet::new();
        assert!(agrees_with_oracle(
            &pieces,
            &bonds,
            &breaks,
            &graph,
            graph.detached_islands()
        ));
        for tick in 0..16 {
            let point = pieces[next(&mut seed) as usize % pieces.len()].center;
            let impact = Impact {
                point,
                radius: Fixed::from_i32((next(&mut seed) % 4) as i32),
                falloff: Fixed::from_ratio(i64::from(next(&mut seed) % 3), 2).unwrap(),
                ..hit(0, 1 + (next(&mut seed) % 14) as i32)
            };
            let event = graph.apply_impact(impact).unwrap();
            assert_eq!(
                event,
                alternate.apply_impact(impact).unwrap(),
                "trial {trial}, tick {tick}"
            );
            assert_eq!(graph.digest(), alternate.digest());
            assert!(event.broken_bonds.is_sorted());
            for id in event.broken_bonds {
                assert!(breaks.insert(id));
            }
            assert!(
                agrees_with_oracle(&pieces, &bonds, &breaks, &graph, graph.detached_islands()),
                "trial {trial}, tick {tick}"
            );
        }
        assert!(!breaks.is_empty(), "trial {trial} must exercise damage");
        assert!(
            !graph.detached_islands().is_empty(),
            "trial {trial} must exercise detachment"
        );
    }
}
