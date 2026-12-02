use crate::fixed::SCALE;
use crate::{BondId, Error, Fixed, PieceId, SupportGraph, Vec3};

/// Stress can cross at most this many bonds in an impact.
pub const MAX_STRESS_HOPS: usize = 8;

/// An instantaneous impulse centered at a point in the graph's frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Impact {
    pub point: Vec3,
    /// Momentum in mass times length per time units.
    pub impulse: Vec3,
    /// Nonnegative radius in the same length units as piece centers.
    pub radius: Fixed,
    /// Radial attenuation, from zero (uniform) to one (zero at the rim).
    pub falloff: Fixed,
}

/// Damage from one impact. Empty vectors mean no new breaks or detachment, respectively.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct FractureEvent {
    /// Newly broken bonds in ascending ID order.
    pub broken_bonds: Vec<BondId>,
    /// Newly detached components in ascending order of their smallest piece ID.
    pub detached: Vec<DetachedIsland>,
}

/// A connected component with no remaining path to an anchor.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DetachedIsland {
    /// The component's piece IDs, in ascending order.
    pub pieces: Vec<PieceId>,
    pub total_mass: Fixed,
    pub center_of_mass: Vec3,
    /// The component's share of the impulse divided by its mass.
    pub linear_velocity: Vec3,
    /// (Impact point - center of mass) crossed with linear velocity, in length squared per time.
    pub angular_kick: Vec3,
}

pub(crate) struct ImpactLoads {
    hit: Impact,
    peaks: Vec<i128>,
    divisor: i128,
}

impl SupportGraph {
    /// Applies an impulse to supported pieces and resolves all new bond failures together.
    ///
    /// A bond breaks when the strongest load at either end exceeds strength times area.
    /// In each of eight passes, a piece forwards half its current load times its integrity.
    /// Each receiver keeps the maximum arrival for that pass. Bonds intact at the start
    /// conduct for the entire impact. Invalid parameters leave the graph untouched.
    pub fn apply_impact(&mut self, hit: Impact) -> Result<FractureEvent, Error> {
        if hit.radius < Fixed::ZERO {
            return Err(Error::InvalidRadius);
        }
        if !(Fixed::ZERO..=Fixed::ONE).contains(&hit.falloff) {
            return Err(Error::InvalidFalloff);
        }

        let magnitude = squared_length(hit.impulse.wide()).isqrt() as i128;
        if magnitude == 0 {
            return Ok(FractureEvent::default());
        }

        let direct = self
            .definition
            .pieces
            .iter()
            .zip(&self.state.supported)
            .map(|(piece, supported)| {
                if *supported {
                    magnitude * radial_weight(piece.center, hit) / SCALE
                } else {
                    0
                }
            })
            .collect();
        let (peaks, failures) = self.propagate(direct);
        if failures.is_empty() {
            return Ok(FractureEvent::default());
        }

        let broken_bonds = failures
            .into_iter()
            .map(|index| {
                self.state.broken[index] = true;
                self.definition.edges[index].bond.id
            })
            .collect();
        let divisor = peaks.iter().sum::<i128>().max(magnitude);
        let detached = self.detach_unsupported(Some(&ImpactLoads {
            hit,
            peaks,
            divisor,
        }));
        self.state.detached.extend(detached.iter().cloned());
        self.state
            .detached
            .sort_unstable_by_key(|island| island.pieces[0]);
        Ok(FractureEvent {
            broken_bonds,
            detached,
        })
    }

    fn propagate(&self, mut current: Vec<i128>) -> (Vec<i128>, Vec<usize>) {
        let mut active: Vec<_> = current
            .iter()
            .enumerate()
            .filter_map(|(index, &load)| (load != 0).then_some(index))
            .collect();
        if active.is_empty() {
            return (current, Vec::new());
        }

        let mut peaks = current.clone();
        let mut next = vec![0; current.len()];
        let mut next_active = Vec::new();
        let mut failed = vec![false; self.definition.edges.len()];
        let mut failures = Vec::new();
        for _ in 0..MAX_STRESS_HOPS {
            for &sender in &active {
                let load = core::mem::take(&mut current[sender]);
                let scaled_load = load * SCALE;
                let integrity = self.definition.pieces[sender].integrity.wide();
                let forwarded = load * integrity / (2 * SCALE);
                for &index in &self.definition.incident[sender] {
                    let edge = &self.definition.edges[index];
                    let [a, b] = edge.ends;
                    let receiver = if a == sender { b } else { a };
                    if self.state.broken[index] || !self.state.supported[receiver] {
                        continue;
                    }
                    if !failed[index]
                        && scaled_load > edge.bond.strength.wide() * edge.bond.area.wide()
                    {
                        failed[index] = true;
                        failures.push(index);
                    }
                    if forwarded > next[receiver] {
                        if next[receiver] == 0 {
                            next_active.push(receiver);
                        }
                        next[receiver] = forwarded;
                    }
                }
            }

            if next_active.is_empty() {
                break;
            }
            for &piece in &next_active {
                peaks[piece] = peaks[piece].max(next[piece]);
            }
            std::mem::swap(&mut current, &mut next);
            std::mem::swap(&mut active, &mut next_active);
            next_active.clear();
        }
        failures.sort_unstable();
        (peaks, failures)
    }

    pub(crate) fn detach_unsupported(
        &mut self,
        loads: Option<&ImpactLoads>,
    ) -> Vec<DetachedIsland> {
        let mut reached = vec![false; self.definition.pieces.len()];
        let mut frontier = Vec::new();
        for (index, piece) in self.definition.pieces.iter().enumerate() {
            if piece.anchored {
                reached[index] = true;
                frontier.push(index);
            }
        }
        self.flood(&mut frontier, &mut reached);

        let mut islands = Vec::new();
        for start in 0..reached.len() {
            if reached[start] || !self.state.supported[start] {
                continue;
            }
            reached[start] = true;
            frontier.clear();
            frontier.push(start);
            self.flood(&mut frontier, &mut reached);
            frontier.sort_unstable();
            islands.push(self.summarize(&frontier, loads));
            for &member in &frontier {
                self.state.supported[member] = false;
            }
        }
        islands
    }

    fn flood(&self, frontier: &mut Vec<usize>, reached: &mut [bool]) {
        let mut cursor = 0;
        while cursor < frontier.len() {
            let piece = frontier[cursor];
            cursor += 1;
            for &index in &self.definition.incident[piece] {
                let [a, b] = self.definition.edges[index].ends;
                let neighbor = if a == piece { b } else { a };
                if !self.state.broken[index] && self.state.supported[neighbor] && !reached[neighbor]
                {
                    reached[neighbor] = true;
                    frontier.push(neighbor);
                }
            }
        }
    }

    fn summarize(&self, members: &[usize], loads: Option<&ImpactLoads>) -> DetachedIsland {
        let mut pieces = Vec::with_capacity(members.len());
        let mut mass = 0_i128;
        let mut weighted_center = [0_i128; 3];
        for &index in members {
            let piece = self.definition.pieces[index];
            pieces.push(piece.id);
            mass += piece.mass.wide();
            // The validated mass sum bounds every weighted coordinate sum by 2^126.
            for (sum, coordinate) in weighted_center.iter_mut().zip(piece.center.wide()) {
                *sum += piece.mass.wide() * coordinate;
            }
        }
        let [x, y, z] = weighted_center.map(|sum| Fixed::clamp_bits(sum / mass));
        let center_of_mass = Vec3::new(x, y, z);
        let (linear_velocity, angular_kick) = loads.map_or((Vec3::ZERO, Vec3::ZERO), |loads| {
            let load = members
                .iter()
                .map(|&index| loads.peaks[index])
                .sum::<i128>();
            let share = load * SCALE / loads.divisor;
            let [x, y, z] = loads
                .hit
                .impulse
                .wide()
                .map(|axis| Fixed::clamp_bits(axis * share / mass));
            let velocity = Vec3::new(x, y, z);
            let offset = difference(loads.hit.point, center_of_mass);
            (velocity, spin(offset, velocity))
        });
        DetachedIsland {
            pieces,
            total_mass: Fixed::clamp_bits(mass),
            center_of_mass,
            linear_velocity,
            angular_kick,
        }
    }
}

fn difference(a: Vec3, b: Vec3) -> [i128; 3] {
    let a = a.wide();
    let b = b.wide();
    std::array::from_fn(|axis| a[axis] - b[axis])
}

// Callers bound every component's magnitude by 2^63, so three squares fit in u128.
fn squared_length(vector: [i128; 3]) -> u128 {
    vector.into_iter().map(|axis| (axis * axis) as u128).sum()
}

fn radial_weight(center: Vec3, hit: Impact) -> i128 {
    let offset = difference(center, hit.point);
    let radius = hit.radius.wide();
    if offset.iter().any(|axis| axis.abs() > radius) {
        return 0;
    }
    let squared = squared_length(offset);
    if squared == 0 {
        return SCALE;
    }
    if squared > (radius * radius) as u128 {
        return 0;
    }
    SCALE - hit.falloff.wide() * squared.isqrt() as i128 / radius
}

fn spin(offset: [i128; 3], velocity: Vec3) -> Vec3 {
    let [x, y, z] = offset;
    let [vx, vy, vz] = velocity.wide();
    let component =
        |positive: i128, negative| Fixed::clamp_bits(positive.saturating_sub(negative) / SCALE);
    Vec3::new(
        component(y * vz, z * vy),
        component(z * vx, x * vz),
        component(x * vy, y * vx),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Bond, Piece};

    #[test]
    fn active_propagation_matches_dense_passes_for_small_graphs() {
        for count in 2_u32..=18 {
            let mut seed = count;
            let mut next = |limit: u32| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 8) % limit
            };
            let pieces: Vec<_> = (0..count)
                .map(|id| Piece {
                    id: PieceId(id),
                    mass: Fixed::ONE,
                    center: Vec3::ZERO,
                    anchored: true,
                    integrity: Fixed::from_bits(i64::from(next(5)) << 30),
                })
                .collect();
            let mut bonds = Vec::new();
            for a in 0..count {
                for b in a + 1..count {
                    if b == a + 1 || next(3) == 0 {
                        bonds.push(Bond {
                            id: BondId(bonds.len() as u32),
                            a: PieceId(a),
                            b: PieceId(b),
                            strength: Fixed::from_bits(i64::from(next(12)) << 30),
                            area: Fixed::ONE,
                        });
                    }
                }
            }
            let mut graph = SupportGraph::build(&pieces, &bonds).unwrap();
            for loaded in 0..=count {
                for broken in &mut graph.state.broken {
                    *broken = next(5) == 0;
                }
                for supported in &mut graph.state.supported {
                    *supported = next(5) != 0;
                }
                let loads: Vec<_> = graph
                    .state
                    .supported
                    .iter()
                    .enumerate()
                    .map(|(i, supported)| {
                        if *supported && (i as u32) < loaded {
                            i128::from(next(25)) * SCALE / 4 + i128::from(next(3))
                        } else {
                            0
                        }
                    })
                    .collect();
                let expected = dense_passes(&graph, loads.clone());
                assert_eq!(
                    graph.propagate(loads),
                    expected,
                    "pieces {count}, loads {loaded}"
                );
            }
        }
    }

    fn dense_passes(graph: &SupportGraph, mut current: Vec<i128>) -> (Vec<i128>, Vec<usize>) {
        let mut peaks = current.clone();
        let mut failed = vec![false; graph.definition.edges.len()];
        for _ in 0..MAX_STRESS_HOPS {
            let mut next = vec![0; current.len()];
            for (index, edge) in graph.definition.edges.iter().enumerate() {
                let [a, b] = edge.ends;
                if graph.state.broken[index]
                    || !graph.state.supported[a]
                    || !graph.state.supported[b]
                {
                    continue;
                }
                failed[index] |= current[a].max(current[b]) * SCALE
                    > edge.bond.strength.wide() * edge.bond.area.wide();
                for (from, to) in [(a, b), (b, a)] {
                    let integrity = graph.definition.pieces[from].integrity.wide();
                    next[to] = next[to].max(current[from] * integrity / (2 * SCALE));
                }
            }
            for (peak, &load) in peaks.iter_mut().zip(&next) {
                *peak = (*peak).max(load);
            }
            current = next;
        }
        let failed = failed
            .into_iter()
            .enumerate()
            .filter_map(|(i, failed)| failed.then_some(i));
        (peaks, failed.collect())
    }

    #[test]
    fn radial_boundary_uses_squared_distance_before_rounding() {
        let raw = |x, y| Vec3::new(Fixed::from_bits(x), Fixed::from_bits(y), Fixed::ZERO);
        let mut hit = Impact {
            point: Vec3::ZERO,
            impulse: Vec3::ZERO,
            radius: Fixed::from_bits(5),
            falloff: Fixed::ZERO,
        };
        assert_eq!(radial_weight(raw(4, 3), hit), SCALE);
        assert_eq!(radial_weight(raw(5, 1), hit), 0);
        hit.falloff = Fixed::ONE;
        assert_eq!(radial_weight(raw(4, 3), hit), 0);
        assert_eq!(radial_weight(raw(4, -1), hit), SCALE - 4 * SCALE / 5);
    }
}
