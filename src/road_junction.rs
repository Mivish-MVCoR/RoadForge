use macroquad::prelude::Vec2;
use std::f32::consts::{PI, TAU};

use crate::road_geometry::{sample_turn_arc, TurnArc};
use crate::roads::{LaneConfig, LaneDirection};

pub const JUNCTION_CORNER_RADIUS: f32 = 40.0;
pub const JUNCTION_INSET: f32 = 5.0;
pub const DRIVE_ON_RIGHT: bool = true;
pub const STOP_LINE_GAP: f32 = 3.0;
pub const STOP_LINE_WIDTH: f32 = 5.0;
pub const DEFAULT_CUT: f32 = 40.0;
const MIN_FILLET_GAP_DEGREES: f32 = 10.0;
const MAX_FILLET_GAP_DEGREES: f32 = 170.0;
const MIN_FILLET_RADIUS: f32 = 8.0;

#[derive(Clone, Copy, Debug)]
pub struct JunctionArm {
    pub dir: Vec2,
    pub pos: f32,
    pub neg: f32,
    pub max_cut: f32,
    pub stop_line_offsets: Option<(f32, f32)>,
    pub source: Option<JunctionArmSource>,
}

#[derive(Clone, Copy, Debug)]
pub struct JunctionArmSource {
    pub road_index: usize,
    pub distance_along: f32,
    pub total_length: f32,
    pub follows_segment: bool,
}

impl JunctionArm {
    fn normal(&self) -> Vec2 {
        Vec2::new(-self.dir.y, self.dir.x)
    }

    fn angle(&self) -> f32 {
        self.dir.y.atan2(self.dir.x)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct JunctionCorner {
    pub arc: TurnArc,
    pub cut_a: f32,
    pub cut_b: f32,
}

pub struct Junction {
    pub arms: Vec<JunctionArm>,
    pub corners: Vec<Option<JunctionCorner>>,
}

pub fn inbound_lane_offsets(
    active_lane_edges: &[(LaneConfig, f32, f32)],
    follows_segment: bool,
) -> Option<(f32, f32)> {
    let incoming_direction = if follows_segment {
        LaneDirection::Backward
    } else {
        LaneDirection::Forward
    };
    let branch_lanes = if follows_segment {
        active_lane_edges
            .iter()
            .map(|(lane, from, to)| (*lane, *from, *to))
            .collect::<Vec<_>>()
    } else {
        active_lane_edges
            .iter()
            .rev()
            .map(|(lane, from, to)| (*lane, -*to, -*from))
            .collect::<Vec<_>>()
    };
    let first = branch_lanes.first()?;
    if first.0.direction != incoming_direction {
        return None;
    }

    let mut to = first.2;
    for (lane, _, edge_to) in branch_lanes.iter().skip(1) {
        if lane.direction != incoming_direction {
            break;
        }
        to = *edge_to;
    }
    let from = first.1;
    if !from.is_finite() || !to.is_finite() || to <= from {
        return None;
    }

    if DRIVE_ON_RIGHT {
        Some((-to, -from))
    } else {
        Some((from, to))
    }
}

fn cross2(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

fn fillet(
    a: &JunctionArm,
    b: &JunctionArm,
    gap: f32,
    requested_radius: f32,
) -> Option<JunctionCorner> {
    if gap < MIN_FILLET_GAP_DEGREES.to_radians()
        || gap > MAX_FILLET_GAP_DEGREES.to_radians()
        || !requested_radius.is_finite()
        || requested_radius <= 0.0
    {
        return None;
    }

    let (d_a, d_b) = (a.dir, b.dir);
    let (n_a, n_b) = (a.normal(), b.normal());
    let denominator = cross2(d_a, d_b);
    if denominator.abs() < 1e-4 {
        return None;
    }

    let rhs = n_b * b.neg - n_a * a.pos;
    let t_a = cross2(rhs, d_b) / denominator;
    let t_b = cross2(rhs, d_a) / denominator;
    let tan_half = (gap * 0.5).tan();
    if !tan_half.is_finite() || tan_half <= f32::EPSILON {
        return None;
    }

    let room = (a.max_cut - t_a).min(b.max_cut - t_b);
    let radius = requested_radius.min(room * tan_half);
    if !radius.is_finite() || radius < MIN_FILLET_RADIUS {
        return None;
    }

    let cut_a = t_a + radius / tan_half;
    let cut_b = t_b + radius / tan_half;
    let tangent_a = d_a * cut_a + n_a * a.pos;
    let tangent_b = d_b * cut_b + n_b * b.neg;
    let center = tangent_a + n_a * radius;

    let from = tangent_a - center;
    let to = tangent_b - center;
    let start_angle = from.y.atan2(from.x);
    let mut sweep = to.y.atan2(to.x) - start_angle;
    while sweep > PI {
        sweep -= TAU;
    }
    while sweep <= -PI {
        sweep += TAU;
    }

    Some(JunctionCorner {
        arc: TurnArc {
            center,
            radius,
            start_angle,
            sweep,
        },
        cut_a,
        cut_b,
    })
}

pub fn build_junction(mut arms: Vec<JunctionArm>, radius: f32) -> Option<Junction> {
    arms.retain_mut(|arm| {
        let length_squared = arm.dir.length_squared();
        if !length_squared.is_finite()
            || length_squared <= f32::EPSILON
            || !arm.pos.is_finite()
            || !arm.neg.is_finite()
            || !arm.max_cut.is_finite()
            || arm.max_cut <= 0.0
        {
            return false;
        }
        arm.dir /= length_squared.sqrt();
        true
    });
    if arms.len() < 2 {
        return None;
    }

    arms.sort_by(|a, b| {
        a.angle()
            .partial_cmp(&b.angle())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let count = arms.len();
    let mut corners = Vec::with_capacity(count);
    for i in 0..count {
        let j = (i + 1) % count;
        let mut gap = arms[j].angle() - arms[i].angle();
        if gap <= 0.0 {
            gap += TAU;
        }
        corners.push(fillet(&arms[i], &arms[j], gap, radius));
    }
    Some(Junction { arms, corners })
}

impl Junction {
    pub fn stop_line_distance(&self, arm_index: usize) -> f32 {
        if arm_index >= self.arms.len() || self.corners.len() != self.arms.len() {
            return DEFAULT_CUT + STOP_LINE_GAP;
        }
        let count = self.arms.len();
        let next_cut = self.corners[arm_index].map(|corner| corner.cut_a);
        let prev_cut = self.corners[(arm_index + count - 1) % count]
            .map(|corner| corner.cut_b);
        next_cut
            .into_iter()
            .chain(prev_cut)
            .reduce(f32::max)
            .unwrap_or(DEFAULT_CUT)
            + STOP_LINE_GAP
    }

    pub fn hub_polygon(&self, outset: f32, inset: f32) -> Vec<Vec2> {
        let count = self.arms.len();
        let mut ring = Vec::new();
        for i in 0..count {
            let arm = &self.arms[i];
            let normal = arm.normal();
            let next_corner = self.corners[i];
            let prev_corner = self.corners[(i + count - 1) % count];
            let fallback = DEFAULT_CUT.min(arm.max_cut);

            let neg_cut = prev_corner
                .map(|corner| corner.cut_b)
                .or(next_corner.map(|corner| corner.cut_a))
                .unwrap_or(fallback);
            let pos_cut = next_corner
                .map(|corner| corner.cut_a)
                .or(prev_corner.map(|corner| corner.cut_b))
                .unwrap_or(fallback);
            let neg_offset = if prev_corner.is_some() {
                arm.neg - outset
            } else {
                arm.neg + inset
            };
            let pos_offset = if next_corner.is_some() {
                arm.pos + outset
            } else {
                arm.pos - inset
            };

            ring.push(arm.dir * neg_cut + normal * neg_offset);
            ring.push(arm.dir * pos_cut + normal * pos_offset);

            if let Some(corner) = next_corner {
                let arc = TurnArc {
                    radius: (corner.arc.radius - outset).max(0.5),
                    ..corner.arc
                };
                ring.extend(sample_turn_arc(arc, 4.0));
            }
        }
        ring
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road_geometry::lane_edges_with_active_lanes_at_length;
    use crate::roads::RoadProfile;
    use std::f32::consts::FRAC_PI_2;

    fn arm(dir: Vec2, half_width: f32, max_cut: f32) -> JunctionArm {
        JunctionArm {
            dir,
            pos: half_width,
            neg: -half_width,
            max_cut,
            stop_line_offsets: None,
            source: None,
        }
    }

    fn t_junction(max_cut: f32) -> Vec<JunctionArm> {
        vec![
            arm(Vec2::new(1.0, 0.0), 40.0, max_cut),
            arm(Vec2::new(0.0, 1.0), 40.0, max_cut),
            arm(Vec2::new(-1.0, 0.0), 40.0, max_cut),
        ]
    }

    fn active_edges(lanes: Vec<LaneConfig>) -> Vec<(LaneConfig, f32, f32)> {
        let profile = RoadProfile {
            width: lanes.iter().map(|lane| lane.width).sum(),
            lanes,
        };
        lane_edges_with_active_lanes_at_length(&profile, 0.5, 100.0)
    }

    fn arm_with_stop_line(
        dir: Vec2,
        offsets: Option<(f32, f32)>,
        max_cut: f32,
    ) -> JunctionArm {
        JunctionArm {
            dir,
            pos: 68.0,
            neg: -68.0,
            max_cut,
            stop_line_offsets: offsets,
            source: None,
        }
    }

    #[test]
    fn t_junction_rounds_two_corners_and_keeps_through_side_straight() {
        let junction = build_junction(t_junction(500.0), 30.0).unwrap();
        let corner = junction.corners[0].expect("east-north corner");
        assert!(corner.arc.center.distance(Vec2::new(70.0, 70.0)) < 0.01);
        assert!((corner.arc.radius - 30.0).abs() < 0.01);
        assert!((corner.arc.sweep.abs() - FRAC_PI_2).abs() < 0.01);
        assert!(junction.corners[1].is_some());
        assert!(junction.corners[2].is_none());
    }

    #[test]
    fn fillet_arc_touches_both_edge_lines() {
        let junction = build_junction(t_junction(500.0), 30.0).unwrap();
        let arc = junction.corners[0].unwrap().arc;
        assert!(arc.point(0.0).distance(Vec2::new(70.0, 40.0)) < 0.01);
        assert!(arc.point(1.0).distance(Vec2::new(40.0, 70.0)) < 0.01);
    }

    #[test]
    fn radius_is_limited_by_short_arm() {
        let junction = build_junction(t_junction(60.0), 30.0).unwrap();
        let corner = junction.corners[0].unwrap();
        assert!((corner.arc.radius - 20.0).abs() < 0.01);
    }

    #[test]
    fn collinear_arms_have_no_corners() {
        let arms = vec![
            arm(Vec2::new(1.0, 0.0), 40.0, 500.0),
            arm(Vec2::new(-1.0, 0.0), 40.0, 500.0),
        ];
        let junction = build_junction(arms, 30.0).unwrap();
        assert!(junction.corners.iter().all(Option::is_none));
    }

    #[test]
    fn cross_junction_has_four_corners_and_finite_polygon() {
        let arms = vec![
            arm(Vec2::new(1.0, 0.0), 40.0, 500.0),
            arm(Vec2::new(0.0, 1.0), 40.0, 500.0),
            arm(Vec2::new(-1.0, 0.0), 40.0, 500.0),
            arm(Vec2::new(0.0, -1.0), 40.0, 500.0),
        ];
        let junction = build_junction(arms, 30.0).unwrap();
        assert_eq!(junction.corners.iter().flatten().count(), 4);
        let ring = junction.hub_polygon(6.0, JUNCTION_INSET);
        assert!(ring.len() > 8);
        assert!(ring.iter().all(|point| point.x.is_finite() && point.y.is_finite()));
    }

    #[test]
    fn t_junction_stop_lines_cover_only_inbound_right_hand_lanes() {
        let two_way = active_edges(vec![
            LaneConfig::normal(34.0, LaneDirection::Backward),
            LaneConfig::normal(34.0, LaneDirection::Forward),
        ]);
        let one_way_outbound =
            active_edges(vec![LaneConfig::normal(34.0, LaneDirection::Forward)]);

        let east_inbound = inbound_lane_offsets(&two_way, true);
        let west_inbound = inbound_lane_offsets(&two_way, false);
        let north_outbound = inbound_lane_offsets(&one_way_outbound, true);
        assert_eq!(east_inbound, Some((0.0, 34.0)));
        assert_eq!(west_inbound, Some((0.0, 34.0)));
        assert_eq!(north_outbound, None);

        let junction = build_junction(
            vec![
                arm_with_stop_line(Vec2::new(1.0, 0.0), east_inbound, 500.0),
                arm_with_stop_line(Vec2::new(0.0, 1.0), north_outbound, 500.0),
                arm_with_stop_line(Vec2::new(-1.0, 0.0), west_inbound, 500.0),
            ],
            30.0,
        )
        .unwrap();
        assert_eq!(
            junction
                .arms
                .iter()
                .filter(|arm| arm.stop_line_offsets.is_some())
                .count(),
            2
        );
        for arm in junction.arms.iter().filter(|arm| arm.stop_line_offsets.is_some()) {
            let (from, to) = arm.stop_line_offsets.unwrap();
            assert!(0.0 <= from && from < to);
        }
    }

    #[test]
    fn cross_junction_2_plus_2_stop_lines_each_cover_two_inbound_lanes() {
        let lanes = active_edges(vec![
            LaneConfig::normal(34.0, LaneDirection::Backward),
            LaneConfig::normal(34.0, LaneDirection::Backward),
            LaneConfig::normal(34.0, LaneDirection::Forward),
            LaneConfig::normal(34.0, LaneDirection::Forward),
        ]);
        let directions = [
            (Vec2::new(1.0, 0.0), true),
            (Vec2::new(0.0, 1.0), true),
            (Vec2::new(-1.0, 0.0), false),
            (Vec2::new(0.0, -1.0), false),
        ];
        let arms = directions
            .iter()
            .map(|(dir, follows_segment)| {
                arm_with_stop_line(
                    *dir,
                    inbound_lane_offsets(&lanes, *follows_segment),
                    500.0,
                )
            })
            .collect();
        let junction = build_junction(arms, 30.0).unwrap();

        assert_eq!(
            junction
                .arms
                .iter()
                .filter(|arm| arm.stop_line_offsets.is_some())
                .count(),
            4
        );
        for arm in &junction.arms {
            let (from, to) = arm.stop_line_offsets.unwrap();
            assert!(from == 0.0 && to > 0.0);
            assert!((to - from - 68.0).abs() < 0.001);
        }
    }

    #[test]
    fn stop_lines_and_offsets_are_finite_and_keep_consistent_distance() {
        let mut arms = t_junction(500.0);
        for arm in &mut arms {
            arm.stop_line_offsets = Some((0.0, 34.0));
        }
        let junction = build_junction(arms, 30.0).unwrap();
        let east_index = junction
            .arms
            .iter()
            .position(|arm| arm.dir.dot(Vec2::new(1.0, 0.0)) > 0.99)
            .unwrap();
        let east_corner_cut = junction.corners[east_index].unwrap().cut_a;
        assert!(
            (junction.stop_line_distance(east_index) - east_corner_cut - STOP_LINE_GAP).abs()
                < 0.001
        );
        for arm in &junction.arms {
            let (from, to) = arm.stop_line_offsets.unwrap();
            assert!(from.is_finite() && to.is_finite());
        }
        assert!(junction
            .arms
            .iter()
            .enumerate()
            .all(|(index, _)| junction.stop_line_distance(index).is_finite()));
    }
}
