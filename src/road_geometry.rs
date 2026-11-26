use macroquad::prelude::Vec2;

use crate::roads::{LaneConfig, LaneDirection, RoadKind, RoadProfile, RoadSegment};

#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(dead_code)]
pub enum MarkingType {
    None,
    WhiteDashed,
    WhiteSolid,
    YellowSolid,
}

#[allow(dead_code)]
pub const ROAD_EDGE_WIDTH: f32 = 6.0;

pub fn lane_width_at(lane: &LaneConfig, s: f32, segment_length: f32) -> f32 {
    if !lane.width.is_finite()
        || lane.width <= 0.0
        || !lane.start.is_finite()
        || !lane.end.is_finite()
        || !lane.taper_length.is_finite()
        || lane.end <= lane.start
        || s.is_nan()
    {
        return 0.0;
    }

    let s = s.clamp(0.0, 1.0);
    if lane.start <= f32::EPSILON && lane.end >= 1.0 - f32::EPSILON {
        return lane.width;
    }
    if s + f32::EPSILON < lane.start || s > lane.end + f32::EPSILON {
        return 0.0;
    }

    let segment_length = segment_length.max(0.0);
    let taper_fraction = if segment_length > f32::EPSILON {
        (lane.taper_length / segment_length).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let start_factor = if taper_fraction <= f32::EPSILON {
        if s >= lane.start { 1.0 } else { 0.0 }
    } else {
        smoothstep(lane.start, lane.start + taper_fraction, s)
    };
    let end_factor = if taper_fraction <= f32::EPSILON {
        if s <= lane.end { 1.0 } else { 0.0 }
    } else {
        1.0 - smoothstep(lane.end - taper_fraction, lane.end, s)
    };

    (lane.width * start_factor * end_factor).clamp(0.0, lane.width)
}

pub fn smoothstep(from: f32, to: f32, value: f32) -> f32 {
    if from >= to {
        return if value >= to { 1.0 } else { 0.0 };
    }
    let t = ((value - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[allow(dead_code)]
pub fn road_width(profile: &RoadProfile) -> f32 {
    road_width_at(profile, 0.0)
}

#[allow(dead_code)]
pub fn road_width_at(profile: &RoadProfile, s: f32) -> f32 {
    road_width_at_length(profile, s, 0.0)
}

pub fn road_width_at_length(profile: &RoadProfile, s: f32, segment_length: f32) -> f32 {
    profile
        .lanes
        .iter()
        .map(|lane| lane_width_at(lane, s, segment_length))
        .sum::<f32>()
        + 2.0 * ROAD_EDGE_WIDTH
}

#[allow(dead_code)]
pub fn road_width_at_length_legacy(profile: &RoadProfile, s: f32, segment_length: f32) -> f32 {
    profile
        .lanes
        .iter()
        .filter(|lane| lane.width.is_finite() && lane.width > 0.0)
        .map(|lane| lane_width_at(lane, s, segment_length))
        .sum::<f32>()
        + 2.0 * ROAD_EDGE_WIDTH
}

#[allow(dead_code)]
pub fn lane_edge_offsets(profile: &RoadProfile) -> Vec<f32> {
    lane_edge_offsets_at(profile, 0.5)
}

/// Коефіцієнт t зарезервований для майбутнього плавного переходу набору смуг.
/// Зараз t навмисно ігнорується.
#[allow(dead_code)]
pub fn lane_edge_offsets_at(profile: &RoadProfile, _transition_t: f32) -> Vec<f32> {
    lane_edge_offsets_at_length(profile, _transition_t, 0.0)
}

pub fn lane_edge_offsets_at_length(
    profile: &RoadProfile,
    s: f32,
    segment_length: f32,
) -> Vec<f32> {
    if profile.lanes.is_empty() {
        return Vec::new();
    }
    if profile.lanes.iter().any(|lane| {
        !lane.width.is_finite() || lane.width <= 0.0
    }) {
        return vec![0.0; profile.lanes.len() + 1];
    }

    let active_lanes: Vec<LaneConfig> = profile
        .lanes
        .iter()
        .filter_map(|lane| {
            let active_width = lane_width_at(lane, s, segment_length);
            if active_width > f32::EPSILON {
                Some(LaneConfig {
                    width: active_width,
                    ..*lane
                })
            } else {
                None
            }
        })
        .collect();
    if active_lanes.is_empty() {
        return Vec::new();
    }

    let lane_width = active_lanes.iter().map(|lane| lane.width).sum::<f32>();
    if lane_width <= f32::EPSILON {
        return vec![0.0; active_lanes.len() + 1];
    }

    let axis_offset = lane_axis_offset_profile(&active_lanes);
    let road_left = -lane_width * 0.5;
    let mut edges = Vec::with_capacity(active_lanes.len() + 1);
    let mut travelled = 0.0;

    edges.push(road_left - axis_offset);
    for lane in &active_lanes {
        travelled += lane.width;
        edges.push(road_left + travelled - axis_offset);
    }
    edges
}

#[allow(dead_code)]
pub fn lane_offsets(profile: &RoadProfile) -> Vec<f32> {
    lane_offsets_at(profile, 0.5)
}

/// Коефіцієнт t зарезервований для майбутнього плавного переходу набору смуг.
/// Зараз t навмисно ігнорується.
#[allow(dead_code)]
pub fn lane_offsets_at(profile: &RoadProfile, transition_t: f32) -> Vec<f32> {
    let edges = lane_edge_offsets_at(profile, transition_t);
    edges
        .windows(2)
        .map(|edge| (edge[0] + edge[1]) * 0.5)
        .collect()
}

#[allow(dead_code)]
pub fn lane_offsets_at_length(profile: &RoadProfile, s: f32, segment_length: f32) -> Vec<f32> {
    let edges = lane_edge_offsets_at_length(profile, s, segment_length);
    edges
        .windows(2)
        .map(|edge| (edge[0] + edge[1]) * 0.5)
        .collect()
}

/// Визначає відхилення осі від геометричного центру смуг у списку.
/// Для односторонньої дороги вісь = лівий край смуг.
#[allow(dead_code)]
fn lane_axis_offset(profile: &RoadProfile) -> f32 {
    let lane_width = profile.lanes.iter().map(|lane| lane.width).sum::<f32>();
    let all_forward = profile
        .lanes
        .iter()
        .all(|lane| lane.direction == LaneDirection::Forward);
    let all_backward = profile
        .lanes
        .iter()
        .all(|lane| lane.direction == LaneDirection::Backward);

    if all_forward || all_backward {
        return -lane_width * 0.5;
    }

    let mut before_axis = 0.0;
    let mut previous: Option<LaneDirection> = None;
    for lane in &profile.lanes {
        if previous.is_some() && previous != Some(lane.direction) {
            break;
        }
        before_axis += lane.width;
        previous = Some(lane.direction);
    }
    before_axis - lane_width * 0.5
}

fn lane_axis_offset_profile(lanes: &[LaneConfig]) -> f32 {
    let lane_width = lanes.iter().map(|lane| lane.width).sum::<f32>();
    let all_forward = lanes
        .iter()
        .all(|lane| lane.direction == LaneDirection::Forward);
    let all_backward = lanes
        .iter()
        .all(|lane| lane.direction == LaneDirection::Backward);

    if all_forward || all_backward {
        return -lane_width * 0.5;
    }

    let mut before_axis = 0.0;
    let mut previous: Option<LaneDirection> = None;
    for lane in lanes {
        if previous.is_some() && previous != Some(lane.direction) {
            break;
        }
        before_axis += lane.width;
        previous = Some(lane.direction);
    }
    before_axis - lane_width * 0.5
}

#[allow(dead_code)]
pub fn lane_marking_type(left: &LaneConfig, right: &LaneConfig) -> MarkingType {
    if left.direction == right.direction {
        MarkingType::WhiteDashed
    } else {
        MarkingType::YellowSolid
    }
}

#[allow(dead_code)]
pub fn edge_lane_marking_type() -> MarkingType {
    MarkingType::WhiteSolid
}

#[allow(dead_code)]
pub fn max_safe_offset(curve_min_radius: f32, offset: f32) -> bool {
    if !curve_min_radius.is_finite() {
        return true;
    }
    curve_min_radius > 0.0 && offset.abs() < curve_min_radius
}

pub fn cubic_point(segment: &RoadSegment, t: f32) -> Vec2 {
    let t = t.clamp(0.0, 1.0);
    if segment.kind == RoadKind::Straight {
        return segment.start.lerp(segment.end, t);
    }

    let inv = 1.0 - t;
    inv * inv * inv * segment.start
        + 3.0 * inv * inv * t * segment.control_start
        + 3.0 * inv * t * t * segment.control_end
        + t * t * t * segment.end
}

pub fn cubic_tangent(segment: &RoadSegment, t: f32) -> Vec2 {
    let t = t.clamp(0.0, 1.0);
    if segment.kind == RoadKind::Straight {
        let delta = segment.end - segment.start;
        let length = delta.length();
        return if length > 0.1 {
            delta / length
        } else {
            Vec2::new(1.0, 0.0)
        };
    }

    let inv = 1.0 - t;
    let derivative =
        3.0 * inv * inv * (segment.control_start - segment.start)
            + 6.0 * inv * t * (segment.control_end - segment.control_start)
            + 3.0 * t * t * (segment.end - segment.control_end);
    let length = derivative.length();
    if length > 0.1 {
        derivative / length
    } else {
        Vec2::new(1.0, 0.0)
    }
}

#[allow(dead_code)]
pub fn cubic_first_derivative(segment: &RoadSegment, t: f32) -> Vec2 {
    let t = t.clamp(0.0, 1.0);
    if segment.kind == RoadKind::Straight {
        return segment.end - segment.start;
    }

    let inv = 1.0 - t;
    3.0 * inv * inv * (segment.control_start - segment.start)
        + 6.0 * inv * t * (segment.control_end - segment.control_start)
        + 3.0 * t * t * (segment.end - segment.control_end)
}

#[allow(dead_code)]
pub fn cubic_second_derivative(segment: &RoadSegment, t: f32) -> Vec2 {
    let t = t.clamp(0.0, 1.0);
    if segment.kind == RoadKind::Straight {
        return Vec2::new(0.0, 0.0);
    }

    let inv = 1.0 - t;
    6.0 * inv
        * (segment.control_end - 2.0 * segment.control_start + segment.start)
        + 6.0 * t
            * (segment.end - 2.0 * segment.control_end + segment.control_start)
}

#[allow(dead_code)]
pub fn cubic_curvature(segment: &RoadSegment, t: f32) -> f32 {
    if segment.kind == RoadKind::Straight {
        return 0.0;
    }

    let first = cubic_first_derivative(segment, t);
    let second = cubic_second_derivative(segment, t);
    let speed_squared = first.length_squared();
    if speed_squared <= f32::EPSILON {
        return 0.0;
    }

    let cross = first.x * second.y - first.y * second.x;
    cross.abs() / speed_squared.powf(1.5)
}

#[allow(dead_code)]
pub fn cubic_radius(segment: &RoadSegment, t: f32) -> f32 {
    let curvature = cubic_curvature(segment, t);
    if curvature <= f32::EPSILON {
        f32::INFINITY
    } else {
        1.0 / curvature
    }
}

#[allow(dead_code)]
pub fn minimum_cubic_radius(segment: &RoadSegment, samples: usize) -> f32 {
    if segment.kind == RoadKind::Straight {
        return f32::INFINITY;
    }

    let mut minimum_radius = f32::INFINITY;
    for step in 0..=samples.max(2) {
        let t = step as f32 / samples.max(2) as f32;
        minimum_radius = minimum_radius.min(cubic_radius(segment, t));
    }
    minimum_radius
}

#[allow(dead_code)]
pub fn junction_tangent_distance(radius: f32, turn_angle: f32) -> f32 {
    if radius <= 0.0 || turn_angle <= 0.0 {
        return 0.0;
    }
    radius * (turn_angle * 0.5).tan()
}

#[allow(dead_code)]
pub fn limited_junction_radius(turn_angle: f32, shorter_segment_length: f32) -> f32 {
    if turn_angle <= 0.0 || shorter_segment_length <= 0.0 {
        return f32::INFINITY;
    }

    let tangent = (turn_angle * 0.5).tan();
    if tangent <= f32::EPSILON {
        f32::INFINITY
    } else {
        shorter_segment_length / (2.0 * tangent)
    }
}

#[allow(dead_code)]
pub fn safe_turn_speed_mps(radius_m: f32, elevation: f32, friction: f32) -> f32 {
    if radius_m <= 0.0 {
        return 0.0;
    }
    (9.81 * radius_m * (elevation + friction).max(0.0)).sqrt()
}

#[allow(dead_code)]
pub fn allowed_turn_radius_m(
    speed_mps: f32,
    half_width_m: f32,
    elevation: f32,
    friction: f32,
) -> f32 {
    if speed_mps <= 0.0 {
        return half_width_m.max(0.0) * 1.2;
    }

    let grip = (elevation + friction).max(0.0);
    let by_speed = if grip <= f32::EPSILON {
        f32::INFINITY
    } else {
        speed_mps * speed_mps / (9.81 * grip)
    };
    by_speed.max(half_width_m.max(0.0) * 1.2)
}

pub fn road_normal(segment: &RoadSegment, t: f32) -> Vec2 {
    let tangent = cubic_tangent(segment, t);
    Vec2::new(-tangent.y, tangent.x)
}

#[allow(dead_code)]
pub fn sample_cubic(segment: &RoadSegment, step: f32) -> Vec<Vec2> {
    if step <= f32::EPSILON {
        return vec![segment.start];
    }
    if segment.start.distance(segment.end) <= f32::EPSILON {
        return vec![segment.start];
    }

    let mut points = vec![segment.start];
    let mut distance = 0.0;
    let mut previous = segment.start;
    let mut t = 0.001;

    while t < 1.0 {
        let point = cubic_point(segment, t);
        distance += previous.distance(point);
        if distance >= step {
            points.push(point);
            distance = 0.0;
            previous = point;
        } else {
            previous = point;
        }
        t += 0.001;
    }

    if points.last().copied().unwrap_or(segment.start).distance(segment.end) > step * 0.5 {
        points.push(segment.end);
    }
    points
}

#[allow(dead_code)]
pub fn road_edges(
    segment: &RoadSegment,
    step: f32,
    start_width: f32,
    end_width: f32,
) -> (Vec<Vec2>, Vec<Vec2>) {
    let points = sample_cubic(segment, step);
    let mut left = Vec::with_capacity(points.len());
    let mut right = Vec::with_capacity(points.len());

    for (index, point) in points.iter().enumerate() {
        let fraction = if points.len() <= 1 {
            0.0
        } else {
            index as f32 / (points.len() - 1) as f32
        };
        let width = start_width + (end_width - start_width) * fraction;

        let normal = if points.len() <= 1 {
            Vec2::new(0.0, 1.0)
        } else {
            let t = fraction;
            road_normal(segment, t)
        };
        left.push(*point + normal * width * 0.5);
        right.push(*point - normal * width * 0.5);
    }

    (left, right)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::roads::LaneConfig;
    use crate::roads::LaneDirection::{Backward, Forward};

    #[test]
    fn straight_segment_has_stable_normal() {
        let segment = RoadSegment::straight(Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0));
        assert_eq!(cubic_tangent(&segment, 0.5), Vec2::new(1.0, 0.0));
        assert_eq!(road_normal(&segment, 0.5), Vec2::new(0.0, 1.0));
    }

    #[test]
    fn s_curve_keeps_endpoints() {
        let segment = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(40.0, 100.0),
            Vec2::new(60.0, 0.0),
        );
        assert_eq!(cubic_point(&segment, 0.0), segment.start);
        assert_eq!(cubic_point(&segment, 1.0), segment.end);
    }

    #[test]
    fn sharp_turn_has_real_tangent() {
        let segment = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(100.0, 0.0),
            Vec2::new(100.0, 100.0),
        );
        let tangent = cubic_tangent(&segment, 0.5);
        assert!(tangent.length() > 0.99);
    }

    #[test]
    fn straight_segment_has_zero_curvature_and_infinite_radius() {
        let segment = RoadSegment::straight(Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0));
        assert_eq!(cubic_curvature(&segment, 0.5), 0.0);
        assert!(cubic_radius(&segment, 0.5).is_infinite());
        assert!(minimum_cubic_radius(&segment, 64).is_infinite());
    }

    #[test]
    fn tighter_curve_has_smaller_minimum_radius() {
        let tight = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(100.0, 0.0),
            Vec2::new(100.0, 100.0),
        );
        let broad = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(40.0, 0.0),
            Vec2::new(100.0, 60.0),
        );

        assert!(
            minimum_cubic_radius(&tight, 64)
                < minimum_cubic_radius(&broad, 64)
        );
    }

    #[test]
    fn curved_segment_radius_is_inverse_of_curvature() {
        let segment = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(70.0, 0.0),
            Vec2::new(100.0, 30.0),
        );
        for step in 0..=32 {
            let t = step as f32 / 32.0;
            let curvature = cubic_curvature(&segment, t);
            if curvature > f32::EPSILON {
                assert!((cubic_radius(&segment, t) - 1.0 / curvature).abs() < 0.0001);
            }
        }
    }

    #[test]
    fn junction_tangent_distance_grows_with_radius_and_angle() {
        let small = junction_tangent_distance(20.0, 30.0_f32.to_radians());
        let large = junction_tangent_distance(40.0, 30.0_f32.to_radians());
        assert!(large > small);
        assert!(small > 0.0);
    }

    #[test]
    fn junction_radius_is_limited_by_shorter_segment() {
        let radius =
            limited_junction_radius(90.0_f32.to_radians(), 100.0);
        assert!(radius > 0.0);
        assert!(radius <= 50.0);
    }

    #[test]
    fn safe_turn_speed_increases_with_radius() {
        let slow = safe_turn_speed_mps(20.0, 0.0, 0.3);
        let fast = safe_turn_speed_mps(80.0, 0.0, 0.3);
        assert!(fast > slow);
    }

    #[test]
    fn allowed_turn_radius_grows_with_speed() {
        let slow = allowed_turn_radius_m(10.0, 3.2, 0.0, 0.3);
        let fast = allowed_turn_radius_m(20.0, 3.2, 0.0, 0.3);
        assert!(fast > slow);
        assert!(allowed_turn_radius_m(0.0, 3.2, 0.0, 0.3) >= 3.84);
    }

    #[test]
    fn width_can_change_between_road_edges() {
        let segment = RoadSegment::straight(Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0));
        let (left, right) = road_edges(&segment, 16.0, 128.0, 256.0);
        assert!(left.len() >= 2);
        assert_eq!(left.len(), right.len());
    }

    #[test]
    fn lane_offsets_are_symmetric_and_match_lane_width_sum() {
        let profile = RoadProfile {
            width: 128.0,
            lanes: vec![
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
            ],
        };
        let offsets = lane_offsets(&profile);
        assert_eq!(offsets, vec![-48.0, -16.0, 16.0, 48.0]);
        assert_eq!(
            lane_edge_offsets(&profile),
            vec![-64.0, -32.0, 0.0, 32.0, 64.0]
        );
    }

    #[test]
    fn lane_offsets_accept_variable_lane_widths() {
        let profile = RoadProfile {
            width: 100.0,
            lanes: vec![
                LaneConfig::normal(24.0, LaneDirection::Backward),
                LaneConfig::normal(36.0, LaneDirection::Forward),
                LaneConfig::normal(40.0, LaneDirection::Forward),
            ],
        };
        let offsets = lane_offsets(&profile);
        assert_eq!(offsets, vec![-12.0, 18.0, 56.0]);
        assert_eq!(profile.lanes.iter().map(|lane| lane.width).sum::<f32>(), profile.width);
    }

    #[test]
    fn road_width_matches_lane_count_and_edge_width() {
        for lane_count in [1usize, 2, 3, 4, 6] {
            let lane_width = 32.0;
            let profile = RoadProfile {
                width: lane_count as f32 * lane_width,
                lanes: vec![LaneConfig::normal(lane_width, LaneDirection::Forward); lane_count],
            };
            assert_eq!(
                road_width(&profile),
                lane_count as f32 * lane_width + 2.0 * ROAD_EDGE_WIDTH
            );
        }
    }

    #[test]
    fn lane_edges_and_offsets_support_one_to_four_lanes() {
        let one = RoadProfile {
            width: 32.0,
            lanes: vec![LaneConfig::normal(32.0, LaneDirection::Forward)],
        };
        assert_eq!(lane_edge_offsets(&one), vec![0.0, 32.0]);
        assert_eq!(lane_offsets(&one), vec![16.0]);

        let two = RoadProfile {
            width: 64.0,
            lanes: vec![LaneConfig::normal(32.0, LaneDirection::Forward); 2],
        };
        assert_eq!(lane_edge_offsets(&two), vec![0.0, 32.0, 64.0]);
        assert_eq!(lane_offsets(&two), vec![16.0, 48.0]);

        let three = RoadProfile {
            width: 96.0,
            lanes: vec![
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
            ],
        };
        assert_eq!(lane_edge_offsets(&three), vec![-64.0, -32.0, 0.0, 32.0]);
        assert_eq!(lane_offsets(&three), vec![-48.0, -16.0, 16.0]);

        let four = RoadProfile {
            width: 128.0,
            lanes: vec![
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Backward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
            ],
        };
        assert_eq!(lane_edge_offsets(&four), vec![-64.0, -32.0, 0.0, 32.0, 64.0]);
        assert_eq!(lane_offsets(&four), vec![-48.0, -16.0, 16.0, 48.0]);
    }

    #[test]
    fn empty_profile_has_zero_lane_width_and_no_offsets() {
        let profile = RoadProfile {
            width: 0.0,
            lanes: Vec::new(),
        };
        assert_eq!(road_width(&profile), 2.0 * ROAD_EDGE_WIDTH);
        assert!(lane_edge_offsets(&profile).is_empty());
        assert!(lane_offsets(&profile).is_empty());
    }

    #[test]
    fn adding_and_removing_lane_changes_geometry() {
        let mut profile = RoadProfile {
            width: 64.0,
            lanes: vec![LaneConfig::normal(32.0, LaneDirection::Forward); 2],
        };
        assert_eq!(lane_offsets(&profile), vec![16.0, 48.0]);
        profile.lanes.push(LaneConfig::normal(32.0, LaneDirection::Forward));
        assert_eq!(lane_offsets(&profile), vec![16.0, 48.0, 80.0]);
        profile.lanes.pop();
        assert_eq!(lane_offsets(&profile), vec![16.0, 48.0]);
    }

    #[test]
    fn marking_rule_covers_all_direction_combinations() {
        assert_eq!(
            lane_marking_type(
                &LaneConfig::normal(32.0, LaneDirection::Forward),
                &LaneConfig::normal(32.0, LaneDirection::Forward),
            ),
            MarkingType::WhiteDashed
        );
        assert_eq!(
            lane_marking_type(
                &LaneConfig::normal(32.0, LaneDirection::Backward),
                &LaneConfig::normal(32.0, LaneDirection::Backward),
            ),
            MarkingType::WhiteDashed
        );
        assert_eq!(
            lane_marking_type(
                &LaneConfig::normal(32.0, LaneDirection::Forward),
                &LaneConfig::normal(32.0, LaneDirection::Backward),
            ),
            MarkingType::YellowSolid
        );
        assert_eq!(
            lane_marking_type(
                &LaneConfig::normal(32.0, LaneDirection::Backward),
                &LaneConfig::normal(32.0, LaneDirection::Forward),
            ),
            MarkingType::YellowSolid
        );
        assert_eq!(edge_lane_marking_type(), MarkingType::WhiteSolid);
    }

    #[test]
    fn one_way_markings_never_return_yellow() {
        let lane = LaneConfig::normal(32.0, LaneDirection::Forward);
        assert_ne!(lane_marking_type(&lane, &lane), MarkingType::YellowSolid);
    }

    #[test]
    fn offset_is_safe_only_when_strictly_smaller_than_curve_radius() {
        assert!(max_safe_offset(64.0, 63.9));
        assert!(!max_safe_offset(64.0, 64.0));
        assert!(!max_safe_offset(64.0, 65.0));
        assert!(max_safe_offset(f32::INFINITY, 100.0));
    }

    #[test]
    fn lane_taper_starts_and_ends_with_zero_width() {
        let lane = LaneConfig {
            width: 34.0,
            direction: LaneDirection::Forward,
            kind: crate::roads::LaneKind::Normal,
            start: 0.3,
            end: 0.7,
            taper_length: 20.0,
        };
        assert_eq!(lane_width_at(&lane, 0.25, 100.0), 0.0);
        assert_eq!(lane_width_at(&lane, 0.75, 100.0), 0.0);
        assert_eq!(lane_width_at(&lane, 0.5, 100.0), 34.0);
    }

    #[test]
    fn lane_taper_changes_monotonically_and_has_no_negative_width() {
        let lane = LaneConfig {
            width: 34.0,
            direction: LaneDirection::Forward,
            kind: crate::roads::LaneKind::Normal,
            start: 0.3,
            end: 0.7,
            taper_length: 20.0,
        };
        let mut previous = 0.0;
        for step in 0..=100 {
            let s = step as f32 / 100.0;
            let width = lane_width_at(&lane, s, 100.0);
            assert!((0.0..=34.0).contains(&width));
            assert!(width.is_finite());
            if s <= 0.5 {
                assert!(width >= previous);
                previous = width;
            } else {
                assert!(width <= previous);
                previous = width;
            }
        }
    }

    #[test]
    fn full_range_lane_matches_previous_geometry() {
        let lane = LaneConfig::normal(34.0, LaneDirection::Forward);
        let profile = RoadProfile {
            width: 34.0,
            lanes: vec![lane],
        };
        assert_eq!(lane_width_at(&lane, 0.0, 100.0), 34.0);
        assert_eq!(lane_width_at(&lane, 0.5, 100.0), 34.0);
        assert_eq!(lane_width_at(&lane, 1.0, 100.0), 34.0);
        assert_eq!(lane_edge_offsets_at(&profile, 0.5).len(), 2);
    }

    #[test]
    fn road_width_at_s_equals_active_lane_sum_plus_edges() {
        let profile = RoadProfile {
            width: 68.0,
            lanes: vec![
                LaneConfig {
                    start: 0.3,
                    end: 0.7,
                    taper_length: 20.0,
                    ..LaneConfig::normal(34.0, LaneDirection::Backward)
                },
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };

        for step in 0..=20 {
            let s = step as f32 / 20.0;
            let lane_sum = profile
                .lanes
                .iter()
                .map(|lane| lane_width_at(lane, s, 100.0))
                .sum::<f32>();
            assert_eq!(
                road_width_at_length(&profile, s, 100.0),
                lane_sum + 2.0 * ROAD_EDGE_WIDTH
            );
        }
    }

    #[test]
    fn tapered_lane_offset_stays_within_curve_radius() {
        let lane = LaneConfig {
            start: 0.2,
            end: 0.8,
            taper_length: 20.0,
            ..LaneConfig::normal(34.0, LaneDirection::Forward)
        };
        let profile = RoadProfile {
            width: 34.0,
            lanes: vec![lane],
        };
        for step in 0..=100 {
            let s = step as f32 / 100.0;
            let edges = lane_edge_offsets_at_length(&profile, s, 100.0);
            for offset in edges {
                assert!(max_safe_offset(100.0, offset));
            }
        }
    }

    #[test]
    fn transition_parameter_is_available_but_ignored() {
        let profile = RoadProfile {
            width: 64.0,
            lanes: vec![LaneConfig::normal(32.0, LaneDirection::Forward); 2],
        };
        assert_eq!(lane_offsets(&profile), lane_offsets_at(&profile, 0.75));
        assert_eq!(lane_edge_offsets(&profile), lane_edge_offsets_at(&profile, 0.75));
        assert_eq!(road_width(&profile), road_width_at(&profile, 0.75));
    }

    #[test]
    fn arbitrary_lane_counts_have_increasing_edges_and_contained_centers() {
        let distributions = [
            vec![Forward; 1],
            vec![Forward, Backward],
            vec![Backward, Backward, Forward],
            vec![Forward, Backward, Forward],
            vec![Backward, Forward, Forward, Forward],
            vec![Forward, Forward, Forward, Forward, Backward],
            vec![Forward, Forward, Forward, Forward, Forward, Forward],
            vec![Backward, Backward, Backward, Forward, Forward, Forward, Forward, Forward],
            vec![Backward, Backward, Backward, Backward],
            vec![Forward, Forward, Forward, Forward],
            vec![Forward, Forward, Forward, Backward, Backward],
        ];

        for directions in distributions {
            let lane_count = directions.len();
            let profile = RoadProfile {
                width: lane_count as f32 * 34.0,
                lanes: directions
                    .iter()
                    .map(|direction| LaneConfig::normal(34.0, *direction))
                    .collect(),
            };

            assert_eq!(
                road_width(&profile),
                lane_count as f32 * 34.0 + 2.0 * ROAD_EDGE_WIDTH
            );
            let edges = lane_edge_offsets(&profile);
            assert_eq!(edges.len(), lane_count + 1);
            for pair in edges.windows(2) {
                assert!(pair[1] > pair[0]);
            }

            let centers = lane_offsets(&profile);
            assert_eq!(centers.len(), lane_count);
            for (index, center) in centers.iter().enumerate() {
                assert!(center.is_finite());
                assert!(*center >= edges[index]);
                assert!(*center <= edges[index + 1]);
            }
        }
    }

    #[test]
    fn add_lane_at_beginning_middle_or_end_changes_geometry() {
        let mut profile = RoadProfile {
            width: 68.0,
            lanes: vec![LaneConfig::normal(34.0, LaneDirection::Forward); 2],
        };
        let original_edges = lane_edge_offsets(&profile);

        profile.lanes.insert(0, LaneConfig::normal(34.0, LaneDirection::Backward));
        profile.width = profile.lane_width_sum();
        assert_ne!(lane_edge_offsets(&profile), original_edges);

        profile.lanes.insert(2, LaneConfig::normal(34.0, LaneDirection::Forward));
        let middle_edges = lane_edge_offsets(&profile);
        assert_eq!(middle_edges.len(), 5);

        profile.lanes.push(LaneConfig::normal(34.0, LaneDirection::Backward));
        assert_eq!(lane_edge_offsets(&profile).len(), 6);
    }

    #[test]
    fn remove_lane_from_any_position_keeps_valid_geometry() {
        let mut profile = RoadProfile {
            width: 204.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Backward),
            ],
        };

        for index in [3usize, 0, 2] {
            profile.lanes.remove(index);
            profile.width = profile.lane_width_sum();
            let edges = lane_edge_offsets(&profile);
            assert_eq!(edges.len(), profile.lane_count() + 1);
            assert!(edges.windows(2).all(|pair| pair[1] > pair[0]));
        }
    }

    #[test]
    fn add_then_remove_lane_restores_geometry_and_markings() {
        let original = RoadProfile {
            width: 68.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };
        let mut changed = original.clone();
        let new_lane = LaneConfig::normal(34.0, LaneDirection::Forward);
        changed.lanes.insert(1, new_lane);
        changed.width = changed.lane_width_sum();

        let index = 1;
        changed.lanes.remove(index);
        changed.width = changed.lane_width_sum();
        assert_eq!(lane_edge_offsets(&changed), lane_edge_offsets(&original));
        assert_eq!(lane_offsets(&changed), lane_offsets(&original));

        for index in 0..original.lanes.len().saturating_sub(1) {
            assert_eq!(
                lane_marking_type(&original.lanes[index], &original.lanes[index + 1]),
                lane_marking_type(&changed.lanes[index], &changed.lanes[index + 1])
            );
        }
    }

    #[test]
    fn removing_all_lanes_is_safe() {
        let mut profile = RoadProfile {
            width: 34.0,
            lanes: vec![LaneConfig::normal(34.0, LaneDirection::Forward)],
        };
        profile.lanes.clear();
        profile.width = 0.0;
        assert_eq!(profile.lanes.len(), 0);
        assert_eq!(road_width(&profile), 2.0 * ROAD_EDGE_WIDTH);
        assert!(lane_edge_offsets(&profile).is_empty());
        assert!(lane_offsets(&profile).is_empty());
    }

    #[test]
    fn internal_marking_count_matches_lane_count() {
        let profile = RoadProfile {
            width: 170.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };
        let internal_markings = (1..profile.lanes.len())
            .map(|index| lane_marking_type(
                &profile.lanes[index - 1],
                &profile.lanes[index],
            ))
            .collect::<Vec<_>>();
        assert_eq!(internal_markings.len(), profile.lanes.len() - 1);
        assert_eq!(lane_edge_offsets(&profile).len(), profile.lanes.len() + 1);
        assert_eq!(
            internal_markings.iter().filter(|kind| **kind == MarkingType::YellowSolid).count(),
            4
        );
    }

    #[test]
    fn right_left_right_changes_marking_per_stick() {
        let profile = RoadProfile {
            width: 102.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Backward),
            ],
        };
        let types = (1..profile.lanes.len())
            .map(|index| lane_marking_type(
                &profile.lanes[index - 1],
                &profile.lanes[index],
            ))
            .collect::<Vec<_>>();
        assert_eq!(types, vec![MarkingType::YellowSolid, MarkingType::YellowSolid]);
    }

    #[test]
    fn lane_geometry_is_repeatable_and_contains_no_non_finite_values() {
        let profile = RoadProfile {
            width: 272.0,
            lanes: vec![LaneConfig::normal(34.0, LaneDirection::Forward); 8],
        };
        let first_edges = lane_edge_offsets(&profile);
        let second_edges = lane_edge_offsets(&profile);
        let first_centers = lane_offsets(&profile);
        let second_centers = lane_offsets(&profile);
        assert_eq!(first_edges, second_edges);
        assert_eq!(first_centers, second_centers);
        assert!(first_edges.iter().chain(&first_centers).all(|value| {
            value.is_finite() && *value >= 0.0 || profile.lanes.iter().all(|lane| lane.direction == LaneDirection::Forward) && value.is_finite()
        }));
    }

    #[test]
    fn invalid_lane_widths_are_sanitized_without_nan_or_infinity() {
        let profile = RoadProfile {
            width: 100.0,
            lanes: vec![
                LaneConfig::normal(-20.0, LaneDirection::Forward),
                LaneConfig::normal(f32::NAN, LaneDirection::Forward),
                LaneConfig::normal(f32::INFINITY, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };
        assert!(lane_edge_offsets(&profile).iter().all(|value| *value == 0.0));
        assert!(lane_offsets(&profile).is_empty() || lane_offsets(&profile).iter().all(|value| value.is_finite()));
        assert!(road_width(&profile).is_finite());
    }

    #[test]
    fn snapped_straight_curve_keep_exact_shared_endpoint() {
        let shared = Vec2::new(50.0, 50.0);
        let straight = RoadSegment::straight(Vec2::new(0.0, 50.0), shared);
        let curve = RoadSegment::curved(
            shared,
            Vec2::new(100.0, 100.0),
            Vec2::new(75.0, 50.0),
            Vec2::new(100.0, 75.0),
        );
        assert_eq!(straight.end, curve.start);
        assert_eq!(cubic_point(&straight, 1.0), shared);
        assert_eq!(cubic_point(&curve, 0.0), shared);
    }

    #[test]
    fn two_curves_keep_exact_shared_endpoint() {
        let shared = Vec2::new(50.0, 50.0);
        let first = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            shared,
            Vec2::new(25.0, 50.0),
            Vec2::new(50.0, 25.0),
        );
        let second = RoadSegment::curved(
            shared,
            Vec2::new(100.0, 100.0),
            Vec2::new(75.0, 50.0),
            Vec2::new(100.0, 75.0),
        );
        assert_eq!(cubic_point(&first, 1.0), cubic_point(&second, 0.0));
    }
}
