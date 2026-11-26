use macroquad::prelude::*;

use crate::road_network::{RoadNode, RoadNodeKind};
use crate::road_geometry::{
    cubic_point,
    cubic_radius,
    lane_marking_type,
    lane_edge_offsets_at_length,
    lane_width_at,
    edge_lane_marking_type,
    MarkingType,
    road_normal,
};
use crate::roads::{LaneDirection, RoadKind, RoadSegment};

#[derive(Clone, Copy)]
#[allow(dead_code)]
pub struct RoadStyle {
    pub asphalt: [f32; 4],
    pub yellow: [f32; 4],
    pub white: [f32; 4],
    pub line_width: f32,
    pub dash_width: f32,
    pub dash_len: f32,
    pub dash_gap: f32,
    pub edge_margin: f32,
    pub lane_width: f32,
}

pub const ROAD_STYLE: RoadStyle = RoadStyle {
    asphalt: [0.10, 0.10, 0.10, 1.0],
    yellow: [0.95, 0.76, 0.00, 1.0],
    white: [1.00, 1.00, 1.00, 1.0],
    line_width: 3.0,
    dash_width: 2.5,
    dash_len: 18.0,
    dash_gap: 14.0,
    edge_margin: 6.0,
    lane_width: 34.0,
};

#[derive(Clone, Copy)]
pub struct RoadRenderConfig {
    pub style: RoadStyle,
    pub base_arc_step: f32,
    pub minimum_arc_step: f32,
}

impl Default for RoadRenderConfig {
    fn default() -> Self {
        Self {
            style: ROAD_STYLE,
            base_arc_step: 32.0,
            minimum_arc_step: 6.0,
        }
    }
}

#[derive(Default)]
pub struct RoadRenderCacheState {
    pub keys: Vec<u64>,
    pub rebuild_count: usize,
}

impl RoadRenderCacheState {
    pub fn should_rebuild(&mut self, key: u64) -> bool {
        if self.keys.contains(&key) {
            false
        } else {
            self.keys.push(key);
            self.rebuild_count += 1;
            true
        }
    }
}

fn adaptive_arc_step(segment: &RoadSegment, t: f32, config: &RoadRenderConfig) -> f32 {
    if segment.kind == RoadKind::Straight {
        return config.base_arc_step;
    }

    let radius = cubic_radius(segment, t);
    if !radius.is_finite() {
        return config.base_arc_step;
    }
    let curved_step = config.base_arc_step
        * (radius / (radius + config.base_arc_step)).clamp(0.0, 1.0);
    curved_step.clamp(config.minimum_arc_step, config.base_arc_step)
}

fn sample_along_arc(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
) -> Vec<Vec2> {
    if segment.start.distance(segment.end) <= f32::EPSILON {
        return vec![segment.start];
    }
    if segment.kind == RoadKind::CircularArc {
        let sweep = segment.arc_sweep.abs();
        let degrees_step = 4.0_f32;
        let radians_step = degrees_step.to_radians();
        let count = ((sweep / radians_step).ceil() as usize).max(1);
        let mut points = Vec::with_capacity(count + 1);
        for index in 0..=count {
            let fraction = index as f32 / count as f32;
            points.push(cubic_point(segment, fraction));
        }
        return points;
    }

    let mut points = vec![segment.start];
    let mut previous = segment.start;
    let mut accumulated = 0.0;
    let mut t = 0.0f32;

    while t < 1.0 {
        t = (t + 0.002f32).min(1.0f32);
        let point = cubic_point(segment, t);
        let distance = previous.distance(point);
        accumulated += distance;
        let step = adaptive_arc_step(segment, t, config);
        if accumulated >= step {
            points.push(point);
            previous = point;
            accumulated = 0.0;
        } else {
            previous = point;
        }
    }

    if points.last().copied().unwrap_or(segment.start).distance(segment.end) > 0.001 {
        points.push(segment.end);
    }
    points
}

fn safe_boundary_offset(radius: f32, offset: f32) -> f32 {
    if !radius.is_finite() || radius <= 0.0 {
        return offset;
    }

    // A boundary offset must stay strictly inside the curve radius.
    // Otherwise a shifted edge can fold inward on a tight turn.
    let limit = (radius - 0.001).max(0.0);
    if offset < 0.0 {
        offset.max(-limit)
    } else {
        offset.min(limit)
    }
}

fn rgba_color(rgba: [f32; 4]) -> Color {
    Color::new(rgba[0], rgba[1], rgba[2], rgba[3])
}

pub fn build_solid_road_mesh(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    let points = sample_along_arc(segment, config);
    if points.len() < 2 {
        return None;
    }

    let mut arc_lengths = Vec::with_capacity(points.len());
    let mut arc_length = 0.0;
    arc_lengths.push(0.0);
    for index in 0..points.len() - 1 {
        arc_length += points[index].distance(points[index + 1]);
        arc_lengths.push(arc_length);
    }
    let total_length = arc_length.max(f32::EPSILON);
    let shoulder = config.style.edge_margin;

    let mut vertices = Vec::<Vertex>::new();
    let mut indices = Vec::<u16>::new();
    if points.len() > u16::MAX as usize {
        return None;
    }

    for index in 0..points.len() - 1 {
        let point = points[index];
        let next_point = points[index + 1];
        let s = arc_lengths[index] / total_length;
        let next_s = arc_lengths[index + 1] / total_length;
        let t = s;
        let next_t = next_s;
        let normal = road_normal(segment, t);
        let next_normal = road_normal(segment, next_t);
        let radius = cubic_radius(segment, t);
        let next_radius = cubic_radius(segment, next_t);
        let edges = lane_edge_offsets_at_length(&segment.profile, s, total_length);
        let next_edges =
            lane_edge_offsets_at_length(&segment.profile, next_s, total_length);
        if edges.is_empty() || next_edges.is_empty() {
            continue;
        }
        let left_base = edges.first().copied().unwrap_or(0.0) - shoulder;
        let right_base = edges.last().copied().unwrap_or(0.0) + shoulder;
        let next_left_base =
            next_edges.first().copied().unwrap_or(0.0) - shoulder;
        let next_right_base =
            next_edges.last().copied().unwrap_or(0.0) + shoulder;
        let left_offset = safe_boundary_offset(radius, left_base);
        let right_offset = safe_boundary_offset(radius, right_base);
        let next_left_offset =
            safe_boundary_offset(next_radius, next_left_base);
        let next_right_offset =
            safe_boundary_offset(next_radius, next_right_base);
        let left = point + normal * left_offset;
        let right = point + normal * right_offset;
        let next_left = next_point + next_normal * next_left_offset;
        let next_right = next_point + next_normal * next_right_offset;
        let base = vertices.len() as u16;

        let asphalt = rgba_color(config.style.asphalt);
        vertices.push(Vertex::new(left.x, left.y, 0.0, 0.0, 0.0, asphalt));
        vertices.push(Vertex::new(right.x, right.y, 0.0, 1.0, 0.0, asphalt));
        vertices.push(Vertex::new(next_left.x, next_left.y, 0.0, 0.0, 1.0, asphalt));
        vertices.push(Vertex::new(next_right.x, next_right.y, 0.0, 1.0, 1.0, asphalt));
        indices.extend_from_slice(&[
            base,
            base + 1,
            base + 2,
            base + 1,
            base + 3,
            base + 2,
        ]);
    }

    Some(Mesh {
        vertices,
        indices,
        texture: None,
    })
}

fn add_line_segment(
    vertices: &mut Vec<Vertex>,
    indices: &mut Vec<u16>,
    point: Vec2,
    next_point: Vec2,
    normal: Vec2,
    next_normal: Vec2,
    offset: f32,
    next_offset: f32,
    width: f32,
    color: [f32; 4],
) {
    let color = rgba_color(color);
    let left = point + normal * (offset - width * 0.5);
    let right = point + normal * (offset + width * 0.5);
    let next_left = next_point + next_normal * (next_offset - width * 0.5);
    let next_right = next_point + next_normal * (next_offset + width * 0.5);
    let base = vertices.len() as u16;

    vertices.push(Vertex::new(left.x, left.y, 0.0, 0.0, 0.0, color));
    vertices.push(Vertex::new(right.x, right.y, 0.0, 1.0, 0.0, color));
    vertices.push(Vertex::new(next_left.x, next_left.y, 0.0, 0.0, 1.0, color));
    vertices.push(Vertex::new(next_right.x, next_right.y, 0.0, 1.0, 1.0, color));
    indices.extend_from_slice(&[
        base,
        base + 1,
        base + 2,
        base + 1,
        base + 3,
        base + 2,
    ]);
}

pub fn build_road_markings_mesh(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    let points = sample_along_arc(segment, config);
    if points.len() < 2 {
        return None;
    }

    let mut vertices = Vec::<Vertex>::new();
    let mut indices = Vec::<u16>::new();
    if points.len() > u16::MAX as usize {
        return None;
    }

    let mut arc_lengths = Vec::with_capacity(points.len());
    let mut arc_length = 0.0;
    arc_lengths.push(0.0);
    for index in 0..points.len() - 1 {
        arc_length += points[index].distance(points[index + 1]);
        arc_lengths.push(arc_length);
    }
    let total_length = arc_length.max(f32::EPSILON);

    if edge_lane_marking_type() == MarkingType::WhiteSolid {
        for index in 0..points.len() - 1 {
            let s = arc_lengths[index] / total_length;
            let next_s = arc_lengths[index + 1] / total_length;
            let edges = lane_edge_offsets_at_length(&segment.profile, s, total_length);
            let next_edges =
                lane_edge_offsets_at_length(&segment.profile, next_s, total_length);
            if edges.len() < 2 || next_edges.len() < 2 {
                continue;
            }
            let t = s;
            let next_t = next_s;
            add_line_segment(
                &mut vertices,
                &mut indices,
                points[index],
                points[index + 1],
                road_normal(segment, t),
                road_normal(segment, next_t),
                edges[0],
                next_edges[0],
                config.style.line_width,
                config.style.white,
            );
            add_line_segment(
                &mut vertices,
                &mut indices,
                points[index],
                points[index + 1],
                road_normal(segment, t),
                road_normal(segment, next_t),
                *edges.last().unwrap_or(&0.0),
                *next_edges.last().unwrap_or(&0.0),
                config.style.line_width,
                config.style.white,
            );
        }
    }

    let period = config.style.dash_len + config.style.dash_gap;
    for index in 0..points.len() - 1 {
        let s = arc_lengths[index] / total_length;
        let next_s = arc_lengths[index + 1] / total_length;
        let segment_start = arc_lengths[index];
        let segment_end = arc_lengths[index + 1];
        let segment_length = points[index].distance(points[index + 1]);
        if segment_length <= f32::EPSILON {
            continue;
        }

        let active_lanes: Vec<_> = segment.profile.lanes.iter()
            .filter(|lane| lane_width_at(lane, s, total_length) > f32::EPSILON)
            .collect();
        if active_lanes.len() < 2 {
            continue;
        }
        let edges = lane_edge_offsets_at_length(&segment.profile, s, total_length);
        let next_edges =
            lane_edge_offsets_at_length(&segment.profile, next_s, total_length);

        for boundary in 1..edges.len() - 1 {
            if boundary - 1 >= active_lanes.len() || boundary >= active_lanes.len() {
                continue;
            }
            let marking = lane_marking_type(active_lanes[boundary - 1], active_lanes[boundary]);
            match marking {
                MarkingType::YellowSolid => {
                    add_line_segment(
                        &mut vertices,
                        &mut indices,
                        points[index],
                        points[index + 1],
                        road_normal(segment, s),
                        road_normal(segment, next_s),
                        edges[boundary],
                        next_edges.get(boundary).copied().unwrap_or(edges[boundary]),
                        config.style.line_width,
                        config.style.yellow,
                    );
                }
                MarkingType::WhiteDashed => {
                    if period <= f32::EPSILON {
                        continue;
                    }
                    let first_cycle =
                        (segment_start / period).floor().max(0.0) as i32 - 1;
                    let last_cycle =
                        (segment_end / period).ceil().max(0.0) as i32 + 1;
                    for cycle in first_cycle..=last_cycle {
                        let dash_start = cycle as f32 * period;
                        let dash_end = dash_start + config.style.dash_len;
                        let overlap_start = dash_start.max(segment_start);
                        let overlap_end = dash_end.min(segment_end);
                        if overlap_end <= overlap_start {
                            continue;
                        }
                        let f0 = ((overlap_start - segment_start) / segment_length).clamp(0.0, 1.0);
                        let f1 = ((overlap_end - segment_start) / segment_length).clamp(0.0, 1.0);
                        let start_point = points[index].lerp(points[index + 1], f0);
                        let end_point = points[index].lerp(points[index + 1], f1);
                        add_line_segment(
                            &mut vertices,
                            &mut indices,
                            start_point,
                            end_point,
                            road_normal(segment, s),
                            road_normal(segment, next_s),
                            edges[boundary],
                            next_edges.get(boundary).copied().unwrap_or(edges[boundary]),
                            config.style.dash_width,
                            config.style.white,
                        );
                    }
                }
                MarkingType::None | MarkingType::WhiteSolid => {}
            }
        }
    }

    if vertices.is_empty() {
        None
    } else {
        Some(Mesh {
            vertices,
            indices,
            texture: None,
        })
    }
}

pub fn road_render_key(segment: &RoadSegment) -> u64 {
    let mut hash = 14695981039346656037u64;
    let mut add = |value: u32| {
        hash ^= value as u64;
        hash = hash.wrapping_mul(1099511628211u64);
    };
    let kind = match segment.kind {
        RoadKind::Straight => 0,
        RoadKind::Curved => 1,
        RoadKind::CircularArc => 2,
    };
    add(kind);
    for value in [
        segment.start.x,
        segment.start.y,
        segment.end.x,
        segment.end.y,
        segment.control_start.x,
        segment.control_start.y,
        segment.control_end.x,
        segment.control_end.y,
        segment.profile.width,
    ] {
        add(value.to_bits());
    }
    add(segment.profile.lanes.len() as u32);
    for lane in &segment.profile.lanes {
        add(lane.width.to_bits());
        add(lane.start.to_bits());
        add(lane.end.to_bits());
        add(lane.taper_length.to_bits());
        add(match lane.direction {
            LaneDirection::Forward => 1,
            LaneDirection::Backward => 2,
        });
        add(match lane.kind {
            crate::roads::LaneKind::Normal => 1,
            crate::roads::LaneKind::Turning => 2,
            crate::roads::LaneKind::Bus => 3,
        });
    }
    hash
}

pub fn build_junction_mesh(
    node: &RoadNode,
    tile: &Texture2D,
) -> Option<Mesh> {
    if node.kind == RoadNodeKind::Endpoint
        || node.kind == RoadNodeKind::TwoWay
        || node.direction_count < 3
    {
        return None;
    }

    let mut vertices = Vec::<Vertex>::new();
    let mut indices = Vec::<u16>::new();

    let arm_length = match node.kind {
        RoadNodeKind::Endpoint => 64.0,
        RoadNodeKind::TwoWay => 64.0,
        RoadNodeKind::T => 64.0,
        RoadNodeKind::Cross => 64.0,
        RoadNodeKind::Y => 64.0,
    };

    let add_quad =
        |vertices: &mut Vec<Vertex>, indices: &mut Vec<u16>, a: Vec2, b: Vec2, c: Vec2, d: Vec2| {
            let base = vertices.len() as u16;
            vertices.push(Vertex::new(a.x, a.y, 0.0, 0.5, 0.5, WHITE));
            vertices.push(Vertex::new(b.x, b.y, 0.0, 0.5, 0.5, WHITE));
            vertices.push(Vertex::new(c.x, c.y, 0.0, 0.5, 0.5, WHITE));
            vertices.push(Vertex::new(d.x, d.y, 0.0, 0.5, 0.5, WHITE));
            indices.extend_from_slice(&[
                base,
                base + 1,
                base + 2,
                base + 1,
                base + 3,
                base + 2,
            ]);
        };

    for direction in node.directions.iter().take(node.direction_count) {
        let tangent = if direction.length() > 0.1 {
            *direction / direction.length()
        } else {
            vec2(1.0, 0.0)
        };
        let normal = vec2(-tangent.y, tangent.x);
        let inner_left = node.position + normal * 64.0;
        let inner_right = node.position - normal * 64.0;
        let outer_left = node.position + tangent * arm_length + normal * 64.0;
        let outer_right = node.position + tangent * arm_length - normal * 64.0;
        add_quad(
            &mut vertices,
            &mut indices,
            inner_left,
            inner_right,
            outer_left,
            outer_right,
        );
    }

    Some(Mesh {
        vertices,
        indices,
        texture: Some(tile.clone()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::roads::{LaneConfig, LaneDirection, RoadProfile};

    #[test]
    fn solid_road_mesh_has_no_texture() {
        let segment = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
        );
        let mesh = build_solid_road_mesh(&segment, &RoadRenderConfig::default())
            .expect("straight road should produce a mesh");
        assert!(mesh.texture.is_none());
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn solid_road_mesh_uses_configured_asphalt_color() {
        let segment = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
        );
        let mut config = RoadRenderConfig::default();
        config.style.asphalt = [0.1, 0.2, 0.3, 1.0];
        let mesh = build_solid_road_mesh(&segment, &config).unwrap();
        assert_eq!(mesh.vertices[0].color, [25, 51, 76, 255]);
    }

    #[test]
    fn road_style_matches_requested_values() {
        assert_eq!(ROAD_STYLE.asphalt, [0.10, 0.10, 0.10, 1.0]);
        assert_eq!(ROAD_STYLE.yellow, [0.95, 0.76, 0.00, 1.0]);
        assert_eq!(ROAD_STYLE.white, [1.00, 1.00, 1.00, 1.0]);
        assert_eq!(ROAD_STYLE.line_width, 3.0);
        assert_eq!(ROAD_STYLE.dash_width, 2.5);
        assert_eq!(ROAD_STYLE.dash_len, 18.0);
        assert_eq!(ROAD_STYLE.dash_gap, 14.0);
        assert_eq!(ROAD_STYLE.edge_margin, 6.0);
        assert_eq!(ROAD_STYLE.lane_width, 34.0);
    }

    #[test]
    fn road_render_key_changes_with_lane_profile() {
        let mut segment = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
        );
        let before = road_render_key(&segment);
        segment.profile = RoadProfile {
            width: 96.0,
            lanes: vec![
                LaneConfig::normal(32.0, LaneDirection::Forward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
                LaneConfig::normal(32.0, LaneDirection::Forward),
            ],
        };
        let after = road_render_key(&segment);
        assert_ne!(before, after);
    }

    #[test]
    fn curvature_reduces_adaptive_arc_step() {
        let sharp = RoadSegment::curved(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(100.0, 0.0),
            Vec2::new(100.0, 100.0),
        );
        let straight = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 100.0),
        );
        let config = RoadRenderConfig::default();
        let sharp_step = adaptive_arc_step(&sharp, 0.5, &config);
        let straight_step = adaptive_arc_step(&straight, 0.5, &config);
        assert!(sharp_step <= straight_step);
        assert!(sharp_step >= config.minimum_arc_step);
    }

    #[test]
    fn markings_mesh_has_no_texture_and_contains_lines() {
        let segment = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
        );
        let mesh = build_road_markings_mesh(&segment, &RoadRenderConfig::default())
            .expect("default road should have edge markings");
        assert!(mesh.texture.is_none());
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn one_way_markings_mesh_has_no_yellow() {
        let segment = RoadSegment {
            profile: RoadProfile {
                width: 68.0,
                lanes: vec![LaneConfig::normal(34.0, LaneDirection::Forward); 2],
            },
            ..RoadSegment::straight(Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0))
        };
        let mesh = build_road_markings_mesh(&segment, &RoadRenderConfig::default())
            .expect("one-way road should have edge and lane markings");
        let yellow = [242, 194, 0, 255];
        assert!(!mesh.vertices.iter().any(|vertex| vertex.color == yellow));
    }

    #[test]
    fn cache_rebuilds_when_lane_count_changes_once_per_key() {
        let mut state = RoadRenderCacheState::default();
        let mut segment = RoadSegment::straight(
            Vec2::new(0.0, 0.0),
            Vec2::new(100.0, 0.0),
        );

        let first_key = road_render_key(&segment);
        assert!(state.should_rebuild(first_key));
        assert_eq!(state.rebuild_count, 1);
        assert!(!state.should_rebuild(first_key));
        assert_eq!(state.rebuild_count, 1);

        segment.profile = RoadProfile {
            width: 102.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };
        let changed_key = road_render_key(&segment);
        assert_ne!(changed_key, first_key);
        assert!(state.should_rebuild(changed_key));
        assert_eq!(state.rebuild_count, 2);
        assert!(!state.should_rebuild(changed_key));
        assert_eq!(state.rebuild_count, 2);
    }
}
