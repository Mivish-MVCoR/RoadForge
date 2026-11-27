use macroquad::prelude::*;

use crate::road_geometry::{
    cubic_point,
    cubic_radius,
    lane_marking_type,
    lane_edge_offsets_at_length,
    lane_width_at,
    edge_lane_marking_type,
    MarkingType,
    road_normal,
    sample_turn_arc,
};
use crate::road_junction::{Junction, JUNCTION_INSET, STOP_LINE_WIDTH};
use crate::roads::{LaneDirection, RoadKind, RoadProfile, RoadSegment};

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

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoadMarkingClip {
    pub start_distance: f32,
    pub end_distance: f32,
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

fn normalized_marking_clips(
    clips: &[RoadMarkingClip],
    total_length: f32,
) -> Vec<RoadMarkingClip> {
    let mut clips = clips
        .iter()
        .filter_map(|clip| {
            if !clip.start_distance.is_finite() || !clip.end_distance.is_finite() {
                return None;
            }
            let start_distance = clip.start_distance.clamp(0.0, total_length);
            let end_distance = clip.end_distance.clamp(0.0, total_length);
            (end_distance > start_distance).then_some(RoadMarkingClip {
                start_distance,
                end_distance,
            })
        })
        .collect::<Vec<_>>();
    clips.sort_by(|a, b| {
        a.start_distance
            .partial_cmp(&b.start_distance)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut merged: Vec<RoadMarkingClip> = Vec::with_capacity(clips.len());
    for clip in clips {
        if let Some(last) = merged.last_mut() {
            if clip.start_distance <= last.end_distance {
                last.end_distance = last.end_distance.max(clip.end_distance);
                continue;
            }
        }
        merged.push(clip);
    }
    merged
}

fn visible_marking_ranges(
    start_distance: f32,
    end_distance: f32,
    clips: &[RoadMarkingClip],
) -> Vec<(f32, f32)> {
    let mut visible = Vec::new();
    let mut cursor = start_distance;
    for clip in clips {
        if clip.end_distance <= cursor || clip.start_distance >= end_distance {
            continue;
        }
        if clip.start_distance > cursor {
            visible.push((cursor, clip.start_distance.min(end_distance)));
        }
        cursor = cursor.max(clip.end_distance);
        if cursor >= end_distance {
            break;
        }
    }
    if cursor < end_distance {
        visible.push((cursor, end_distance));
    }
    visible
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

fn active_lane_ids(profile: &RoadProfile, s: f32, total_length: f32) -> Vec<usize> {
    profile
        .lanes
        .iter()
        .enumerate()
        .filter(|(_, lane)| lane_width_at(lane, s, total_length) > f32::EPSILON)
        .map(|(index, _)| index)
        .collect()
}

pub fn build_road_markings_mesh(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    build_road_markings_mesh_with_clips(segment, config, &[])
}

pub fn build_road_markings_mesh_with_clips(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
    clips: &[RoadMarkingClip],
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
    let clips = normalized_marking_clips(clips, total_length);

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

        let active_ids = active_lane_ids(&segment.profile, s, total_length);
        let next_ids = active_lane_ids(&segment.profile, next_s, total_length);
        if active_ids.len() < 2 {
            continue;
        }
        let edges = lane_edge_offsets_at_length(&segment.profile, s, total_length);
        let next_edges =
            lane_edge_offsets_at_length(&segment.profile, next_s, total_length);

        for boundary in 1..edges.len().saturating_sub(1) {
            if boundary >= active_ids.len() {
                continue;
            }
            let left_id = active_ids[boundary - 1];
            let right_id = active_ids[boundary];
            let Some(next_boundary) = next_ids
                .windows(2)
                .position(|pair| pair[0] == left_id && pair[1] == right_id)
                .map(|index| index + 1)
            else {
                continue;
            };
            let marking = lane_marking_type(
                &segment.profile.lanes[left_id],
                &segment.profile.lanes[right_id],
            );
            match marking {
                MarkingType::YellowSolid => {
                    let offset_start = edges[boundary];
                    let offset_end = next_edges
                        .get(next_boundary)
                        .copied()
                        .unwrap_or(offset_start);
                    for (visible_start, visible_end) in
                        visible_marking_ranges(segment_start, segment_end, &clips)
                    {
                        let f0 =
                            ((visible_start - segment_start) / segment_length).clamp(0.0, 1.0);
                        let f1 =
                            ((visible_end - segment_start) / segment_length).clamp(0.0, 1.0);
                        let t0 = s + (next_s - s) * f0;
                        let t1 = s + (next_s - s) * f1;
                        add_line_segment(
                            &mut vertices,
                            &mut indices,
                            points[index].lerp(points[index + 1], f0),
                            points[index].lerp(points[index + 1], f1),
                            road_normal(segment, t0),
                            road_normal(segment, t1),
                            offset_start + (offset_end - offset_start) * f0,
                            offset_start + (offset_end - offset_start) * f1,
                            config.style.line_width,
                            config.style.yellow,
                        );
                    }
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
                        let offset_start = edges[boundary];
                        let offset_end = next_edges
                            .get(next_boundary)
                            .copied()
                            .unwrap_or(offset_start);
                        for (visible_start, visible_end) in
                            visible_marking_ranges(overlap_start, overlap_end, &clips)
                        {
                            let f0 = ((visible_start - segment_start) / segment_length)
                                .clamp(0.0, 1.0);
                            let f1 = ((visible_end - segment_start) / segment_length)
                                .clamp(0.0, 1.0);
                            let t0 = s + (next_s - s) * f0;
                            let t1 = s + (next_s - s) * f1;
                            add_line_segment(
                                &mut vertices,
                                &mut indices,
                                points[index].lerp(points[index + 1], f0),
                                points[index].lerp(points[index + 1], f1),
                                road_normal(segment, t0),
                                road_normal(segment, t1),
                                offset_start + (offset_end - offset_start) * f0,
                                offset_start + (offset_end - offset_start) * f1,
                                config.style.dash_width,
                                config.style.white,
                            );
                        }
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

pub fn build_stop_lines_mesh(
    origin: Vec2,
    junction: &Junction,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    let line_color = rgba_color(config.style.white);
    let side_inset = config.style.line_width * 0.5;
    let half_thickness = STOP_LINE_WIDTH * 0.5;
    let mut vertices = Vec::<Vertex>::new();
    let mut indices = Vec::<u16>::new();

    for (index, arm) in junction.arms.iter().enumerate() {
        let Some((from, to)) = arm.stop_line_offsets else {
            continue;
        };
        let from = from + side_inset;
        let to = to - side_inset;
        if !from.is_finite() || !to.is_finite() || to <= from {
            continue;
        }

        let dir = arm.dir.normalize_or_zero();
        if dir == Vec2::ZERO {
            continue;
        }
        let distance = junction.stop_line_distance(index);
        if !distance.is_finite() {
            continue;
        }
        let normal = Vec2::new(-dir.y, dir.x);
        let center = origin + dir * distance;
        let start = center + normal * from;
        let end = center + normal * to;
        let along = dir * half_thickness;
        if vertices.len() + 4 > u16::MAX as usize {
            return None;
        }
        let base = vertices.len() as u16;
        for point in [start - along, end - along, start + along, end + along] {
            vertices.push(Vertex::new(
                point.x,
                point.y,
                0.0,
                0.0,
                0.0,
                line_color,
            ));
        }
        indices.extend_from_slice(&[
            base,
            base + 1,
            base + 2,
            base + 1,
            base + 3,
            base + 2,
        ]);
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

pub fn road_markings_render_key(segment: &RoadSegment, clips: &[RoadMarkingClip]) -> u64 {
    let mut hash = road_render_key(segment);
    let mut add = |value: u32| {
        hash ^= value as u64;
        hash = hash.wrapping_mul(1099511628211u64);
    };
    let mut clips = clips.to_vec();
    clips.sort_by(|a, b| {
        a.start_distance
            .partial_cmp(&b.start_distance)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                a.end_distance
                    .partial_cmp(&b.end_distance)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    add(clips.len() as u32);
    for clip in clips {
        add(clip.start_distance.to_bits());
        add(clip.end_distance.to_bits());
    }
    hash
}

pub fn build_junction_asphalt_mesh(
    origin: Vec2,
    junction: &Junction,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    let ring = junction.hub_polygon(config.style.edge_margin, JUNCTION_INSET);
    if ring.len() < 3 || ring.len() + 1 > u16::MAX as usize {
        return None;
    }

    let color = rgba_color(config.style.asphalt);
    let mut vertices = vec![Vertex::new(origin.x, origin.y, 0.0, 0.0, 0.0, color)];
    for point in &ring {
        let world = origin + *point;
        vertices.push(Vertex::new(world.x, world.y, 0.0, 0.0, 0.0, color));
    }
    let mut indices = Vec::with_capacity(ring.len() * 3);
    for index in 0..ring.len() {
        let a = 1 + index as u16;
        let b = 1 + ((index + 1) % ring.len()) as u16;
        indices.extend_from_slice(&[0, a, b]);
    }

    Some(Mesh {
        vertices,
        indices,
        texture: None,
    })
}

pub fn build_junction_markings_mesh(
    origin: Vec2,
    junction: &Junction,
    config: &RoadRenderConfig,
) -> Option<Mesh> {
    let mut vertices = Vec::<Vertex>::new();
    let mut indices = Vec::<u16>::new();
    let arm_count = junction.arms.len();
    if arm_count == 0 {
        return None;
    }
    let join_outset = config.style.edge_margin.max(config.style.line_width);
    for (corner_index, corner) in junction.corners.iter().enumerate() {
        let Some(corner) = corner else {
            continue;
        };
        let Some(arm_a) = junction.arms.get(corner_index) else {
            continue;
        };
        let Some(arm_b) = junction.arms.get((corner_index + 1) % arm_count) else {
            continue;
        };
        let tan_half_sweep = (corner.arc.sweep.abs() * 0.5).tan();
        let join_length = if tan_half_sweep > f32::EPSILON {
            join_outset / tan_half_sweep
        } else {
            join_outset
        };
        if !join_length.is_finite() || join_length <= 0.0 {
            continue;
        }

        let normal_a = Vec2::new(-arm_a.dir.y, arm_a.dir.x);
        let normal_b = Vec2::new(-arm_b.dir.y, arm_b.dir.x);
        add_line_segment(
            &mut vertices,
            &mut indices,
            origin + arm_a.dir * (corner.cut_a + join_length),
            origin + arm_a.dir * corner.cut_a,
            normal_a,
            normal_a,
            arm_a.pos,
            arm_a.pos,
            config.style.line_width,
            config.style.white,
        );
        add_line_segment(
            &mut vertices,
            &mut indices,
            origin + arm_b.dir * (corner.cut_b + join_length),
            origin + arm_b.dir * corner.cut_b,
            normal_b,
            normal_b,
            arm_b.neg,
            arm_b.neg,
            config.style.line_width,
            config.style.white,
        );

        let points = sample_turn_arc(corner.arc, 4.0);
        for pair in points.windows(2) {
            let normal = (pair[0] - corner.arc.center).normalize_or_zero();
            let next_normal = (pair[1] - corner.arc.center).normalize_or_zero();
            add_line_segment(
                &mut vertices,
                &mut indices,
                origin + pair[0],
                origin + pair[1],
                normal,
                next_normal,
                0.0,
                0.0,
                config.style.line_width,
                config.style.white,
            );
        }
    }

    if vertices.is_empty() || vertices.len() > u16::MAX as usize {
        None
    } else {
        Some(Mesh {
            vertices,
            indices,
            texture: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road_geometry::lane_edges_with_active_lanes_at_length;
    use crate::road_junction::{build_junction, inbound_lane_offsets, Junction, JunctionArm};
    use crate::roads::{LaneConfig, LaneDirection, RoadProfile};

    #[test]
    fn markings_keep_lane_identity_during_profile_taper() {
        let profile = RoadProfile {
            width: 136.0,
            lanes: vec![
                LaneConfig {
                    start: 0.5,
                    end: 1.0,
                    ..LaneConfig::normal(34.0, LaneDirection::Backward)
                },
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
                LaneConfig {
                    start: 0.0,
                    end: 0.5,
                    ..LaneConfig::normal(34.0, LaneDirection::Forward)
                },
            ],
        };

        let opening_ids = active_lane_ids(&profile, 0.75, 200.0);
        let closing_ids = active_lane_ids(&profile, 0.25, 200.0);
        assert_eq!(opening_ids, vec![0, 1, 2]);
        assert_eq!(closing_ids, vec![1, 2, 3]);

        assert!(opening_ids
            .windows(2)
            .any(|pair| pair == [1, 2]));
        assert!(closing_ids
            .windows(2)
            .any(|pair| pair == [1, 2]));
    }

    fn test_t_junction() -> crate::road_junction::Junction {
        let arm = |dir| JunctionArm {
            dir,
            pos: 40.0,
            neg: -40.0,
            max_cut: 500.0,
            stop_line_offsets: Some((0.0, 40.0)),
            source: None,
        };
        build_junction(
            vec![
                arm(Vec2::new(1.0, 0.0)),
                arm(Vec2::new(0.0, 1.0)),
                arm(Vec2::new(-1.0, 0.0)),
            ],
            30.0,
        )
        .unwrap()
    }

    #[test]
    fn junction_asphalt_mesh_uses_solid_asphalt() {
        let junction = test_t_junction();
        let mesh = build_junction_asphalt_mesh(
            Vec2::new(100.0, 200.0),
            &junction,
            &RoadRenderConfig::default(),
        )
        .expect("T junction should produce asphalt");
        assert!(mesh.texture.is_none());
        assert_eq!(mesh.vertices[0].color, [25, 25, 25, 255]);
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn junction_markings_mesh_draws_white_corner_arcs() {
        let junction = test_t_junction();
        let mesh = build_junction_markings_mesh(
            Vec2::new(100.0, 200.0),
            &junction,
            &RoadRenderConfig::default(),
        )
        .expect("rounded T junction should produce edge markings");
        assert!(mesh.texture.is_none());
        assert!(mesh.vertices.iter().all(|vertex| vertex.color == [255, 255, 255, 255]));
        assert!(!mesh.indices.is_empty());
    }

    #[test]
    fn junction_edge_straights_overlap_corner_arcs_for_mixed_width_roads() {
        let arm = |dir, half_width| JunctionArm {
            dir,
            pos: half_width,
            neg: -half_width,
            max_cut: 500.0,
            stop_line_offsets: None,
            source: None,
        };
        let junction = build_junction(
            vec![
                arm(Vec2::new(1.0, 0.0), 34.0),
                arm(Vec2::new(0.0, 1.0), 17.0),
                arm(Vec2::new(-1.0, 0.0), 34.0),
                arm(Vec2::new(0.0, -1.0), 17.0),
            ],
            30.0,
        )
        .unwrap();
        let config = RoadRenderConfig::default();
        let origin = Vec2::new(120.0, 80.0);
        let mesh = build_junction_markings_mesh(origin, &junction, &config)
            .expect("mixed-width crossing should produce edge markings");
        let corner_index = junction
            .corners
            .iter()
            .position(Option::is_some)
            .unwrap();
        let corner = junction.corners[corner_index].unwrap();
        let arm = junction.arms[corner_index];
        let normal = Vec2::new(-arm.dir.y, arm.dir.x);
        let expected = origin
            + arm.dir * (corner.cut_a + config.style.edge_margin.max(config.style.line_width))
            + normal * (arm.pos - config.style.line_width * 0.5);
        assert!(mesh.vertices.iter().any(|vertex| {
            Vec2::new(vertex.position[0], vertex.position[1]).distance(expected) < 0.01
        }));
    }

    #[test]
    fn stop_lines_mesh_contains_one_quad_per_inbound_arm() {
        let junction = test_t_junction();
        let mesh = build_stop_lines_mesh(
            Vec2::new(100.0, 200.0),
            &junction,
            &RoadRenderConfig::default(),
        )
        .expect("junction should produce stop lines");
        assert!(mesh.texture.is_none());
        assert_eq!(mesh.vertices.len(), junction.arms.len() * 4);
        assert!(mesh
            .vertices
            .iter()
            .all(|vertex| vertex.color == [255, 255, 255, 255]));
        assert!(mesh.vertices.iter().all(|vertex| {
            vertex.position[0].is_finite() && vertex.position[1].is_finite()
        }));
    }

    #[test]
    fn stop_line_is_on_the_right_of_a_northbound_approach() {
        // Camera2D flips world Y, so a branch extending down-screen has dir.y < 0.
        let profile = RoadProfile {
            width: 68.0,
            lanes: vec![
                LaneConfig::normal(34.0, LaneDirection::Backward),
                LaneConfig::normal(34.0, LaneDirection::Forward),
            ],
        };
        let active_edges =
            lane_edges_with_active_lanes_at_length(&profile, 0.5, 100.0);
        let offsets = inbound_lane_offsets(&active_edges, false).unwrap();
        let junction = Junction {
            arms: vec![JunctionArm {
                dir: Vec2::new(0.0, -1.0),
                pos: 34.0,
                neg: -34.0,
                max_cut: 100.0,
                stop_line_offsets: Some(offsets),
                source: None,
            }],
            corners: vec![None],
        };

        let mesh = build_stop_lines_mesh(
            Vec2::ZERO,
            &junction,
            &RoadRenderConfig::default(),
        )
        .expect("inbound branch should produce a stop line");
        assert!(mesh.vertices.iter().all(|vertex| vertex.position[0] > 0.0));
    }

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
    fn internal_markings_are_clipped_but_road_edges_remain() {
        let segment = RoadSegment {
            profile: RoadProfile {
                width: 136.0,
                lanes: vec![
                    LaneConfig::normal(34.0, LaneDirection::Backward),
                    LaneConfig::normal(34.0, LaneDirection::Backward),
                    LaneConfig::normal(34.0, LaneDirection::Forward),
                    LaneConfig::normal(34.0, LaneDirection::Forward),
                ],
            },
            ..RoadSegment::straight(Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0))
        };
        let clips = [RoadMarkingClip {
            start_distance: 40.0,
            end_distance: 60.0,
        }];
        let mesh = build_road_markings_mesh_with_clips(
            &segment,
            &RoadRenderConfig::default(),
            &clips,
        )
        .expect("clipped road should still produce markings");
        let yellow = [242, 194, 0, 255];
        let white = [255, 255, 255, 255];
        assert!(mesh
            .vertices
            .iter()
            .filter(|vertex| vertex.color == yellow)
            .all(|vertex| vertex.position[0] <= 40.01 || vertex.position[0] >= 59.99));
        assert!(mesh
            .vertices
            .iter()
            .filter(|vertex| vertex.color == white && vertex.position[1].abs() < 40.0)
            .all(|vertex| vertex.position[0] <= 40.01 || vertex.position[0] >= 59.99));
        let edge_vertices: Vec<_> = mesh
            .vertices
            .iter()
            .filter(|vertex| vertex.color == white && vertex.position[1].abs() > 60.0)
            .collect();
        let edge_min_x = edge_vertices
            .iter()
            .map(|vertex| vertex.position[0])
            .fold(f32::INFINITY, f32::min);
        let edge_max_x = edge_vertices
            .iter()
            .map(|vertex| vertex.position[0])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(edge_min_x < 40.0 && edge_max_x > 60.0);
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
