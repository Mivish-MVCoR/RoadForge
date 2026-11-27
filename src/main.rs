use macroquad::prelude::*;
mod road_network;
use road_network::{rebuild_road_nodes, RoadLink, RoadNode, RoadNodeKind};

mod road_junction;
use road_junction::{
    build_junction,
    inbound_lane_offsets,
    JunctionArm,
    JunctionArmSource,
    JUNCTION_CORNER_RADIUS,
};

mod road_mesh;
use road_mesh::{
    build_junction_asphalt_mesh,
    build_junction_markings_mesh,
    build_road_markings_mesh_with_clips,
    build_stop_lines_mesh,
    build_road_markings_mesh,
    build_solid_road_mesh,
    road_markings_render_key,
    road_render_key,
    RoadMarkingClip,
    RoadRenderCacheState,
    RoadRenderConfig,
};

mod roads;
use roads::{
    LaneDirection,
    RoadKind,
    RoadProfile,
    RoadSegment,
};

mod road_presets;
use road_presets::{
    preset_profile,
    preset_id_for_hotkey,
    road_presets,
    RoadPresetId,
};

mod road_geometry;
use road_geometry::{
    cubic_point,
    cubic_tangent,
    fit_arc_from_tangent,
    fit_turn_arc,
    lane_edges_with_active_lanes_at_length,
    minimum_turn_radius,
    TurnArc,
};

fn window_conf() -> Conf {
    Conf {
        window_title: "RoadForge".to_owned(),
        window_width: 1920,
        window_height: 1080,
        fullscreen: true,
        window_resizable: true,
        high_dpi: true,
        sample_count: 4,
        ..Default::default()
    }
}

#[cfg(test)]
mod road_join_tests {
    use super::*;

    #[test]
    fn endpoint_to_endpoint_stays_collinear() {
        let start = vec2(0.0, 0.0);
        let end = vec2(100.0, 0.0);
        let road = RoadSegment {
            start,
            end,
            kind: RoadKind::Straight,
            control_start: start,
            control_end: end,
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        };
        assert!((cubic_point(&road, 0.5).y - 0.0).abs() < 0.001);
    }

    #[test]
    fn curved_join_keeps_cubic_endpoints() {
        let road = RoadSegment {
            start: vec2(0.0, 0.0),
            end: vec2(100.0, 100.0),
            kind: RoadKind::Curved,
            control_start: vec2(70.0, 0.0),
            control_end: vec2(100.0, 30.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        };
        assert_eq!(cubic_point(&road, 0.0), road.start);
        assert_eq!(cubic_point(&road, 1.0), road.end);
    }

    #[test]
    fn cubic_tangent_at_straight_join_is_parallel() {
        let road = RoadSegment {
            start: vec2(0.0, 0.0),
            end: vec2(100.0, 0.0),
            kind: RoadKind::Straight,
            control_start: vec2(0.0, 0.0),
            control_end: vec2(100.0, 0.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        };
        assert!((cubic_tangent(&road, 0.0).x - 1.0).abs() < 0.001);
        assert!((cubic_tangent(&road, 1.0).x - 1.0).abs() < 0.001);
    }

    #[test]
    fn snapped_start_endpoint_tangent_points_outward() {
        let snap = RoadSnap {
            point: vec2(0.0, 0.0),
            tangent: vec2(-1.0, 0.0),
            kind: RoadSnapKind::Endpoint,
        };
        assert_eq!(
            curve_tangent_for_snap(snap, vec2(0.0, 1.0)),
            vec2(-1.0, 0.0)
        );
    }

    #[test]
    fn middle_snap_selects_the_side_of_the_drawn_connection() {
        let snap = RoadSnap {
            point: vec2(0.0, 0.0),
            tangent: vec2(1.0, 0.0),
            kind: RoadSnapKind::Middle,
        };
        assert!(curve_tangent_for_snap(snap, vec2(0.0, -100.0)).y < 0.0);
        assert!(curve_tangent_for_snap(snap, vec2(0.0, 100.0)).y > 0.0);
    }

    #[test]
    fn endpoint_snap_reverses_tangent_at_road_start() {
        let road = RoadSegment::straight(vec2(0.0, 0.0), vec2(100.0, 0.0));
        let snap = snap_to_road_network(vec2(0.0, 0.0), &[road])
            .expect("road start should be snap-enabled");
        assert_eq!(snap.tangent, vec2(-1.0, 0.0));
        assert_eq!(
            curve_tangent_for_snap(snap, vec2(-100.0, 0.0)),
            vec2(-1.0, 0.0)
        );
        assert_eq!(
            curve_tangent_for_snap(snap, vec2(100.0, 0.0)),
            vec2(1.0, 0.0)
        );
    }

    #[test]
    fn long_curves_keep_tangent_influence_across_their_length() {
        let road = curved_segment_with_tangents(
            vec2(0.0, 0.0),
            vec2(1000.0, 0.0),
            Some(RoadSnap {
                point: vec2(0.0, 0.0),
                tangent: vec2(0.0, 1.0),
                kind: RoadSnapKind::Endpoint,
            }),
            None,
        );

        assert_eq!(road.kind, RoadKind::CircularArc);
        assert!((road.arc_radius - 500.0).abs() < 0.001);
        assert!(cubic_point(&road, 0.5).y > 490.0);
    }

    #[test]
    fn curve_with_only_end_snap_builds_arc_backwards() {
        let road = curved_segment_with_tangents(
            vec2(0.0, 0.0),
            vec2(100.0, 0.0),
            None,
            Some(RoadSnap {
                point: vec2(100.0, 0.0),
                tangent: vec2(0.0, -1.0),
                kind: RoadSnapKind::Endpoint,
            }),
        );

        assert_eq!(road.kind, RoadKind::CircularArc);
        assert!(cubic_point(&road, 0.0).distance(road.start) < 0.001);
        assert!(cubic_point(&road, 1.0).distance(road.end) < 0.001);
        assert!(cubic_tangent(&road, 1.0).dot(vec2(0.0, -1.0)) > 0.999);
    }

    #[test]
    fn junction_arms_follow_the_roads_at_a_t_junction() {
        let roads = vec![
            RoadSegment::straight(vec2(-200.0, 0.0), vec2(200.0, 0.0)),
            RoadSegment::straight(vec2(0.0, 0.0), vec2(0.0, 200.0)),
        ];
        let node = RoadNode {
            position: vec2(0.0, 0.0),
            kind: road_network::RoadNodeKind::T,
            directions: [
                vec2(1.0, 0.0),
                vec2(0.0, 1.0),
                vec2(-1.0, 0.0),
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
            ],
            direction_count: 3,
        };

        let arms = junction_arms(&node, &roads);
        assert_eq!(arms.len(), 3);
        assert!(arms.iter().any(|arm| arm.dir.dot(vec2(1.0, 0.0)) > 0.99));
        assert!(arms.iter().any(|arm| arm.dir.dot(vec2(0.0, 1.0)) > 0.99));
        assert!(arms.iter().any(|arm| arm.dir.dot(vec2(-1.0, 0.0)) > 0.99));
    }

    #[test]
    fn junction_arms_include_all_five_node_directions() {
        let roads: Vec<_> = (0..5)
            .map(|i| {
                let angle = i as f32 * std::f32::consts::TAU / 5.0;
                RoadSegment::straight(Vec2::ZERO, vec2(angle.cos(), angle.sin()) * 2000.0)
            })
            .collect();
        let links: Vec<_> = roads
            .iter()
            .map(|road| RoadLink {
                start: road.start,
                end: road.end,
            })
            .collect();
        let node = rebuild_road_nodes(&links, &[], ROAD_SNAP_RADIUS)
            .into_iter()
            .find(|node| node.direction_count == 5)
            .expect("five-way node should retain each direction");

        let arms = junction_arms(&node, &roads);
        assert_eq!(arms.len(), 5);
        let junction = build_junction(arms, JUNCTION_CORNER_RADIUS).unwrap();
        assert_eq!(junction.corners.iter().flatten().count(), 5);
    }

    #[test]
    fn junction_arms_use_curve_tangents_instead_of_endpoint_chords() {
        let roads = vec![
            RoadSegment::circular_arc(
                vec2(0.0, 0.0),
                vec2(100.0, -100.0),
                vec2(100.0, 0.0),
                100.0,
                std::f32::consts::PI,
                std::f32::consts::FRAC_PI_2,
            ),
            RoadSegment::straight(vec2(0.0, 0.0), vec2(200.0, 0.0)),
            RoadSegment::straight(vec2(0.0, 0.0), vec2(0.0, 200.0)),
        ];
        let node = RoadNode {
            position: vec2(0.0, 0.0),
            kind: road_network::RoadNodeKind::T,
            directions: [
                vec2(1.0, -1.0).normalize(),
                vec2(1.0, 0.0),
                vec2(0.0, 1.0),
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
            ],
            direction_count: 3,
        };

        let arms = junction_arms(&node, &roads);
        assert_eq!(arms.len(), 3);
        assert!(arms.iter().any(|arm| arm.dir.dot(vec2(0.0, -1.0)) > 0.99));
    }

    #[test]
    fn collinear_roads_with_different_lane_profiles_remain_separate() {
        let existing = RoadSegment::straight(vec2(0.0, 0.0), vec2(100.0, 0.0));
        let mut new_road = RoadSegment::straight(vec2(100.0, 0.0), vec2(200.0, 0.0));
        new_road.profile = preset_profile(RoadPresetId::TwoLanes);
        let mut roads = vec![existing];

        merge_collinear_segment(&mut roads, new_road);

        assert_eq!(roads.len(), 2);
        assert_eq!(roads[0].profile.lanes.len(), 4);
        assert_eq!(roads[1].profile.lanes.len(), 2);
    }

    #[test]
    fn four_to_two_connection_tapers_outer_lanes_not_inner_lanes() {
        let mut road = RoadSegment::straight(vec2(0.0, 0.0), vec2(200.0, 0.0));
        road.profile = preset_profile(RoadPresetId::FourLanes);
        let narrow = preset_profile(RoadPresetId::TwoLanes);
        let tapered = lane_taper_profile(&road.profile, narrow.lanes.len(), 200.0, false);

        assert_eq!(tapered.lanes.len(), 4);
        assert!(tapered.lanes[0].end < 1.0);
        assert!(tapered.lanes[3].end < 1.0);
        assert_eq!(tapered.lanes[1].start, 0.0);
        assert_eq!(tapered.lanes[1].end, 1.0);
        assert_eq!(tapered.lanes[2].start, 0.0);
        assert_eq!(tapered.lanes[2].end, 1.0);
    }

    #[test]
    fn collinear_roads_always_remain_separate_drawn_pieces() {
        let existing = RoadSegment::straight(vec2(0.0, 0.0), vec2(100.0, 0.0));
        let new_road = RoadSegment::straight(vec2(100.0, 0.0), vec2(200.0, 0.0));
        let mut roads = vec![existing];

        merge_collinear_segment(&mut roads, new_road);

        assert_eq!(roads.len(), 2);
        assert_eq!(roads[0].start, vec2(0.0, 0.0));
        assert_eq!(roads[1].start, vec2(100.0, 0.0));
    }

    #[test]
    fn collinear_roads_with_two_and_four_lanes_remain_separate_in_reverse() {
        let mut existing = RoadSegment::straight(vec2(0.0, 0.0), vec2(100.0, 0.0));
        existing.profile = preset_profile(RoadPresetId::TwoLanes);
        let new_road = RoadSegment::straight(vec2(100.0, 0.0), vec2(200.0, 0.0));
        let mut roads = vec![existing];

        merge_collinear_segment(&mut roads, new_road);

        assert_eq!(roads.len(), 2);
        assert_eq!(roads[0].profile.lanes.len(), 2);
        assert_eq!(roads[1].profile.lanes.len(), 4);
    }

    #[test]
    fn one_lane_roads_never_create_lane_taper() {
        let mut existing = RoadSegment::straight(vec2(0.0, 0.0), vec2(100.0, 0.0));
        existing.profile = preset_profile(RoadPresetId::OneLane);
        let new_road = RoadSegment::straight(vec2(100.0, 0.0), vec2(200.0, 0.0));
        let mut roads = vec![existing];

        merge_collinear_segment(&mut roads, new_road);

        assert_eq!(roads.len(), 2);
        assert_eq!(roads[0].profile.lanes.len(), 1);
        assert_eq!(roads[1].profile.lanes.len(), 4);
        assert!(roads.iter().all(|road| road.profile.lanes.iter().all(|lane| {
            lane.start == 0.0 && lane.end == 1.0
        })));
    }

}

#[derive(Clone, Copy, PartialEq)]
enum Screen {
    MainMenu,
    Settings,
    Game,
    Paused,
}

struct Settings {
    show_fps: bool,
    ui_scale: f32,
}

#[derive(Clone, Copy, PartialEq)]
enum ToolMode {
    Road,
    Eraser,
}

const ROAD_SNAP_RADIUS: f32 = 24.0;
const ROAD_MIDDLE_SNAP_RADIUS: f32 = 18.0;
const ROAD_END_TRIGGER_RADIUS: f32 = 15.0;

#[derive(Clone, Copy)]
struct RoadIntersection {
    position: Vec2,
}

fn point_in_rect(point: Vec2, x: f32, y: f32, w: f32, h: f32) -> bool {
    point.x >= x && point.x <= x + w && point.y >= y && point.y <= y + h
}

fn draw_button(
    text: &str,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    enabled: bool,
    font: Option<&Font>,
    font_scale: f32,
) -> bool {
    let mouse = Vec2::from(mouse_position());
    let hovered = enabled && point_in_rect(mouse, x, y, w, h);

    let base = if !enabled {
        Color::new(0.15, 0.17, 0.19, 1.0)
    } else if hovered {
        Color::new(0.20, 0.36, 0.45, 1.0)
    } else {
        Color::new(0.13, 0.16, 0.19, 1.0)
    };

    draw_rectangle(x + 2.0, y + 4.0, w, h, Color::new(0.03, 0.04, 0.05, 0.45));
    draw_rectangle(x, y, w, h, base);
    draw_rectangle_lines(
        x,
        y,
        w,
        h,
        2.0,
        if !enabled {
            Color::new(0.24, 0.26, 0.28, 1.0)
        } else if hovered {
            Color::new(0.45, 0.72, 0.82, 1.0)
        } else {
            Color::new(0.29, 0.33, 0.36, 1.0)
        },
    );

    let font_size = (24.0 * font_scale) as u16;
    let text_width = measure_text(text, font, font_size, 1.0).width;
    draw_text_ex(
        text,
        x + (w - text_width) / 2.0,
        y + h / 2.0 + font_size as f32 * 0.34,
        TextParams {
            font,
            font_size,
            font_scale: 1.0,
            color: if enabled { WHITE } else { Color::new(0.45, 0.47, 0.49, 1.0) },
            ..Default::default()
        },
    );

    hovered && is_mouse_button_pressed(MouseButton::Left)
}

fn draw_bottom_toolbar(
    mouse: Vec2,
    tool_mode: ToolMode,
    ui_font: &Font,
    selected_preset: RoadPresetId,
    preset_icons: &[Option<Texture2D>; 4],
    eraser_icon: &Option<Texture2D>,
) -> (ToolMode, RoadPresetId) {
    let toolbar_w = screen_width().min(1040.0);
    let toolbar_h = 64.0;
    let toolbar_x = screen_width() * 0.5 - toolbar_w * 0.5;
    let tray_y = screen_height();
    let toolbar_y = tray_y - toolbar_h - 8.0;
    let tile_w = 64.0;
    let tile_h = 46.0;
    let tile_y = toolbar_y + 6.0;
    let road_x = toolbar_x + 12.0;
    let eraser_x = road_x + tile_w + 8.0;
    let preset_x = eraser_x + tile_w + 12.0;

    draw_rectangle(
        toolbar_x,
        toolbar_y,
        toolbar_w,
        toolbar_h,
        Color::new(0.075, 0.085, 0.105, 0.98),
    );
    draw_rectangle_lines(
        toolbar_x,
        toolbar_y,
        toolbar_w,
        toolbar_h,
        1.0,
        Color::new(0.25, 0.29, 0.34, 1.0),
    );

    let road_hovered = point_in_rect(mouse, road_x, tile_y, tile_w, tile_h);
    let eraser_hovered = point_in_rect(mouse, eraser_x, tile_y, tile_w, tile_h);
    let mut selected = selected_preset;
    for (preset_index, preset) in road_presets().iter().enumerate() {
        let button_x = preset_x + preset_index as f32 * 48.0;
        let hovered = point_in_rect(mouse, button_x, tile_y, 42.0, tile_h);
        let is_selected =
            selected_preset == preset.id;
        draw_rectangle(
            button_x,
            tile_y,
            42.0,
            tile_h,
            if is_selected {
                Color::new(0.16, 0.36, 0.46, 1.0)
            } else if hovered {
                Color::new(0.13, 0.16, 0.19, 1.0)
            } else {
                Color::new(0.09, 0.11, 0.14, 1.0)
            },
        );
        draw_rectangle_lines(
            button_x,
            tile_y,
            42.0,
            tile_h,
            1.0,
            if is_selected { SKYBLUE } else { GRAY },
        );

        let icon = match preset.id {
            RoadPresetId::OneLane => preset_icons[0].clone(),
            RoadPresetId::TwoLanes => preset_icons[1].clone(),
            RoadPresetId::FourLanes => preset_icons[2].clone(),
            RoadPresetId::SixLanes => preset_icons[3].clone(),
            RoadPresetId::OnePlusTwo | RoadPresetId::TwoPlusOne => None,
        };
        if let Some(icon) = icon {
            draw_texture_ex(
                &icon,
                button_x + 5.0,
                tile_y + 3.0,
                WHITE,
                DrawTextureParams {
                    dest_size: Some(vec2(32.0, 32.0)),
                    ..Default::default()
                },
            );
        } else {
            let lane_width = 22.0 / preset.lanes.len().max(1) as f32;
            let lane_y = tile_y + 12.0;
            for lane_index in 0..preset.lanes.len() {
                let lane_x = button_x + 10.0 + lane_index as f32 * lane_width;
                draw_rectangle(
                    lane_x,
                    lane_y,
                    (lane_width - 1.0).max(2.0),
                    10.0,
                    Color::new(0.55, 0.58, 0.60, 1.0),
                );
            }
        }
        draw_text_ex(
            &format!("{} {}", preset.hotkey, preset.icon_label),
            button_x + 4.0,
            tile_y + 40.0,
            TextParams {
                font: Some(ui_font),
                font_size: 11,
                font_scale: 1.0,
                color: WHITE,
                ..Default::default()
            },
        );
        if hovered && is_mouse_button_pressed(MouseButton::Left) {
            selected = preset.id;
        }
    }

    draw_rectangle(
        road_x,
        tile_y,
        tile_w,
        tile_h,
        if tool_mode == ToolMode::Road {
            Color::new(0.16, 0.27, 0.35, 1.0)
        } else if road_hovered {
            Color::new(0.13, 0.16, 0.19, 1.0)
        } else {
            Color::new(0.09, 0.11, 0.14, 1.0)
        },
    );
    draw_rectangle_lines(
        road_x,
        tile_y,
        tile_w,
        tile_h,
        1.0,
        if tool_mode == ToolMode::Road { SKYBLUE } else { GRAY },
    );
    draw_line(
        road_x + 14.0,
        tile_y + 24.0,
        road_x + 50.0,
        tile_y + 24.0,
        12.0,
        Color::new(0.28, 0.30, 0.33, 1.0),
    );
    draw_line(
        road_x + 16.0,
        tile_y + 24.0,
        road_x + 48.0,
        tile_y + 24.0,
        1.5,
        YELLOW,
    );
    draw_text_ex(
        "Road",
        road_x + 18.0,
        tile_y + 42.0,
        TextParams {
            font: Some(ui_font),
            font_size: 12,
            font_scale: 1.0,
            color: WHITE,
            ..Default::default()
        },
    );

    draw_rectangle(
        eraser_x,
        tile_y,
        tile_w,
        tile_h,
        if tool_mode == ToolMode::Eraser {
            Color::new(0.16, 0.27, 0.35, 1.0)
        } else if eraser_hovered {
            Color::new(0.13, 0.16, 0.19, 1.0)
        } else {
            Color::new(0.09, 0.11, 0.14, 1.0)
        },
    );
    draw_rectangle_lines(
        eraser_x,
        tile_y,
        tile_w,
        tile_h,
        1.0,
        if tool_mode == ToolMode::Eraser { SKYBLUE } else { GRAY },
    );
    if let Some(icon) = eraser_icon {
        draw_texture_ex(
            icon,
            eraser_x + 13.0,
            tile_y + 2.0,
            WHITE,
            DrawTextureParams {
                dest_size: Some(vec2(38.0, 38.0)),
                ..Default::default()
            },
        );
    }
    draw_text_ex(
        "Erase",
        eraser_x + 16.0,
        tile_y + 42.0,
        TextParams {
            font: Some(ui_font),
            font_size: 12,
            font_scale: 1.0,
            color: WHITE,
            ..Default::default()
        },
    );

    let tool_mode = if road_hovered && is_mouse_button_pressed(MouseButton::Left) {
        ToolMode::Road
    } else if eraser_hovered && is_mouse_button_pressed(MouseButton::Left) {
        ToolMode::Eraser
    } else {
        tool_mode
    };
    (tool_mode, selected)
}

fn curved_segment_with_tangents(
    start: Vec2,
    end: Vec2,
    start_snap: Option<RoadSnap>,
    end_snap: Option<RoadSnap>,
) -> RoadSegment {
    let delta = end - start;
    let length = delta.length();
    if length < 0.1 {
        return RoadSegment::straight(start, end);
    }

    let chord = delta / length;
    let arc = match (start_snap, end_snap) {
        (Some(start_snap), None) => fit_arc_from_tangent(
            start,
            end,
            curve_tangent_for_snap(start_snap, chord),
        ),
        (None, Some(end_snap)) => fit_arc_from_tangent(
            end,
            start,
            -curve_tangent_for_snap(end_snap, chord),
        )
        .map(|arc| TurnArc {
            start_angle: arc.start_angle + arc.sweep,
            sweep: -arc.sweep,
            ..arc
        }),
        (Some(start_snap), Some(end_snap)) => {
            let start_direction = curve_tangent_for_snap(start_snap, chord);
            let end_direction = curve_tangent_for_snap(end_snap, chord);
            fit_turn_arc(start, end, start_direction, end_direction)
                .or_else(|| fit_arc_from_tangent(start, end, start_direction))
        }
        (None, None) => None,
    };

    if let Some(arc) = arc {
        RoadSegment::circular_arc(
            start,
            end,
            arc.center,
            arc.radius,
            arc.start_angle,
            arc.sweep,
        )
    } else {
        RoadSegment::straight(start, end)
    }
}

fn curve_tangent_for_snap(snap: RoadSnap, chord: Vec2) -> Vec2 {
    if snap.kind == RoadSnapKind::Endpoint {
        let tangent = snap.tangent.normalize_or_zero();
        return if tangent.dot(chord) < 0.0 {
            tangent * -1.0
        } else {
            tangent
        };
    }

    let tangent = snap.tangent.normalize_or_zero();
    let cross = tangent.x * chord.y - tangent.y * chord.x;
    let side_normal = Vec2::new(-tangent.y, tangent.x);
    if cross < -f32::EPSILON {
        side_normal * -1.0
    } else if cross > f32::EPSILON {
        side_normal
    } else {
        chord
    }
}

fn build_demo_network(cx: f32, cy: f32) -> (Vec<RoadSegment>, Vec<RoadIntersection>) {
    let roads = vec![
        RoadSegment {
            start: Vec2::new(cx - 520.0, cy - 170.0),
            end: Vec2::new(cx - 120.0, cy - 170.0),
            kind: RoadKind::Straight,
            control_start: Vec2::new(cx - 520.0, cy - 170.0),
            control_end: Vec2::new(cx - 120.0, cy - 170.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy - 170.0),
            end: Vec2::new(cx - 120.0, cy + 170.0),
            kind: RoadKind::Straight,
            control_start: Vec2::new(cx - 120.0, cy - 170.0),
            control_end: Vec2::new(cx - 120.0, cy + 170.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy - 170.0),
            end: Vec2::new(cx + 300.0, cy - 170.0),
            kind: RoadKind::Curved,
            control_start: Vec2::new(cx - 20.0, cy - 170.0),
            control_end: Vec2::new(cx + 200.0, cy - 170.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy - 170.0),
            end: Vec2::new(cx - 120.0, cy - 460.0),
            kind: RoadKind::Straight,
            control_start: Vec2::new(cx - 120.0, cy - 170.0),
            control_end: Vec2::new(cx - 120.0, cy - 460.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy + 170.0),
            end: Vec2::new(cx + 300.0, cy + 170.0),
            kind: RoadKind::Straight,
            control_start: Vec2::new(cx - 120.0, cy + 170.0),
            control_end: Vec2::new(cx + 300.0, cy + 170.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy + 170.0),
            end: Vec2::new(cx - 120.0, cy + 470.0),
            kind: RoadKind::Straight,
            control_start: Vec2::new(cx - 120.0, cy + 170.0),
            control_end: Vec2::new(cx - 120.0, cy + 470.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
        RoadSegment {
            start: Vec2::new(cx - 120.0, cy + 170.0),
            end: Vec2::new(cx + 330.0, cy + 330.0),
            kind: RoadKind::Curved,
            control_start: Vec2::new(cx + 20.0, cy + 170.0),
            control_end: Vec2::new(cx + 300.0, cy + 330.0),
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        },
    ];
    let intersections = vec![
        RoadIntersection { position: Vec2::new(cx - 120.0, cy - 170.0) },
        RoadIntersection { position: Vec2::new(cx - 120.0, cy + 170.0) },
    ];
    (roads, intersections)
}

fn closest_point_on_segment(point: Vec2, segment: &RoadSegment) -> Option<Vec2> {
    if matches!(segment.kind, RoadKind::Curved | RoadKind::CircularArc) {
        let mut closest = segment.start;
        let mut closest_distance = point.distance(closest);
        for step in 1..=40 {
            let t = step as f32 / 40.0;
            let sample = cubic_point(segment, t);
            let distance = point.distance(sample);
            if distance < closest_distance {
                closest = sample;
                closest_distance = distance;
            }
        }
        Some(closest)
    } else {
        let segment_x = segment.end.x - segment.start.x;
        let segment_y = segment.end.y - segment.start.y;
        let length_squared = segment_x * segment_x + segment_y * segment_y;
        if length_squared < 0.0001 {
            return Some(segment.start);
        }
        let t = ((point.x - segment.start.x) * segment_x
            + (point.y - segment.start.y) * segment_y)
            / length_squared;
        let t = t.clamp(0.0, 1.0);
        Some(Vec2::new(
            segment.start.x + segment_x * t,
            segment.start.y + segment_y * t,
        ))
    }
}

#[derive(Clone, Copy)]
struct RoadSnap {
    point: Vec2,
    tangent: Vec2,
    kind: RoadSnapKind,
}

#[derive(Clone, Copy, PartialEq)]
enum RoadSnapKind {
    Endpoint,
    Middle,
}

fn snap_to_road_network(point: Vec2, roads: &[RoadSegment]) -> Option<RoadSnap> {
    let mut closest: Option<RoadSnap> = None;
    let mut closest_distance = ROAD_SNAP_RADIUS;

    for road in roads {
        if point.distance(road.start) <= ROAD_END_TRIGGER_RADIUS
            && point.distance(road.start) < closest_distance
        {
            closest = Some(RoadSnap {
                point: road.start,
                tangent: cubic_tangent(road, 0.0) * -1.0,
                kind: RoadSnapKind::Endpoint,
            });
            closest_distance = point.distance(road.start);
        }
        if point.distance(road.end) <= ROAD_END_TRIGGER_RADIUS
            && point.distance(road.end) < closest_distance
        {
            closest = Some(RoadSnap {
                point: road.end,
                tangent: cubic_tangent(road, 1.0),
                kind: RoadSnapKind::Endpoint,
            });
            closest_distance = point.distance(road.end);
        }
        if let Some(middle) = closest_point_on_segment(point, road) {
            let middle_distance = point.distance(middle);
            if middle_distance <= ROAD_MIDDLE_SNAP_RADIUS
                && middle_distance < closest_distance
                && middle.distance(road.start) > ROAD_END_TRIGGER_RADIUS
                && middle.distance(road.end) > ROAD_END_TRIGGER_RADIUS
            {
                let mut nearest_t = 0.5f32;
                let mut nearest_distance = f32::MAX;
                for step in 0..=40 {
                    let t = step as f32 / 40.0;
                    let distance = cubic_point(road, t).distance(middle);
                    if distance < nearest_distance {
                        nearest_distance = distance;
                        nearest_t = t;
                    }
                }
                closest = Some(RoadSnap {
                    point: middle,
                    tangent: cubic_tangent(road, nearest_t),
                    kind: RoadSnapKind::Middle,
                });
                closest_distance = middle_distance;
            }
        }
    }

    closest
}

fn road_arc_length_to_t(segment: &RoadSegment, end_t: f32) -> f32 {
    let end_t = end_t.clamp(0.0, 1.0);
    let mut previous_t = 0.0;
    let mut previous = cubic_point(segment, 0.0);
    let mut length = 0.0;
    for step in 1..=64 {
        let t = (step as f32 / 64.0).min(end_t);
        if t <= previous_t {
            break;
        }
        let point = cubic_point(segment, t);
        length += previous.distance(point);
        previous = point;
        previous_t = t;
        if t >= end_t {
            break;
        }
    }
    length
}

fn junction_arms(node: &RoadNode, roads: &[RoadSegment]) -> Vec<JunctionArm> {
    let node_directions = node
        .directions
        .iter()
        .take(node.direction_count)
        .map(|direction| direction.normalize_or_zero())
        .filter(|direction| *direction != Vec2::ZERO)
        .collect::<Vec<_>>();
    let mut candidates = Vec::<(f32, f32, JunctionArm)>::new();
    for (road_index, road) in roads.iter().enumerate() {
        let mut nearest_t = 0.0f32;
        let mut nearest = f32::MAX;
        for step in 0..=40 {
            let t = step as f32 / 40.0;
            let distance = cubic_point(road, t).distance(node.position);
            if distance < nearest {
                nearest = distance;
                nearest_t = t;
            }
        }
        if nearest > ROAD_SNAP_RADIUS * 1.5 {
            continue;
        }

        let total_length = road_arc_length_to_t(road, 1.0).max(1.0);
        let distance_along = road_arc_length_to_t(road, nearest_t);
        let active_lane_edges = lane_edges_with_active_lanes_at_length(
            &road.profile,
            distance_along / total_length,
            total_length,
        );
        let (Some(first), Some(last)) = (active_lane_edges.first(), active_lane_edges.last()) else {
            continue;
        };

        let start_distance = node.position.distance(road.start);
        let end_distance = node.position.distance(road.end);
        let directions = if start_distance <= ROAD_SNAP_RADIUS
            && start_distance <= end_distance
        {
            vec![(cubic_tangent(road, 0.0), road.end, true)]
        } else if end_distance <= ROAD_SNAP_RADIUS {
            vec![(-cubic_tangent(road, 1.0), road.start, false)]
        } else {
            let tangent = cubic_tangent(road, nearest_t);
            vec![(tangent, road.end, true), (-tangent, road.start, false)]
        };

        for (direction, far, forward) in directions {
            let direction = direction.normalize_or_zero();
            if direction == Vec2::ZERO {
                continue;
            }
            let (pos, neg) = if forward {
                (last.2, first.1)
            } else {
                (-first.1, -last.2)
            };
            let arm = JunctionArm {
                dir: direction,
                pos,
                neg,
                max_cut: (node.position.distance(far) * 0.5).max(1.0),
                stop_line_offsets: inbound_lane_offsets(&active_lane_edges, forward),
                source: Some(JunctionArmSource {
                    road_index,
                    distance_along,
                    total_length,
                    follows_segment: forward,
                }),
            };
            let alignment = node_directions
                .iter()
                .map(|node_direction| node_direction.dot(direction).abs())
                .fold(0.0_f32, f32::max);
            if let Some((distance, existing_alignment, existing)) = candidates
                .iter_mut()
                .find(|(_, _, existing)| existing.dir.dot(direction) > 0.995)
            {
                if nearest < *distance
                    || (nearest == *distance && alignment > *existing_alignment)
                {
                    *distance = nearest;
                    *existing_alignment = alignment;
                    *existing = arm;
                }
            } else {
                candidates.push((nearest, alignment, arm));
            }
        }
    }
    candidates
        .into_iter()
        .map(|(_, _, arm)| arm)
        .collect()
}

fn merge_snap_point(mut point: Vec2, roads: &[RoadSegment]) -> Vec2 {
    if let Some(snap) = snap_to_road_network(point, roads) {
        point = snap.point;
    }
    point
}

fn align_straight_preview(
    start: Vec2,
    current: Vec2,
    roads: &[RoadSegment],
) -> RoadSegment {
    let aligned_start = snap_to_road_network(start, roads)
        .map_or(start, |snap| snap.point);
    let end_snap = snap_to_road_network(current, roads);
    let mut aligned_end = end_snap.map_or(current, |snap| snap.point);

    if let Some(end) = end_snap {
        let raw = aligned_end - aligned_start;
        let raw_length = raw.length();
        if raw_length > 0.1 {
            let raw_unit = raw / raw_length;
            if raw_unit.dot(end.tangent).abs() >= 0.70 {
                let projected_length = raw.dot(end.tangent);
                aligned_end = aligned_start + end.tangent * projected_length;
            }
        }
    } else if let Some(start_snap) = snap_to_road_network(aligned_start, roads) {
        let raw = aligned_end - aligned_start;
        let raw_length = raw.length();
        if raw_length > 0.1
            && start_snap.kind == RoadSnapKind::Endpoint
            && (raw / raw_length).dot(start_snap.tangent).abs() >= 0.70
        {
            let projected_length = raw.dot(start_snap.tangent);
            aligned_end = aligned_start + start_snap.tangent * projected_length;
        }
    }

    RoadSegment::straight(aligned_start, aligned_end)
}

fn lane_taper_profile(
    full_profile: &RoadProfile,
    narrow_lane_count: usize,
    segment_length: f32,
    taper_at_start: bool,
) -> RoadProfile {
    let full_lane_count = full_profile.lanes.len();
    if full_lane_count <= 1
        || narrow_lane_count <= 1
        || narrow_lane_count >= full_lane_count
    {
        return full_profile.clone();
    }

    let backward_count = full_profile
        .lanes
        .iter()
        .filter(|lane| lane.direction == LaneDirection::Backward)
        .count();
    let forward_count = full_lane_count - backward_count;
    let narrow_profile = if narrow_lane_count <= backward_count {
        None
    } else {
        Some(narrow_lane_count)
    };
    let _ = narrow_profile;

    let backward_narrow_count = full_profile
        .lanes
        .iter()
        .take(backward_count)
        .filter(|lane| lane.direction == LaneDirection::Backward)
        .count()
        .min(narrow_lane_count / 2);
    let forward_narrow_count = narrow_lane_count.saturating_sub(backward_narrow_count);
    let backward_extra_count = backward_count.saturating_sub(backward_narrow_count);
    let forward_extra_count = forward_count.saturating_sub(forward_narrow_count);
    let taper_fraction = (24.0 / segment_length.max(f32::EPSILON)).clamp(0.05, 0.65);
    let mut lanes = full_profile.lanes.clone();

    for lane in lanes.iter_mut().take(backward_extra_count) {
        lane.start = if taper_at_start {
            taper_fraction.clamp(0.05, 0.65)
        } else {
            0.0
        };
        lane.end = if taper_at_start {
            1.0
        } else {
            (1.0 - taper_fraction).clamp(0.35, 0.95)
        };
    }

    let forward_start = full_lane_count.saturating_sub(forward_extra_count);
    for lane in lanes.iter_mut().skip(forward_start) {
        lane.start = if taper_at_start {
            taper_fraction.clamp(0.05, 0.65)
        } else {
            0.0
        };
        lane.end = if taper_at_start {
            1.0
        } else {
            (1.0 - taper_fraction).clamp(0.35, 0.95)
        };
    }

    RoadProfile {
        width: lanes.iter().map(|lane| lane.width).sum(),
        lanes,
    }
}

fn preview_lane_taper(preview: &RoadSegment, roads: &[RoadSegment]) -> RoadSegment {
    let mut tapered_preview = preview.clone();
    if preview.profile.lanes.len() <= 1 {
        return tapered_preview;
    }

    for road in roads {
        if road.profile.lanes.len() <= 1 {
            continue;
        }
        if road.profile.lanes.len() == preview.profile.lanes.len() {
            continue;
        }

        let connected_to_start = preview.start.distance(road.start) <= ROAD_MIDDLE_SNAP_RADIUS
            || preview.start.distance(road.end) <= ROAD_MIDDLE_SNAP_RADIUS;
        let connected_to_end = preview.end.distance(road.start) <= ROAD_MIDDLE_SNAP_RADIUS
            || preview.end.distance(road.end) <= ROAD_MIDDLE_SNAP_RADIUS;

        if preview.profile.lanes.len() > road.profile.lanes.len() {
            if connected_to_start {
                let length = preview.end.distance(preview.start);
                tapered_preview.profile = lane_taper_profile(
                    &preview.profile,
                    road.profile.lanes.len(),
                    length,
                    true,
                );
            } else if connected_to_end {
                let length = preview.end.distance(preview.start);
                tapered_preview.profile = lane_taper_profile(
                    &preview.profile,
                    road.profile.lanes.len(),
                    length,
                    false,
                );
            }
        }
    }

    tapered_preview
}

fn apply_lane_taper_at_connection(roads: &mut [RoadSegment], segment: &mut RoadSegment) {
    if segment.profile.lanes.len() <= 1 {
        return;
    }

    for road in roads.iter_mut() {
        if road.profile.lanes.len() <= 1
            || road.profile.lanes.len() == segment.profile.lanes.len()
        {
            continue;
        }

        let connected_to_segment_start = segment.start.distance(road.start) <= ROAD_MIDDLE_SNAP_RADIUS
            || segment.start.distance(road.end) <= ROAD_MIDDLE_SNAP_RADIUS;
        let connected_to_segment_end = segment.end.distance(road.start) <= ROAD_MIDDLE_SNAP_RADIUS
            || segment.end.distance(road.end) <= ROAD_MIDDLE_SNAP_RADIUS;

        if road.profile.lanes.len() > segment.profile.lanes.len() {
            if connected_to_segment_start {
                let length = road.end.distance(road.start);
                road.profile = lane_taper_profile(
                    &road.profile,
                    segment.profile.lanes.len(),
                    length,
                    true,
                );
            } else if connected_to_segment_end {
                let length = road.end.distance(road.start);
                road.profile = lane_taper_profile(
                    &road.profile,
                    segment.profile.lanes.len(),
                    length,
                    false,
                );
            }
        } else if segment.profile.lanes.len() > road.profile.lanes.len() {
            if connected_to_segment_start {
                let length = segment.end.distance(segment.start);
                segment.profile = lane_taper_profile(
                    &segment.profile,
                    road.profile.lanes.len(),
                    length,
                    true,
                );
            } else if connected_to_segment_end {
                let length = segment.end.distance(segment.start);
                segment.profile = lane_taper_profile(
                    &segment.profile,
                    road.profile.lanes.len(),
                    length,
                    false,
                );
            }
        }
    }
}

fn merge_collinear_segment(roads: &mut Vec<RoadSegment>, segment: RoadSegment) {
    roads.push(segment);
}

fn segments_cross(a: &RoadSegment, b: &RoadSegment) -> Option<Vec2> {
    let mut closest: Option<(f32, Vec2)> = None;
    for i in 0..=40 {
        let t_a = i as f32 / 40.0;
        let point_a = cubic_point(a, t_a);
        for j in 0..=40 {
            let t_b = j as f32 / 40.0;
            let point_b = cubic_point(b, t_b);
            let distance = point_a.distance(point_b);
            if distance <= 10.0
                && closest
                    .as_ref()
                    .map_or(true, |(closest_distance, _)| distance < *closest_distance)
            {
                closest = Some((distance, Vec2::new(
                    (point_a.x + point_b.x) * 0.5,
                    (point_a.y + point_b.y) * 0.5,
                )));
            }
        }
    }
    closest.map(|(_, point)| point)
}

fn snap_segment_to_network(
    segment: RoadSegment,
    roads: &[RoadSegment],
    intersections: &[RoadIntersection],
) -> (RoadSegment, Vec<Vec2>) {
    let mut found = Vec::new();
    if segment.start == segment.end {
        return (segment, found);
    }

    for road in roads {
        if segment.start.distance(road.start) < 36.0
            || segment.start.distance(road.end) < 36.0
            || segment.end.distance(road.start) < 36.0
            || segment.end.distance(road.end) < 36.0
        {
            continue;
        }
        if let Some(point) = segments_cross(&segment, road) {
            let is_already_present = intersections
                .iter()
                .any(|intersection| intersection.position.distance(point) < 1.0);
            if !is_already_present {
                found.push(point);
            }
        }
    }

    (segment, found)
}

fn erase_roads_at(roads: &mut Vec<RoadSegment>, intersections: &mut Vec<RoadIntersection>, point: Vec2) {
    roads.retain(|road| {
        let distance = if let Some(closest) = closest_point_on_segment(point, road) {
            point.distance(closest)
        } else {
            f32::MAX
        };
        distance > 32.0
    });

    intersections.retain(|intersection| intersection.position.distance(point) > 32.0);
}

fn draw_road_connectors(roads: &[RoadSegment], mouse: Vec2) {
    let mut marker: Option<Vec2> = snap_to_road_network(mouse, roads).map(|snap| snap.point);
    if let Some(point) = marker.take() {
        draw_circle_lines(point.x, point.y, 8.0, 1.5,
            Color::new(0.37, 0.82, 1.0, 0.90));
    }
}

struct RoadMeshCacheEntry {
    key: u64,
    mesh: Mesh,
}

fn draw_cached_road_segment(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
    cache: &mut Vec<RoadMeshCacheEntry>,
    cache_state: &mut RoadRenderCacheState,
) {
    let key = road_render_key(segment);
    if let Some(entry) = cache.iter().find(|entry| entry.key == key) {
        draw_mesh(&entry.mesh);
        return;
    }
    let _ = cache_state.should_rebuild(key);

    if let Some(mesh) = build_solid_road_mesh(segment, config) {
        draw_mesh(&mesh);
        cache.push(RoadMeshCacheEntry { key, mesh });
    }
}

fn draw_cached_road_markings(
    segment: &RoadSegment,
    config: &RoadRenderConfig,
    clips: &[RoadMarkingClip],
    cache: &mut Vec<RoadMeshCacheEntry>,
    cache_state: &mut RoadRenderCacheState,
) {
    let key = road_markings_render_key(segment, clips);
    if let Some(entry) = cache.iter().find(|entry| entry.key == key) {
        draw_mesh(&entry.mesh);
        return;
    }
    let _ = cache_state.should_rebuild(key);

    if let Some(mesh) = build_road_markings_mesh_with_clips(segment, config, clips) {
        draw_mesh(&mesh);
        cache.push(RoadMeshCacheEntry { key, mesh });
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let ui_font = load_ttf_font("assets/fonts/RoadForge-UI.ttf")
        .await
        .expect("Failed to load RoadForge UI font");
    let logo_font = load_ttf_font("assets/fonts/RoadForge-Logo.otf")
        .await
        .expect("Failed to load RoadForge logo font");
    let english_font = load_ttf_font("assets/fonts/RoadForge-English.ttf")
        .await
        .expect("Failed to load RoadForge English font");
    let preset_icons = [
        load_texture("assets/icons/road_1_lane.png").await.ok(),
        load_texture("assets/icons/road_2_lane.png").await.ok(),
        load_texture("assets/icons/road_4_lane.png").await.ok(),
        load_texture("assets/icons/road_6_lane.png").await.ok(),
    ];
    let eraser_icon = load_texture("assets/icons/erase_bulldozer.png").await.ok();
    let road_render_config = RoadRenderConfig::default();
    let mut road_mesh_cache = Vec::<RoadMeshCacheEntry>::new();
    let mut road_markings_cache = Vec::<RoadMeshCacheEntry>::new();
    let mut road_mesh_cache_state = RoadRenderCacheState::default();
    let mut road_markings_cache_state = RoadRenderCacheState::default();
    let mut screen = Screen::MainMenu;
    let mut settings = Settings {
        show_fps: true,
        ui_scale: 1.0,
    };
    let mut fullscreen = true;
    let mut should_exit = false;
    let mut roads: Vec<RoadSegment> = Vec::new();
    let mut intersections: Vec<RoadIntersection> = Vec::new();
    let mut road_start: Option<Vec2> = None;
    let mut tool_mode = ToolMode::Road;
    let mut selected_preset = RoadPresetId::FourLanes;
    let mut camera_zoom = 1.0f32;
    let mut camera_target = Vec2::new(0.0, 0.0);
    let mut pan_start: Option<(Vec2, Vec2)> = None;

    loop {
        let cx = screen_width() / 2.0;
        let cy = screen_height() / 2.0;

        if is_key_pressed(KeyCode::F11) {
            fullscreen = !fullscreen;
            set_fullscreen(fullscreen);
        }
        for (key, hotkey) in [
            (KeyCode::Key1, 1),
            (KeyCode::Key2, 2),
            (KeyCode::Key3, 3),
            (KeyCode::Key4, 4),
            (KeyCode::Key5, 5),
            (KeyCode::Key6, 6),
        ] {
            if is_key_pressed(key) {
                if let Some(preset_id) = preset_id_for_hotkey(hotkey) {
                    selected_preset = preset_id;
                }
            }
        }

        match screen {
            Screen::MainMenu => {
                clear_background(Color::new(0.055, 0.070, 0.085, 1.0));
                draw_rectangle(0.0, 0.0, screen_width(), screen_height(),
                    Color::new(0.08, 0.10, 0.12, 0.35));

                let title_size = (72.0 * settings.ui_scale) as u16;
                let title_width = measure_text("RoadForge", Some(&logo_font), title_size, 1.0).width;
                draw_text_ex("RoadForge", cx - title_width / 2.0, cy - 230.0,
                    TextParams {
                        font: Some(&logo_font),
                        font_size: title_size,
                        font_scale: 1.0,
                        color: Color::new(0.94, 0.96, 0.98, 1.0),
                        ..Default::default()
                    });
                draw_text_ex("Build. Connect. Keep the city moving.",
                    cx - 205.0, cy - 168.0,
                    TextParams {
                        font: Some(&english_font),
                        font_size: (20.0 * settings.ui_scale) as u16,
                        font_scale: 1.0,
                        color: Color::new(0.65, 0.69, 0.72, 1.0),
                        ..Default::default()
                    });

                let panel_w = 420.0;
                let panel_h = 390.0;
                draw_rectangle(cx - panel_w / 2.0 + 6.0, cy - 120.0 + 8.0,
                    panel_w, panel_h, Color::new(0.02, 0.03, 0.04, 0.48));
                draw_rectangle(cx - panel_w / 2.0, cy - 120.0, panel_w, panel_h,
                    Color::new(0.09, 0.11, 0.13, 0.92));
                draw_rectangle_lines(cx - panel_w / 2.0, cy - 120.0, panel_w, panel_h,
                    1.5, Color::new(0.25, 0.29, 0.32, 1.0));

                if draw_button("New Game", cx - 150.0, cy - 72.0, 300.0, 58.0, true,
                    Some(&english_font), settings.ui_scale) {
                    let demo = build_demo_network(0.0, 0.0);
                    roads = demo.0;
                    intersections = demo.1;
                    road_start = None;
                    screen = Screen::Game;
                }
                draw_button("Continue", cx - 150.0, cy + 2.0, 300.0, 58.0, false,
                    Some(&english_font), settings.ui_scale);
                if draw_button("Settings", cx - 150.0, cy + 76.0, 300.0, 58.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    screen = Screen::Settings;
                }
                if draw_button("Exit", cx - 150.0, cy + 150.0, 300.0, 58.0, true,
                    Some(&english_font), settings.ui_scale) {
                    should_exit = true;
                }
            }
            Screen::Settings => {
                clear_background(Color::new(0.055, 0.070, 0.085, 1.0));
                draw_text_ex("Settings", cx - 112.0, cy - 220.0,
                    TextParams {
                        font: Some(&ui_font),
                        font_size: (48.0 * settings.ui_scale) as u16,
                        font_scale: 1.0,
                        color: WHITE,
                        ..Default::default()
                    });

                let fps_text = if settings.show_fps { "Show FPS: ON" } else { "Show FPS: OFF" };
                if draw_button(fps_text, cx - 150.0, cy - 100.0, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    settings.show_fps = !settings.show_fps;
                }
                let scale_text = format!("UI scale: {:.1}", settings.ui_scale);
                if draw_button(&scale_text, cx - 150.0, cy - 30.0, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    settings.ui_scale = if settings.ui_scale >= 1.25 { 0.75 } else { settings.ui_scale + 0.25 };
                }
                if draw_button("Back", cx - 150.0, cy + 40.0, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    screen = Screen::MainMenu;
                }
            }
            Screen::Game => {
                if is_key_pressed(KeyCode::Escape) {
                    screen = Screen::Paused;
                }

                clear_background(Color::new(0.085, 0.105, 0.115, 1.0));

                let mut camera = Camera2D {
                    target: camera_target,
                    zoom: vec2(
                        2.0 / screen_width() * camera_zoom,
                        -2.0 / screen_height() * camera_zoom,
                    ),
                    offset: vec2(0.0, 0.0),
                    rotation: 0.0,
                    ..Default::default()
                };

                let screen_mouse = Vec2::from(mouse_position());
                let (_, wheel) = mouse_wheel();
                if wheel.abs() > f32::EPSILON {
                    let world_before = camera.screen_to_world(screen_mouse);
                    camera_zoom = (camera_zoom * if wheel > 0.0 { 1.12 } else { 1.0 / 1.12 })
                        .clamp(0.35, 4.0);
                    camera.zoom = vec2(
                        2.0 / screen_width() * camera_zoom,
                        -2.0 / screen_height() * camera_zoom,
                    );
                    let world_after = camera.screen_to_world(screen_mouse);
                    camera_target += world_before - world_after;
                    camera.target = camera_target;
                }

                if is_mouse_button_pressed(MouseButton::Middle) {
                    pan_start = Some((
                        camera.screen_to_world(screen_mouse),
                        camera_target,
                    ));
                }
                if is_mouse_button_down(MouseButton::Middle) {
                    if let Some((world_anchor, target_anchor)) = pan_start {
                        camera.target = target_anchor;
                        let world_now = camera.screen_to_world(screen_mouse);
                        camera_target = target_anchor - (world_now - world_anchor);
                        camera.target = camera_target;
                    }
                } else {
                    pan_start = None;
                }

                set_camera(&camera);
                set_default_camera();


                if settings.show_fps {
                    draw_rectangle(18.0, 18.0, 110.0, 36.0, Color::new(0.06, 0.08, 0.10, 0.72));
                    draw_text_ex(&format!("FPS {}", get_fps()), 34.0, 42.0,
                        TextParams {
                            font: Some(&ui_font),
                            font_size: 16,
                            font_scale: 1.0,
                            color: Color::new(0.62, 0.68, 0.71, 1.0),
                            ..Default::default()
                        });
                }

                let mouse_pos = mouse_position();
                let mouse = Vec2::new(mouse_pos.0, mouse_pos.1);
                let mouse_world = camera.screen_to_world(mouse);

                let network_links: Vec<RoadLink> = roads
                    .iter()
                    .map(|road| RoadLink {
                        start: road.start,
                        end: road.end,
                    })
                    .collect();
                let crossing_positions: Vec<Vec2> = intersections
                    .iter()
                    .map(|intersection| intersection.position)
                    .collect();
                let road_nodes = rebuild_road_nodes(
                    &network_links,
                    &crossing_positions,
                    ROAD_SNAP_RADIUS,
                );
                let mut road_marking_clips = vec![Vec::<RoadMarkingClip>::new(); roads.len()];
                let mut junctions = Vec::new();
                for node in &road_nodes {
                    if node.direction_count < 3
                        || node.kind == RoadNodeKind::Endpoint
                        || node.kind == RoadNodeKind::TwoWay
                    {
                        continue;
                    }
                    let arms = junction_arms(node, &roads);
                    if arms.len() < 3 {
                        continue;
                    }
                    if let Some(junction) = build_junction(arms, JUNCTION_CORNER_RADIUS) {
                        for (arm_index, arm) in junction.arms.iter().enumerate() {
                            let Some(source) = arm.source else {
                                continue;
                            };
                            let distance = junction.stop_line_distance(arm_index);
                            let (start_distance, end_distance) = if source.follows_segment {
                                (
                                    source.distance_along,
                                    source.distance_along + distance,
                                )
                            } else {
                                (
                                    source.distance_along - distance,
                                    source.distance_along,
                                )
                            };
                            let clip = RoadMarkingClip {
                                start_distance: start_distance.clamp(0.0, source.total_length),
                                end_distance: end_distance.clamp(0.0, source.total_length),
                            };
                            if clip.end_distance > clip.start_distance {
                                if let Some(road_clips) =
                                    road_marking_clips.get_mut(source.road_index)
                                {
                                    road_clips.push(clip);
                                }
                            }
                        }
                        junctions.push((node.position, junction));
                    }
                }
                set_camera(&camera);
                for (road_index, road) in roads.iter().enumerate() {
                    draw_cached_road_segment(
                        road,
                        &road_render_config,
                        &mut road_mesh_cache,
                        &mut road_mesh_cache_state,
                    );
                    draw_cached_road_markings(
                        road,
                        &road_render_config,
                        &road_marking_clips[road_index],
                        &mut road_markings_cache,
                        &mut road_markings_cache_state,
                    );
                }
                draw_road_connectors(&roads, mouse_world);

                for (origin, junction) in &junctions {
                    if let Some(mesh) =
                        build_junction_asphalt_mesh(*origin, junction, &road_render_config)
                    {
                        draw_mesh(&mesh);
                    }
                    if let Some(mesh) =
                        build_junction_markings_mesh(*origin, junction, &road_render_config)
                    {
                        draw_mesh(&mesh);
                    }
                    if let Some(mesh) =
                        build_stop_lines_mesh(*origin, junction, &road_render_config)
                    {
                        draw_mesh(&mesh);
                    }
                }
                set_default_camera();
                let toolbar_selection =
                    draw_bottom_toolbar(
                        mouse,
                        tool_mode,
                        &ui_font,
                        selected_preset,
                        &preset_icons,
                        &eraser_icon,
                    );
                tool_mode = toolbar_selection.0;
                selected_preset = toolbar_selection.1;

                if tool_mode == ToolMode::Eraser
                    && mouse.y < screen_height() - 72.0
                    && is_mouse_button_down(MouseButton::Left)
                {
                    erase_roads_at(&mut roads, &mut intersections, mouse_world);
                }

                if tool_mode == ToolMode::Road
                    && mouse.y < screen_height() - 72.0
                {
                    if is_mouse_button_pressed(MouseButton::Left) {
                        road_start = Some(
                            snap_to_road_network(mouse_world, &roads)
                                .map_or(mouse_world, |snap| snap.point)
                        );
                    }
                    if let Some(start) = road_start {
                        let connected_start = merge_snap_point(start, &roads);
                        let curve_requested =
                            is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift);
                        let raw_preview = if curve_requested {
                            let end = merge_snap_point(mouse_world, &roads);
                            let start_snap = snap_to_road_network(connected_start, &roads);
                            let end_snap = snap_to_road_network(end, &roads);
                            curved_segment_with_tangents(
                                connected_start,
                                end,
                                start_snap,
                                end_snap,
                            )
                        } else {
                            align_straight_preview(
                                connected_start,
                                mouse_world,
                                &roads,
                            )
                        };
                        let (mut preview, preview_intersections) =
                            snap_segment_to_network(raw_preview, &roads, &intersections);
                        preview.profile = preset_profile(selected_preset);
                        preview = preview_lane_taper(&preview, &roads);
                        let turn_rejected = if preview.kind == RoadKind::CircularArc {
                            let half_width = preview.profile.width * 0.5;
                            let r_min = minimum_turn_radius(13.89, half_width, 0.0, 0.3);
                            preview.arc_radius < r_min
                        } else {
                            false
                        };
                        set_camera(&camera);
                        if let Some(mesh) =
                            build_solid_road_mesh(&preview, &road_render_config)
                        {
                            draw_mesh(&mesh);
                        }
                        if let Some(mesh) =
                            build_road_markings_mesh(&preview, &road_render_config)
                        {
                            draw_mesh(&mesh);
                        }
                        if turn_rejected {
                            if let Some(center) = preview.arc_center {
                                draw_circle_lines(
                                    center.x,
                                    center.y,
                                    preview.arc_radius.max(1.0),
                                    3.0,
                                    Color::new(1.0, 0.20, 0.20, 0.95),
                                );
                            }
                            draw_text_ex(
                                "Turn radius is too small",
                                mouse.x + 18.0,
                                mouse.y - 16.0,
                                TextParams {
                                    font: Some(&ui_font),
                                    font_size: 16,
                                    font_scale: 1.0,
                                    color: Color::new(1.0, 0.20, 0.20, 1.0),
                                    ..Default::default()
                                },
                            );
                        }
                        set_default_camera();
                        if is_mouse_button_released(MouseButton::Left) && !turn_rejected {
                            let dx = preview.end.x - preview.start.x;
                            let dy = preview.end.y - preview.start.y;
                            if dx.abs().max(dy.abs()) >= 20.0 {
                                for point in preview_intersections {
                                    intersections.push(RoadIntersection { position: point });
                                }
                                apply_lane_taper_at_connection(&mut roads, &mut preview);
                                merge_collinear_segment(&mut roads, preview);
                            }
                            road_start = None;
                        }
                        if is_mouse_button_released(MouseButton::Left) && turn_rejected {
                            road_start = None;
                        }
                    }
                }

                draw_text_ex("ESC Pause  |  F11 Fullscreen", screen_width() - 290.0,
                    38.0,
                    TextParams {
                        font: Some(&ui_font),
                        font_size: 16,
                        font_scale: 1.0,
                        color: Color::new(0.58, 0.63, 0.66, 1.0),
                        ..Default::default()
                    });
            }
            Screen::Paused => {
                draw_rectangle(0.0, 0.0, screen_width(), screen_height(),
                    Color::new(0.025, 0.035, 0.045, 0.82));
                draw_rectangle(cx - 210.0, cy - 210.0, 420.0, 420.0,
                    Color::new(0.09, 0.11, 0.13, 0.96));
                draw_rectangle_lines(cx - 210.0, cy - 210.0, 420.0, 420.0, 1.5,
                    Color::new(0.29, 0.34, 0.37, 1.0));
                draw_text_ex("Paused", cx - 82.0, cy - 150.0,
                    TextParams {
                        font: Some(&ui_font),
                        font_size: (48.0 * settings.ui_scale) as u16,
                        font_scale: 1.0,
                        color: WHITE,
                        ..Default::default()
                    });
                if draw_button("Resume", cx - 150.0, cy - 70.0, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    screen = Screen::Game;
                }
                if draw_button("Settings", cx - 150.0, cy, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    screen = Screen::Settings;
                }
                if draw_button("Exit to Menu", cx - 150.0, cy + 70.0, 300.0, 54.0, true,
                    Some(&ui_font), settings.ui_scale) {
                    screen = Screen::MainMenu;
                }
            }
        }

        if should_exit {
            break;
        }
        next_frame().await;
    }
}
