use macroquad::prelude::Vec2;

pub const DEFAULT_LANE_WIDTH: f32 = 34.0;
pub const DEFAULT_LANE_TAPER_LENGTH: f32 = 24.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RoadKind {
    Straight,
    Curved,
    CircularArc,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LaneDirection {
    Forward,
    Backward,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)]
pub enum LaneKind {
    Normal,
    Turning,
    Bus,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneConfig {
    pub width: f32,
    pub direction: LaneDirection,
    pub kind: LaneKind,
    pub start: f32,
    pub end: f32,
    pub taper_length: f32,
}

impl LaneConfig {
    pub fn normal(width: f32, direction: LaneDirection) -> Self {
        Self {
            width,
            direction,
            kind: LaneKind::Normal,
            start: 0.0,
            end: 1.0,
            taper_length: DEFAULT_LANE_TAPER_LENGTH,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)]
pub enum LaneSide {
    Left,
    Right,
}

#[allow(dead_code)]
pub fn add_tapered_lane(
    profile: &RoadProfile,
    direction: LaneDirection,
    side: LaneSide,
    start: f32,
    end: f32,
    taper_length: f32,
) -> RoadProfile {
    let mut lanes = profile.lanes.clone();
    let lane = LaneConfig {
        width: DEFAULT_LANE_WIDTH,
        direction,
        kind: LaneKind::Normal,
        start: start.clamp(0.0, 1.0),
        end: end.clamp(0.0, 1.0),
        taper_length: taper_length.max(0.0),
    };

    match side {
        LaneSide::Left => {
            let insert_at = lanes
                .iter()
                .position(|existing| existing.direction == LaneDirection::Forward)
                .unwrap_or(0);
            lanes.insert(insert_at, lane);
        }
        LaneSide::Right => {
            lanes.push(lane);
        }
    }

    RoadProfile {
        width: lanes.iter().map(|lane| lane.width).sum(),
        lanes,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegacyRoadProfile {
    pub width: f32,
    pub forward_lanes: u8,
    pub backward_lanes: u8,
    pub one_way: bool,
}

#[derive(Clone, Debug)]
pub struct RoadProfile {
    pub width: f32,
    pub lanes: Vec<LaneConfig>,
}

impl Default for RoadProfile {
    fn default() -> Self {
        Self::from_legacy(LegacyRoadProfile {
            width: DEFAULT_LANE_WIDTH * 4.0,
            forward_lanes: 2,
            backward_lanes: 2,
            one_way: false,
        })
    }
}

impl RoadProfile {
    pub fn from_legacy(legacy: LegacyRoadProfile) -> Self {
        let lane_count = if legacy.one_way {
            legacy.forward_lanes as usize
        } else {
            legacy.forward_lanes as usize + legacy.backward_lanes as usize
        };
        let lane_count = lane_count.max(1);
        let lane_width = legacy.width / lane_count as f32;

        let lanes = if legacy.one_way {
            (0..lane_count)
                .map(|_| LaneConfig::normal(lane_width, LaneDirection::Forward))
                .collect()
        } else {
            let backward_count = legacy.backward_lanes as usize;
            (0..lane_count)
                .map(|index| LaneConfig::normal(
                    lane_width,
                    if index < backward_count {
                        LaneDirection::Backward
                    } else {
                        LaneDirection::Forward
                    },
                ))
                .collect()
        };

        Self {
            width: legacy.width,
            lanes,
        }
    }

    #[allow(dead_code)]
    pub fn lane_count(&self) -> usize {
        self.lanes.len()
    }

    #[allow(dead_code)]
    pub fn lane_width_sum(&self) -> f32 {
        self.lanes.iter().map(|lane| lane.width).sum()
    }
}

#[derive(Clone, Debug, PartialEq)]
#[allow(dead_code)]
pub struct RoadProfileSnapshot {
    pub width: f32,
    pub lanes: Vec<LaneConfig>,
}

impl RoadProfileSnapshot {
    #[allow(dead_code)]
    pub fn from_profile(profile: &RoadProfile) -> Self {
        Self {
            width: profile.lanes.iter().map(|lane| lane.width).sum(),
            lanes: profile.lanes.clone(),
        }
    }

    #[allow(dead_code)]
    pub fn from_optional_profile(profile: Option<Self>, legacy: Option<LegacyRoadProfile>) -> RoadProfile {
        if let Some(snapshot) = profile {
            if !snapshot.lanes.is_empty()
                && snapshot.lanes.iter().all(|lane| lane.width.is_finite() && lane.width > 0.0)
            {
                let width = snapshot.lanes.iter().map(|lane| lane.width).sum();
                return RoadProfile {
                    width,
                    lanes: snapshot.lanes,
                };
            }
        }

        if let Some(legacy_profile) = legacy {
            return RoadProfile::from_legacy(legacy_profile);
        }

        preset_profile_four_lanes()
    }
}

#[allow(dead_code)]
fn preset_profile_four_lanes() -> RoadProfile {
    let lane_width = DEFAULT_LANE_WIDTH;
    let lanes = vec![
        LaneConfig::normal(lane_width, LaneDirection::Backward),
        LaneConfig::normal(lane_width, LaneDirection::Backward),
        LaneConfig::normal(lane_width, LaneDirection::Forward),
        LaneConfig::normal(lane_width, LaneDirection::Forward),
    ];
    RoadProfile {
        width: lanes.iter().map(|lane| lane.width).sum(),
        lanes,
    }
}

#[derive(Clone)]
pub struct RoadSegment {
    pub start: Vec2,
    pub end: Vec2,
    pub kind: RoadKind,
    pub control_start: Vec2,
    pub control_end: Vec2,
    pub profile: RoadProfile,
    pub arc_center: Option<Vec2>,
    pub arc_radius: f32,
    pub arc_start_angle: f32,
    pub arc_sweep: f32,
}

impl RoadSegment {
    pub fn straight(start: Vec2, end: Vec2) -> Self {
        Self {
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
        }
    }

    #[allow(dead_code)]
    pub fn curved(start: Vec2, end: Vec2, control_start: Vec2, control_end: Vec2) -> Self {
        Self {
            start,
            end,
            kind: RoadKind::Curved,
            control_start,
            control_end,
            profile: RoadProfile::default(),
            arc_center: None,
            arc_radius: 0.0,
            arc_start_angle: 0.0,
            arc_sweep: 0.0,
        }
    }

    pub fn circular_arc(
        start: Vec2,
        end: Vec2,
        center: Vec2,
        radius: f32,
        start_angle: f32,
        sweep: f32,
    ) -> Self {
        Self {
            start,
            end,
            kind: RoadKind::CircularArc,
            control_start: start,
            control_end: end,
            profile: RoadProfile::default(),
            arc_center: Some(center),
            arc_radius: radius,
            arc_start_angle: start_angle,
            arc_sweep: sweep,
        }
    }

    #[allow(dead_code)]
    pub fn lane_count(&self) -> u8 {
        self.profile.lane_count().min(u8::MAX as usize) as u8
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn road_profile_defaults_preserve_current_width() {
        let profile = RoadProfile::default();
        assert_eq!(profile.width, DEFAULT_LANE_WIDTH * 4.0);
        assert_eq!(profile.lane_count(), 4);
        assert_eq!(profile.lane_width_sum(), profile.width);
    }

    #[test]
    fn legacy_two_way_profile_migrates_to_two_lanes_per_direction() {
        let profile = RoadProfile::from_legacy(LegacyRoadProfile {
            width: 120.0,
            forward_lanes: 2,
            backward_lanes: 2,
            one_way: false,
        });
        assert_eq!(profile.lane_count(), 4);
        assert_eq!(
            profile.lanes.iter().filter(|lane| lane.direction == LaneDirection::Backward).count(),
            2
        );
        assert_eq!(
            profile.lanes.iter().filter(|lane| lane.direction == LaneDirection::Forward).count(),
            2
        );
    }

    #[test]
    fn legacy_one_way_profile_migrates_all_lanes_forward() {
        let profile = RoadProfile::from_legacy(LegacyRoadProfile {
            width: 96.0,
            forward_lanes: 3,
            backward_lanes: 0,
            one_way: true,
        });
        assert!(profile.lanes.iter().all(|lane| lane.direction == LaneDirection::Forward));
        assert_eq!(profile.lane_width_sum(), 96.0);
    }

    #[test]
    fn adding_and_removing_lanes_changes_only_lane_data() {
        let mut profile = RoadProfile::default();
        profile.lanes.push(LaneConfig::normal(32.0, LaneDirection::Forward));
        profile.width = profile.lane_width_sum();
        assert_eq!(profile.lane_count(), 5);
        profile.lanes.pop();
        profile.width = profile.lane_width_sum();
        assert_eq!(profile.lane_count(), 4);
    }

    #[test]
    fn adding_right_lane_creates_one_plus_two_profile() {
        let base = RoadProfile::from_legacy(LegacyRoadProfile {
            width: 68.0,
            forward_lanes: 1,
            backward_lanes: 1,
            one_way: false,
        });
        let expanded = add_tapered_lane(
            &base,
            LaneDirection::Forward,
            LaneSide::Right,
            0.3,
            1.0,
            DEFAULT_LANE_TAPER_LENGTH,
        );
        assert_eq!(expanded.lane_count(), 3);
        assert_eq!(
            expanded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Backward).count(),
            1
        );
        assert_eq!(
            expanded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Forward).count(),
            2
        );
        assert_eq!(expanded.lanes[2].start, 0.3);
        assert_eq!(expanded.lanes[2].end, 1.0);
    }

    #[test]
    fn adding_left_lane_creates_two_plus_one_profile() {
        let base = RoadProfile::from_legacy(LegacyRoadProfile {
            width: 68.0,
            forward_lanes: 1,
            backward_lanes: 1,
            one_way: false,
        });
        let expanded = add_tapered_lane(
            &base,
            LaneDirection::Backward,
            LaneSide::Left,
            0.3,
            1.0,
            DEFAULT_LANE_TAPER_LENGTH,
        );
        assert_eq!(expanded.lane_count(), 3);
        assert_eq!(
            expanded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Backward).count(),
            2
        );
        assert_eq!(
            expanded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Forward).count(),
            1
        );
    }

    #[test]
    fn straight_and_curved_segment_constructors_are_available() {
        let start = Vec2::new(0.0, 0.0);
        let end = Vec2::new(100.0, 0.0);
        let straight = RoadSegment::straight(start, end);
        assert_eq!(straight.lane_count(), 4);
        let curved = RoadSegment::curved(start, end, start, end);
        assert_eq!(curved.kind, RoadKind::Curved);
    }
}

