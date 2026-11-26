use crate::roads::{
    LaneConfig,
    LaneDirection,
    LaneKind,
    RoadProfile,
    DEFAULT_LANE_WIDTH,
    DEFAULT_LANE_TAPER_LENGTH,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoadPresetId {
    OneLane,
    TwoLanes,
    FourLanes,
    SixLanes,
    OnePlusTwo,
    TwoPlusOne,
}

pub const ROAD_PRESET_HOTKEYS: [(RoadPresetId, u32); 6] = [
    (RoadPresetId::OneLane, 1),
    (RoadPresetId::TwoLanes, 2),
    (RoadPresetId::FourLanes, 3),
    (RoadPresetId::SixLanes, 4),
    (RoadPresetId::OnePlusTwo, 5),
    (RoadPresetId::TwoPlusOne, 6),
];

#[derive(Clone, Debug)]
pub struct RoadPreset {
    pub id: RoadPresetId,
    #[allow(dead_code)]
    pub name: &'static str,
    pub icon_label: &'static str,
    pub hotkey: u32,
    #[allow(dead_code)]
    pub default_speed: f32,
    pub lanes: Vec<LaneConfig>,
}

pub fn road_presets() -> Vec<RoadPreset> {
    vec![
        RoadPreset {
            id: RoadPresetId::OneLane,
            name: "1 lane",
            icon_label: "1",
            hotkey: 1,
            default_speed: 13.89,
            lanes: vec![LaneConfig {
                width: DEFAULT_LANE_WIDTH,
                direction: LaneDirection::Forward,
                kind: LaneKind::Normal,
                start: 0.0,
                end: 1.0,
                taper_length: DEFAULT_LANE_TAPER_LENGTH,
            }],
        },
        RoadPreset {
            id: RoadPresetId::TwoLanes,
            name: "2 lanes",
            icon_label: "1+1",
            hotkey: 2,
            default_speed: 13.89,
            lanes: vec![
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
            ],
        },
        RoadPreset {
            id: RoadPresetId::FourLanes,
            name: "4 lanes",
            icon_label: "2+2",
            hotkey: 3,
            default_speed: 13.89,
            lanes: vec![
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
            ],
        },
        RoadPreset {
            id: RoadPresetId::SixLanes,
            name: "6 lanes",
            icon_label: "3+3",
            hotkey: 4,
            default_speed: 13.89,
            lanes: vec![
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
            ],
        },
        RoadPreset {
            id: RoadPresetId::OnePlusTwo,
            name: "1+2 lanes",
            icon_label: "1+2",
            hotkey: 5,
            default_speed: 13.89,
            lanes: vec![
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
                LaneConfig {
                    width: DEFAULT_LANE_WIDTH,
                    direction: LaneDirection::Forward,
                    kind: LaneKind::Normal,
                    start: 0.3,
                    end: 1.0,
                    taper_length: DEFAULT_LANE_TAPER_LENGTH,
                },
            ],
        },
        RoadPreset {
            id: RoadPresetId::TwoPlusOne,
            name: "2+1 lanes",
            icon_label: "2+1",
            hotkey: 6,
            default_speed: 13.89,
            lanes: vec![
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Backward),
                LaneConfig {
                    width: DEFAULT_LANE_WIDTH,
                    direction: LaneDirection::Backward,
                    kind: LaneKind::Normal,
                    start: 0.3,
                    end: 1.0,
                    taper_length: DEFAULT_LANE_TAPER_LENGTH,
                },
                LaneConfig::normal(DEFAULT_LANE_WIDTH, LaneDirection::Forward),
            ],
        },
    ]
}

pub fn find_preset(id: RoadPresetId) -> RoadPreset {
    road_presets()
        .into_iter()
        .find(|preset| preset.id == id)
        .unwrap_or_else(|| road_presets()[2].clone())
}

pub fn preset_profile(id: RoadPresetId) -> RoadProfile {
    let preset = find_preset(id);
    let lanes = preset.lanes.clone();
    let width = lanes.iter().map(|lane| lane.width).sum();
    RoadProfile { width, lanes }
}

pub fn preset_id_for_hotkey(key: u32) -> Option<RoadPresetId> {
    ROAD_PRESET_HOTKEYS
        .iter()
        .find(|(_, hotkey)| *hotkey == key)
        .map(|(id, _)| *id)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road_geometry::{
        lane_edge_offsets,
        lane_marking_type,
        road_width,
        MarkingType,
        ROAD_EDGE_WIDTH,
    };
    use crate::roads::{LaneDirection, LegacyRoadProfile};
    use crate::roads::RoadProfileSnapshot;

    #[test]
    fn each_preset_has_expected_lane_shape() {
        let cases = [
            (RoadPresetId::OneLane, 1, 0, 1),
            (RoadPresetId::TwoLanes, 2, 1, 1),
            (RoadPresetId::FourLanes, 4, 2, 2),
            (RoadPresetId::SixLanes, 6, 3, 3),
        ];

        for (id, count, backward_count, forward_count) in cases {
            let profile = preset_profile(id);
            assert_eq!(profile.lanes.len(), count);
            assert_eq!(
                profile
                    .lanes
                    .iter()
                    .filter(|lane| lane.direction == LaneDirection::Backward)
                    .count(),
                backward_count
            );
            assert_eq!(
                profile
                    .lanes
                    .iter()
                    .filter(|lane| lane.direction == LaneDirection::Forward)
                    .count(),
                forward_count
            );
            assert_eq!(
                road_width(&profile),
                count as f32 * DEFAULT_LANE_WIDTH + 2.0 * ROAD_EDGE_WIDTH
            );
        }
    }

    #[test]
    fn preset_edges_are_strictly_increasing() {
        for preset in road_presets() {
            let profile = RoadProfile {
                width: preset
                    .lanes
                    .iter()
                    .map(|lane| lane.width)
                    .sum(),
                lanes: preset.lanes,
            };
            let edges = lane_edge_offsets(&profile);
            assert_eq!(edges.len(), profile.lane_count() + 1);
            assert!(edges.windows(2).all(|pair| pair[1] > pair[0]));
        }
    }

    #[test]
    fn preset_markings_follow_direction() {
        let one = preset_profile(RoadPresetId::OneLane);
        assert!(one
            .lanes
            .windows(2)
            .all(|pair| lane_marking_type(&pair[0], &pair[1]) != MarkingType::YellowSolid));

        for id in [
            RoadPresetId::TwoLanes,
            RoadPresetId::FourLanes,
            RoadPresetId::SixLanes,
        ] {
            let profile = preset_profile(id);
            assert!(profile.lanes.windows(2).any(|pair| {
                lane_marking_type(&pair[0], &pair[1]) == MarkingType::YellowSolid
            }));
        }
    }

    #[test]
    fn preset_profile_clone_does_not_mutate_preset() {
        let mut profile = preset_profile(RoadPresetId::FourLanes);
        profile.lanes.clear();
        assert_eq!(preset_profile(RoadPresetId::FourLanes).lane_count(), 4);
    }

    #[test]
    fn one_plus_two_and_two_plus_one_have_expected_direction_groups() {
        let one_plus_two = preset_profile(RoadPresetId::OnePlusTwo);
        assert_eq!(
            one_plus_two.lanes.iter()
                .filter(|lane| lane.direction == LaneDirection::Backward)
                .count(),
            1
        );
        assert_eq!(
            one_plus_two.lanes.iter()
                .filter(|lane| lane.direction == LaneDirection::Forward)
                .count(),
            2
        );
        assert_eq!(
            lane_marking_type(&one_plus_two.lanes[1], &one_plus_two.lanes[2]),
            MarkingType::WhiteDashed
        );

        let two_plus_one = preset_profile(RoadPresetId::TwoPlusOne);
        assert_eq!(
            two_plus_one.lanes.iter()
                .filter(|lane| lane.direction == LaneDirection::Backward)
                .count(),
            2
        );
        assert_eq!(
            two_plus_one.lanes.iter()
                .filter(|lane| lane.direction == LaneDirection::Forward)
                .count(),
            1
        );
        assert_eq!(
            lane_marking_type(&two_plus_one.lanes[0], &two_plus_one.lanes[1]),
            MarkingType::WhiteDashed
        );
    }

    #[test]
    fn hotkeys_map_to_preset_ids() {
        assert_eq!(preset_id_for_hotkey(1), Some(RoadPresetId::OneLane));
        assert_eq!(preset_id_for_hotkey(2), Some(RoadPresetId::TwoLanes));
        assert_eq!(preset_id_for_hotkey(3), Some(RoadPresetId::FourLanes));
        assert_eq!(preset_id_for_hotkey(4), Some(RoadPresetId::SixLanes));
        assert_eq!(preset_id_for_hotkey(5), Some(RoadPresetId::OnePlusTwo));
        assert_eq!(preset_id_for_hotkey(6), Some(RoadPresetId::TwoPlusOne));
        assert_eq!(preset_id_for_hotkey(7), None);
    }

    #[test]
    fn legacy_profile_migrates_to_four_lane_profile() {
        let legacy = LegacyRoadProfile {
            width: 136.0,
            forward_lanes: 2,
            backward_lanes: 2,
            one_way: false,
        };
        let migrated = RoadProfile::from_legacy(legacy);
        assert_eq!(migrated.lane_count(), 4);
        assert_eq!(migrated.lane_width_sum(), 136.0);
    }

    #[test]
    fn every_preset_round_trips_through_profile_snapshot() {
        for preset in road_presets() {
            let original = preset_profile(preset.id);
            let snapshot = RoadProfileSnapshot::from_profile(&original);
            let loaded = RoadProfileSnapshot::from_optional_profile(Some(snapshot), None);
            assert_eq!(loaded.lanes, original.lanes);
            assert_eq!(loaded.width, original.width);
        }
    }

    #[test]
    fn snapshot_missing_profile_loads_as_four_lane_default() {
        let loaded = RoadProfileSnapshot::from_optional_profile(None, None);
        assert_eq!(loaded.lane_count(), 4);
        assert_eq!(loaded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Backward).count(), 2);
        assert_eq!(loaded.lanes.iter().filter(|lane| lane.direction == LaneDirection::Forward).count(), 2);
    }
}
