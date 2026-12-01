//! JSON payloads for the Studio API.

use crate::json_util::{
    array_f64, error_body, object, pose_json, quat_json, transform_json, vec3_json,
};
use crate::scene::SceneError;
use crate::scene::{parse_pose, shape_to_value, GoalSpec, Scenario, SceneSpec};
use kinetic_collision::{CollisionReport, PairKind};
use kinetic_json::Json;
use kinetic_kinematics::{fk, solve, IkOptions, IkSolution};
use kinetic_model::math::{Pose, Vec3};
use kinetic_model::robot::{JointKind, Robot};
use kinetic_model::robots::{default_config, BUILTIN_ROBOTS};
use kinetic_plan::pipeline::PipelineResult;
use kinetic_plan::trajectory::Trajectory;
use kinetic_plan::{PlanResult, TaskResult};

/// Maximum path waypoints serialized to the browser.
pub const MAX_API_PATH_POINTS: usize = 3_000;
/// Maximum trajectory samples serialized to the browser.
pub const MAX_API_TRAJECTORY_SAMPLES: usize = 1_500;

pub fn meta_json() -> Json {
    let robots: Vec<Json> = BUILTIN_ROBOTS
        .iter()
        .filter_map(|name| kinetic_model::robots::builtin_robot(name))
        .map(|robot| {
            object(vec![
                ("name", Json::from(robot.name.as_str())),
                ("dof", Json::from(robot.dof())),
                (
                    "base",
                    Json::from(match robot.base {
                        kinetic_model::BaseKind::Fixed => "fixed",
                        kinetic_model::BaseKind::Planar => "planar",
                    }),
                ),
                ("links", Json::from(robot.links.len())),
                ("joints", Json::from(robot.joints.len())),
                ("home", array_f64(&robot.home())),
                (
                    "demo",
                    array_f64(&default_config(&robot.name).unwrap_or_else(|| robot.home())),
                ),
            ])
        })
        .collect();
    object(vec![
        ("name", Json::from("kinetic")),
        ("version", Json::from(env!("CARGO_PKG_VERSION"))),
        ("robots", Json::array(robots)),
        (
            "default_scenes",
            Json::object(vec![
                ("arm6".to_owned(), SceneSpec::default_arm().to_value()),
                ("mobile".to_owned(), SceneSpec::default_mobile().to_value()),
            ]),
        ),
        (
            "limits",
            object(vec![
                (
                    "max_obstacles",
                    Json::from(crate::scene::MAX_SCENE_OBSTACLES),
                ),
                ("max_path_points", Json::from(MAX_API_PATH_POINTS)),
                (
                    "max_trajectory_samples",
                    Json::from(MAX_API_TRAJECTORY_SAMPLES),
                ),
            ]),
        ),
    ])
}

pub fn robot_descriptor(robot: &Robot) -> Json {
    let links: Vec<Json> = robot
        .links
        .iter()
        .map(|link| {
            object(vec![
                ("name", Json::from(link.name.as_str())),
                (
                    "color",
                    Json::array(vec![
                        Json::from(link.color[0] as usize),
                        Json::from(link.color[1] as usize),
                        Json::from(link.color[2] as usize),
                    ]),
                ),
                (
                    "colliders",
                    Json::array(
                        link.colliders
                            .iter()
                            .map(|collider| {
                                object(vec![
                                    ("shape", shape_to_value(&collider.shape)),
                                    ("pose", transform_json(collider.pose)),
                                ])
                            })
                            .collect(),
                    ),
                ),
            ])
        })
        .collect();
    let joints: Vec<Json> = robot
        .joints
        .iter()
        .map(|joint| {
            let kind = match &joint.kind {
                JointKind::Revolute { axis } => object(vec![
                    ("kind", Json::from("revolute")),
                    ("axis", vec3_json(*axis)),
                ]),
                JointKind::Prismatic { axis } => object(vec![
                    ("kind", Json::from("prismatic")),
                    ("axis", vec3_json(*axis)),
                ]),
                JointKind::Fixed => object(vec![("kind", Json::from("fixed"))]),
            };
            object(vec![
                ("name", Json::from(joint.name.as_str())),
                ("parent", Json::from(joint.parent)),
                ("child", Json::from(joint.child)),
                (
                    "parent_name",
                    Json::from(
                        robot
                            .links
                            .get(joint.parent)
                            .map(|link| link.name.as_str())
                            .unwrap_or(""),
                    ),
                ),
                (
                    "child_name",
                    Json::from(
                        robot
                            .links
                            .get(joint.child)
                            .map(|link| link.name.as_str())
                            .unwrap_or(""),
                    ),
                ),
                ("origin", transform_json(joint.origin)),
                ("motion", kind),
                (
                    "q_index",
                    joint
                        .q_index
                        .map(|index| Json::from(index))
                        .unwrap_or(Json::Null),
                ),
                (
                    "limits",
                    joint
                        .limits
                        .map(|limits| {
                            object(vec![
                                ("lower", Json::number(limits.lower)),
                                ("upper", Json::number(limits.upper)),
                                ("max_velocity", Json::number(limits.max_velocity)),
                                ("max_acceleration", Json::number(limits.max_acceleration)),
                            ])
                        })
                        .unwrap_or(Json::Null),
                ),
            ])
        })
        .collect();
    object(vec![
        ("name", Json::from(robot.name.as_str())),
        ("dof", Json::from(robot.dof())),
        ("root", Json::from(robot.root)),
        ("end_effector", Json::from(robot.end_effector)),
        (
            "base",
            Json::from(match robot.base {
                kinetic_model::BaseKind::Fixed => "fixed",
                kinetic_model::BaseKind::Planar => "planar",
            }),
        ),
        ("home", array_f64(&robot.home())),
        (
            "limits",
            Json::array(
                robot
                    .limits()
                    .iter()
                    .map(|limits| {
                        object(vec![
                            ("lower", Json::number(limits.lower)),
                            ("upper", Json::number(limits.upper)),
                            ("max_velocity", Json::number(limits.max_velocity)),
                            ("max_acceleration", Json::number(limits.max_acceleration)),
                        ])
                    })
                    .collect(),
            ),
        ),
        ("links", Json::array(links)),
        ("joints", Json::array(joints)),
    ])
}

pub fn scene_summary(scenario: &Scenario) -> Json {
    let check = scenario.check(&scenario.spec.q);
    object(vec![
        ("name", Json::from(scenario.spec.name.as_str())),
        ("robot", Json::from(scenario.spec.robot.as_str())),
        ("dof", Json::from(scenario.robot.dof())),
        ("q", array_f64(&scenario.spec.q)),
        ("obstacles", Json::from(scenario.spec.obstacles.len())),
        (
            "goal",
            match &scenario.spec.goal {
                GoalSpec::Joints(q) => {
                    object(vec![("kind", Json::from("joints")), ("q", array_f64(q))])
                }
                GoalSpec::Pose(pose) => object(vec![
                    ("kind", Json::from("pose")),
                    ("pose", pose_json(*pose)),
                ]),
            },
        ),
        (
            "collision",
            check
                .as_ref()
                .map(collision_report_json)
                .unwrap_or_else(|error| {
                    object(vec![("error", Json::from(error.message.as_str()))])
                }),
        ),
        ("planner", scenario.spec.planner.to_value()),
    ])
}

pub fn fk_json(robot: &Robot, q: &[f64]) -> Result<Json, String> {
    if q.len() != robot.dof() {
        return Err(format!(
            "q has {} values, robot needs {}",
            q.len(),
            robot.dof()
        ));
    }
    let result = fk(robot, q).map_err(|error| error.message)?;
    let links: Vec<Json> = robot
        .links
        .iter()
        .enumerate()
        .map(|(index, link)| {
            let pose = result
                .link_pose(index)
                .unwrap_or(kinetic_model::math::Transform::IDENTITY);
            object(vec![
                ("name", Json::from(link.name.as_str())),
                ("pose", transform_json(pose)),
                (
                    "color",
                    Json::array(vec![
                        Json::from(link.color[0] as usize),
                        Json::from(link.color[1] as usize),
                        Json::from(link.color[2] as usize),
                    ]),
                ),
            ])
        })
        .collect();
    let joints: Vec<Json> = robot
        .joints
        .iter()
        .enumerate()
        .map(|(index, joint)| {
            let frame = result.joint_frame(index);
            object(vec![
                ("name", Json::from(joint.name.as_str())),
                (
                    "origin",
                    frame
                        .map(|frame| transform_json(frame.origin_pose))
                        .unwrap_or(Json::Null),
                ),
                (
                    "axis",
                    frame
                        .map(|frame| vec3_json(frame.axis_world))
                        .unwrap_or(Json::Null),
                ),
                (
                    "value",
                    frame
                        .map(|frame| Json::number(frame.value))
                        .unwrap_or(Json::Null),
                ),
            ])
        })
        .collect();
    Ok(object(vec![
        ("q", array_f64(q)),
        ("ee", transform_json(result.ee_pose)),
        ("links", Json::array(links)),
        ("joints", Json::array(joints)),
    ]))
}

pub fn collision_report_json(report: &CollisionReport) -> Json {
    let pairs: Vec<Json> = report
        .pairs
        .iter()
        .map(|pair| {
            let mut entries = vec![
                (
                    "kind",
                    Json::from(match pair.kind {
                        PairKind::SelfCollision { .. } => "self",
                        PairKind::World { .. } => "world",
                    }),
                ),
                ("distance", Json::number(pair.distance)),
                ("intersecting", Json::Bool(pair.intersecting)),
            ];
            match pair.kind {
                PairKind::SelfCollision { link_a, link_b } => {
                    entries.push(("link_a", Json::from(link_a)));
                    entries.push(("link_b", Json::from(link_b)));
                }
                PairKind::World { link, object } => {
                    entries.push(("link", Json::from(link)));
                    entries.push(("object", Json::from(object)));
                }
            }
            object(entries)
        })
        .collect();
    object(vec![
        ("colliding", Json::Bool(report.colliding)),
        (
            "min_clearance",
            if report.min_clearance.is_finite() {
                Json::number(report.min_clearance)
            } else {
                Json::Null
            },
        ),
        ("pairs", Json::array(pairs)),
        ("truncated", Json::Bool(report.truncated)),
        ("checked_pairs", Json::from(report.checked_pairs)),
        (
            "broadphase_candidates",
            Json::from(report.broadphase_candidates),
        ),
    ])
}

pub fn check_json(scenario: &Scenario, q: &[f64]) -> Result<Json, String> {
    let report = scenario.check(q).map_err(|error| error.message)?;
    Ok(object(vec![
        ("q", array_f64(q)),
        ("report", collision_report_json(&report)),
    ]))
}

pub fn ik_json(scenario: &Scenario, target: Pose, seed: u64) -> Result<Json, String> {
    if !target.is_finite() {
        return Err("IK target must be finite".to_owned());
    }
    let robot = &scenario.robot;
    let options = IkOptions {
        seed,
        ..IkOptions::default()
    };
    let solution =
        solve(robot, target, &scenario.spec.q, options).map_err(|error| error.message)?;
    Ok(ik_solution_json(scenario, target, &solution))
}

fn ik_solution_json(scenario: &Scenario, target: Pose, solution: &IkSolution) -> Json {
    let mut entries = vec![
        ("success", Json::Bool(solution.success)),
        ("q", array_f64(&solution.q)),
        ("target", pose_json(target)),
        ("position_error", Json::number(solution.position_error)),
        (
            "orientation_error",
            Json::number(solution.orientation_error),
        ),
        ("residual", Json::number(solution.residual())),
        ("iterations", Json::from(solution.iterations)),
        ("attempts", Json::from(solution.attempts)),
    ];
    if solution.success {
        if let Ok(check) = scenario.check(&solution.q) {
            entries.push(("collision", collision_report_json(&check)));
        }
    }
    object(entries)
}

pub fn parse_ik_request(body: &str, scenario: &Scenario) -> Result<(Pose, u64), String> {
    let value = kinetic_json::parse(body).map_err(|error| error.to_string())?;
    let target_value = value
        .get("target")
        .ok_or_else(|| "IK request needs a target object".to_owned())?;
    let target = parse_pose(target_value, "target").map_err(|error: SceneError| error.message)?;
    let seed = match value.get("seed") {
        Some(item) => {
            let number = item
                .as_f64()
                .ok_or_else(|| "seed must be a number".to_owned())?;
            if number < 0.0 || number > 9_007_199_254_740_991.0 || number.fract() != 0.0 {
                return Err("seed must be a safe non-negative integer".to_owned());
            }
            number as u64
        }
        None => scenario.spec.planner.seed,
    };
    Ok((target, seed))
}

pub fn parse_q_request(body: &str) -> Result<Vec<f64>, String> {
    let value = kinetic_json::parse(body).map_err(|error| error.to_string())?;
    parse_q_value(&value, "q")
}

pub fn parse_q_value(value: &Json, name: &str) -> Result<Vec<f64>, String> {
    let array = value
        .get(name)
        .and_then(Json::as_array)
        .ok_or_else(|| format!("request needs a `{}` array", name))?;
    if array.is_empty() || array.len() > 64 {
        return Err(format!("`{}` has an invalid length", name));
    }
    let mut q = Vec::with_capacity(array.len());
    for item in array {
        q.push(
            item.as_f64()
                .ok_or_else(|| format!("`{}` values must be finite numbers", name))?,
        );
    }
    Ok(q)
}

pub fn plan_result_json(scenario: &Scenario, result: &PipelineResult, goal_q: &[f64]) -> Json {
    let mut entries = vec![
        ("success", Json::Bool(result.success)),
        ("message", Json::from(result.message.as_str())),
        ("planner", Json::from(result.plan.stats.planner.as_str())),
        ("goal_q", array_f64(goal_q)),
        ("path_valid", Json::Bool(result.path_valid)),
        ("total_elapsed_ms", Json::number(result.total_elapsed_ms)),
        ("stats", plan_stats_json(&result.plan)),
    ];
    if let Some(smooth) = &result.smooth {
        let (path, downsampled) = downsample_path(&smooth.path, MAX_API_PATH_POINTS);
        entries.push((
            "path",
            Json::array(path.iter().map(|q| array_f64(q)).collect()),
        ));
        entries.push(("path_downsampled", Json::Bool(downsampled)));
        entries.push((
            "smoothing",
            object(vec![
                ("shortcuts", Json::from(smooth.shortcuts)),
                ("blends", Json::from(smooth.blends)),
                ("valid", Json::Bool(smooth.valid)),
                ("waypoints", Json::from(smooth.path.len())),
                ("original_waypoints", Json::from(smooth.original_waypoints)),
            ]),
        ));
    } else {
        let (path, downsampled) = downsample_path(&result.plan.path, MAX_API_PATH_POINTS);
        entries.push((
            "path",
            Json::array(path.iter().map(|q| array_f64(q)).collect()),
        ));
        entries.push(("path_downsampled", Json::Bool(downsampled)));
    }
    if let Some(trajectory) = &result.trajectory {
        entries.push(("trajectory", trajectory_json(trajectory)));
    }
    if let Some(validation) = &result.trajectory_validation {
        entries.push((
            "validation",
            object(vec![
                ("valid", Json::Bool(validation.valid)),
                (
                    "max_velocity_ratio",
                    Json::number(validation.max_velocity_ratio),
                ),
                (
                    "max_acceleration_ratio",
                    Json::number(validation.max_acceleration_ratio),
                ),
                (
                    "max_position_jump",
                    Json::number(validation.max_position_jump),
                ),
                (
                    "violations",
                    Json::array(
                        validation
                            .violations
                            .iter()
                            .map(|message| Json::from(message.as_str()))
                            .collect(),
                    ),
                ),
            ]),
        ));
    }
    entries.push(("robot", Json::from(scenario.robot.name.as_str())));
    entries.push(("q", array_f64(&scenario.spec.q)));
    object(entries)
}

fn plan_stats_json(plan: &PlanResult) -> Json {
    object(vec![
        ("iterations", Json::from(plan.stats.iterations)),
        ("nodes", Json::from(plan.stats.nodes)),
        ("edges_checked", Json::from(plan.stats.edges_checked)),
        ("valid_states", Json::from(plan.stats.valid_states)),
        ("invalid_states", Json::from(plan.stats.invalid_states)),
        ("path_length", Json::number(plan.stats.path_length)),
        ("waypoints", Json::from(plan.stats.waypoints)),
        ("elapsed_ms", Json::number(plan.stats.elapsed_ms)),
    ])
}

pub fn trajectory_json(trajectory: &Trajectory) -> Json {
    let total = trajectory.samples.len();
    let (indices, downsampled) = downsample_indices(total, MAX_API_TRAJECTORY_SAMPLES);
    let samples: Vec<Json> = indices
        .iter()
        .filter_map(|&index| trajectory.samples.get(index))
        .map(|sample| {
            let mut row = Vec::with_capacity(1 + sample.position.len() * 2);
            row.push(Json::number(sample.time));
            row.extend(sample.position.iter().map(|value| Json::number(*value)));
            row.extend(sample.velocity.iter().map(|value| Json::number(*value)));
            Json::array(row)
        })
        .collect();
    object(vec![
        ("duration", Json::number(trajectory.duration)),
        ("dof", Json::from(trajectory.dof)),
        ("sample_count", Json::from(total)),
        ("downsampled", Json::Bool(downsampled)),
        ("samples", Json::array(samples)),
    ])
}

fn downsample_path(path: &[Vec<f64>], maximum: usize) -> (Vec<Vec<f64>>, bool) {
    let (indices, downsampled) = downsample_indices(path.len(), maximum);
    (
        indices
            .iter()
            .filter_map(|&index| path.get(index).cloned())
            .collect(),
        downsampled,
    )
}

pub fn downsample_indices(total: usize, maximum: usize) -> (Vec<usize>, bool) {
    if total == 0 || maximum == 0 {
        return (Vec::new(), false);
    }
    if total <= maximum {
        return ((0..total).collect(), false);
    }
    if maximum == 1 {
        return (vec![0], true);
    }
    let mut indices = Vec::with_capacity(maximum);
    for slot in 0..maximum {
        let index = slot * (total - 1) / (maximum - 1);
        if indices.last().copied() != Some(index) {
            indices.push(index);
        }
    }
    if indices.last().copied() != Some(total - 1) {
        indices.push(total - 1);
    }
    (indices, true)
}

pub fn task_result_json(kind: &str, result: &TaskResult) -> Json {
    let stages: Vec<Json> = result
        .stages
        .iter()
        .map(|stage| {
            object(vec![
                ("name", Json::from(stage.name.as_str())),
                ("pose", pose_json(stage.pose)),
                ("q", array_f64(&stage.q)),
                ("reached", Json::Bool(stage.reached)),
                ("position_error", Json::number(stage.position_error)),
                ("orientation_error", Json::number(stage.orientation_error)),
            ])
        })
        .collect();
    let (path, downsampled) = downsample_path(&result.path, MAX_API_PATH_POINTS);
    let mut entries = vec![
        ("kind", Json::from(kind)),
        ("success", Json::Bool(result.success)),
        ("message", Json::from(result.message.as_str())),
        ("stages", Json::array(stages)),
        (
            "path",
            Json::array(path.iter().map(|q| array_f64(q)).collect()),
        ),
        ("path_downsampled", Json::Bool(downsampled)),
        ("path_valid", Json::Bool(result.success)),
    ];
    if let Some(trajectory) = &result.trajectory {
        entries.push(("trajectory", trajectory_json(trajectory)));
    }
    if let Some(validation) = &result.validation {
        entries.push((
            "validation",
            object(vec![
                ("valid", Json::Bool(validation.valid)),
                (
                    "max_velocity_ratio",
                    Json::number(validation.max_velocity_ratio),
                ),
                (
                    "max_acceleration_ratio",
                    Json::number(validation.max_acceleration_ratio),
                ),
                (
                    "max_position_jump",
                    Json::number(validation.max_position_jump),
                ),
                (
                    "violations",
                    Json::array(
                        validation
                            .violations
                            .iter()
                            .map(|message| Json::from(message.as_str()))
                            .collect(),
                    ),
                ),
            ]),
        ));
    }
    object(entries)
}

pub fn parse_reach_request(body: &str) -> Result<(Pose, Option<Vec<f64>>), String> {
    let value = kinetic_json::parse(body).map_err(|error| error.to_string())?;
    let target = value
        .get("target")
        .ok_or_else(|| "reach request needs a target".to_owned())?;
    let target = parse_pose(target, "target").map_err(|error: SceneError| error.message)?;
    let start = if value.get("q").is_some() {
        Some(parse_q_value(&value, "q")?)
    } else {
        None
    };
    Ok((target, start))
}

pub fn parse_pick_place_request(body: &str) -> Result<(Vec3, Vec3, Option<Vec<f64>>), String> {
    let value = kinetic_json::parse(body).map_err(|error| error.to_string())?;
    let object = parse_point(
        value
            .get("object")
            .ok_or_else(|| "pick/place request needs object coordinates".to_owned())?,
    )?;
    let place = parse_point(
        value
            .get("place")
            .ok_or_else(|| "pick/place request needs place coordinates".to_owned())?,
    )?;
    let start = if value.get("q").is_some() {
        Some(parse_q_value(&value, "q")?)
    } else {
        None
    };
    Ok((object, place, start))
}

pub fn parse_follow_request(body: &str) -> Result<(Vec<Pose>, Option<Vec<f64>>), String> {
    let value = kinetic_json::parse(body).map_err(|error| error.to_string())?;
    let waypoints = value
        .get("waypoints")
        .and_then(Json::as_array)
        .ok_or_else(|| "follow request needs waypoints".to_owned())?;
    if waypoints.is_empty() || waypoints.len() > 32 {
        return Err("follow request needs between 1 and 32 waypoints".to_owned());
    }
    let mut parsed = Vec::with_capacity(waypoints.len());
    for (index, waypoint) in waypoints.iter().enumerate() {
        parsed.push(
            parse_pose(waypoint, &format!("waypoint {}", index))
                .map_err(|error: SceneError| error.message)?,
        );
    }
    let start = if value.get("q").is_some() {
        Some(parse_q_value(&value, "q")?)
    } else {
        None
    };
    Ok((parsed, start))
}

pub fn scene_text(scenario: &Scenario) -> String {
    scenario.spec.to_json()
}

pub fn bad_request(message: &str) -> String {
    error_body(message)
}

/// Converts a 3D point request.
pub fn parse_point(value: &Json) -> Result<Vec3, String> {
    let array = value
        .as_array()
        .ok_or_else(|| "point must be an array of three numbers".to_owned())?;
    if array.len() != 3 {
        return Err("point must have three values".to_owned());
    }
    let mut values = [0.0f64; 3];
    for (index, item) in array.iter().enumerate() {
        values[index] = item
            .as_f64()
            .ok_or_else(|| "point values must be finite numbers".to_owned())?;
    }
    Ok(Vec3::new(values[0], values[1], values[2]))
}

/// Utility used by tests and the renderer for quaternion payloads.
pub fn quaternion_value(pose: Pose) -> Json {
    quat_json(pose.orientation)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::SceneSpec;
    use kinetic_model::robots;

    #[test]
    fn meta_lists_both_robots() {
        let meta = meta_json();
        let robots = meta.get("robots").and_then(Json::as_array).expect("robots");
        assert_eq!(robots.len(), 2);
        assert!(meta
            .get("default_scenes")
            .and_then(|v| v.get("mobile"))
            .is_some());
    }

    #[test]
    fn robot_descriptor_has_links_and_joints() {
        let robot = robots::arm6();
        let descriptor = robot_descriptor(&robot);
        assert_eq!(descriptor.get("dof").and_then(Json::as_i64), Some(6));
        assert_eq!(
            descriptor
                .get("links")
                .and_then(Json::as_array)
                .map(|v| v.len()),
            Some(7)
        );
        assert_eq!(
            descriptor
                .get("joints")
                .and_then(Json::as_array)
                .map(|v| v.len()),
            Some(6)
        );
    }

    #[test]
    fn fk_and_collision_payloads() {
        let scenario = Scenario::default_arm().expect("scenario");
        let q = scenario.spec.q.clone();
        let fk_payload = fk_json(&scenario.robot, &q).expect("fk");
        assert!(fk_payload.get("links").and_then(Json::as_array).is_some());
        assert!(fk_json(&scenario.robot, &[]).is_err());
        let check = check_json(&scenario, &q).expect("check");
        assert!(check.get("report").is_some());
    }

    #[test]
    fn ik_payload_reaches_fk_target() {
        let scenario = Scenario::default_arm().expect("scenario");
        let known = vec![0.4, 0.6, -0.9, 0.2, 0.5, 0.1];
        let target = fk(&scenario.robot, &known).expect("fk").ee_pose.to_pose();
        let payload = ik_json(&scenario, target, 3).expect("ik");
        assert_eq!(payload.get("success").and_then(Json::as_bool), Some(true));
        assert!(
            payload
                .get("position_error")
                .and_then(Json::as_f64)
                .unwrap_or(1.0)
                < 1e-6
        );
    }

    #[test]
    fn request_parsers_are_strict() {
        let scenario = Scenario::default_arm().expect("scenario");
        let q = parse_q_request("{\"q\":[0,0,0,0,0,0]}").expect("q");
        assert_eq!(q.len(), 6);
        assert!(parse_q_request("{}").is_err());
        assert!(parse_q_request("{\"q\":[]}").is_err());
        assert!(parse_q_request("{\"q\":[0,0,0,0,0,\"x\"]}").is_err());
        let target = fk(&scenario.robot, &scenario.spec.q)
            .expect("fk")
            .ee_pose
            .to_pose();
        let request = format!(
            "{{\"target\":{},\"seed\":4}}",
            kinetic_json::to_string(&pose_json(target))
        );
        let (parsed, seed) = parse_ik_request(&request, &scenario).expect("ik request");
        assert_eq!(seed, 4);
        assert!(parsed.position.distance(target.position) < 1e-9);
        assert!(parse_ik_request("{\"target\":{\"position\":[0,0,0]}}", &scenario).is_ok());
        assert!(parse_ik_request("{\"target\":{}}", &scenario).is_err());
    }

    #[test]
    fn downsampling_keeps_endpoints() {
        let (indices, downsampled) = downsample_indices(100, 10);
        assert!(downsampled);
        assert_eq!(indices.first(), Some(&0));
        assert_eq!(indices.last(), Some(&99));
        assert!(indices.len() <= 10);
        let (short, downsampled) = downsample_indices(5, 10);
        assert!(!downsampled);
        assert_eq!(short, vec![0, 1, 2, 3, 4]);
        assert_eq!(downsample_indices(0, 10).0, Vec::<usize>::new());
    }

    #[test]
    fn scene_text_round_trips() {
        let scenario = Scenario::default_mobile().expect("scenario");
        let text = scene_text(&scenario);
        let parsed = SceneSpec::from_json(&text).expect("parse");
        assert_eq!(parsed, scenario.spec);
    }
}
