//! Studio scene format, validation and construction.

use kinetic_collision::{CollisionOptions, CollisionReport, CollisionWorld, WorldObject};
use kinetic_json::{parse, to_string, Json};
use kinetic_model::geometry::{Collider, Mesh, Shape};
use kinetic_model::math::{Pose, Quat, Transform, Vec3};
use kinetic_model::robot::Robot;
use kinetic_model::robots::{builtin_robot, default_config, BUILTIN_ROBOTS};
use kinetic_plan::{
    PipelineOptions, PlannerSelection, PrmOptions, RrtOptions, RrtStarOptions, SmoothOptions,
    TimeOptions,
};
use std::fmt;

/// Maximum obstacles accepted in one Studio scene.
pub const MAX_SCENE_OBSTACLES: usize = 128;

/// A scene validation error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SceneError {
    pub message: String,
}

impl SceneError {
    pub fn new(message: impl Into<String>) -> SceneError {
        SceneError {
            message: message.into(),
        }
    }
}

impl fmt::Display for SceneError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for SceneError {}

/// The goal of a Studio scene.
#[derive(Clone, Debug, PartialEq)]
pub enum GoalSpec {
    Joints(Vec<f64>),
    Pose(Pose),
}

/// A named obstacle specification.
#[derive(Clone, Debug, PartialEq)]
pub struct ObstacleSpec {
    pub name: String,
    pub shape: Shape,
    pub pose: Transform,
    pub velocity: Vec3,
}

/// Planner selection exposed to the Studio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlannerKind {
    Rrt,
    RrtStar,
    Prm,
}

impl PlannerKind {
    pub fn name(self) -> &'static str {
        match self {
            PlannerKind::Rrt => "rrt",
            PlannerKind::RrtStar => "rrt_star",
            PlannerKind::Prm => "prm",
        }
    }

    fn parse(text: &str) -> Option<PlannerKind> {
        match text {
            "rrt" => Some(PlannerKind::Rrt),
            "rrt_star" | "rrt*" => Some(PlannerKind::RrtStar),
            "prm" => Some(PlannerKind::Prm),
            _ => None,
        }
    }
}

/// Planner and trajectory settings included in a scene.
#[derive(Clone, Debug, PartialEq)]
pub struct PlannerSpec {
    pub kind: PlannerKind,
    pub seed: u64,
    pub max_iterations: usize,
    pub max_nodes: usize,
    pub step_size: f64,
    pub goal_bias: f64,
    pub goal_connect_radius: f64,
    pub samples: usize,
    pub neighbors: usize,
    pub rewire_radius: f64,
    pub extra_iterations: usize,
    pub smooth_iterations: usize,
    pub velocity_fraction: f64,
    pub acceleration_fraction: f64,
}

impl Default for PlannerSpec {
    fn default() -> PlannerSpec {
        PlannerSpec {
            kind: PlannerKind::RrtStar,
            seed: 7,
            max_iterations: 12_000,
            max_nodes: 8_000,
            step_size: 0.35,
            goal_bias: 0.15,
            goal_connect_radius: 0.8,
            samples: 900,
            neighbors: 10,
            rewire_radius: 0.7,
            extra_iterations: 120,
            smooth_iterations: 300,
            velocity_fraction: 0.7,
            acceleration_fraction: 0.5,
        }
    }
}

impl PlannerSpec {
    pub fn pipeline_options(&self) -> PipelineOptions {
        let planner = match self.kind {
            PlannerKind::Rrt => PlannerSelection::Rrt(RrtOptions {
                max_iterations: self.max_iterations,
                max_nodes: self.max_nodes,
                step_size: self.step_size,
                goal_bias: self.goal_bias,
                seed: self.seed,
                edge_resolution: 0.02,
                goal_connect_radius: self.goal_connect_radius,
            }),
            PlannerKind::RrtStar => PlannerSelection::RrtStar(RrtStarOptions {
                rrt: RrtOptions {
                    max_iterations: self.max_iterations,
                    max_nodes: self.max_nodes,
                    step_size: self.step_size,
                    goal_bias: self.goal_bias,
                    seed: self.seed,
                    edge_resolution: 0.02,
                    goal_connect_radius: self.goal_connect_radius,
                },
                rewire_radius: self.rewire_radius,
                extra_iterations: self.extra_iterations,
            }),
            PlannerKind::Prm => PlannerSelection::Prm(PrmOptions {
                samples: self.samples,
                neighbors: self.neighbors,
                connection_radius: 1.2,
                seed: self.seed,
                edge_resolution: 0.02,
                max_edges: 20_000,
            }),
        };
        PipelineOptions {
            planner,
            smooth: SmoothOptions {
                max_iterations: self.smooth_iterations,
                seed: self.seed ^ 0x534d_4f4f_5448,
                edge_resolution: 0.02,
                blend_radius: 0.1,
                blend_steps: 5,
            },
            time: TimeOptions {
                path_resolution: 0.025,
                velocity_fraction: self.velocity_fraction,
                acceleration_fraction: self.acceleration_fraction,
                time_step: 0.04,
                max_dilation_steps: 40,
            },
            final_validation_resolution: 0.02,
        }
    }

    pub fn to_value(&self) -> Json {
        Json::object(vec![
            ("kind".into(), Json::from(self.kind.name())),
            ("seed".into(), Json::from(self.seed)),
            ("max_iterations".into(), Json::from(self.max_iterations)),
            ("max_nodes".into(), Json::from(self.max_nodes)),
            ("step_size".into(), Json::number(self.step_size)),
            ("goal_bias".into(), Json::number(self.goal_bias)),
            (
                "goal_connect_radius".into(),
                Json::number(self.goal_connect_radius),
            ),
            ("samples".into(), Json::from(self.samples)),
            ("neighbors".into(), Json::from(self.neighbors)),
            ("rewire_radius".into(), Json::number(self.rewire_radius)),
            ("extra_iterations".into(), Json::from(self.extra_iterations)),
            (
                "smooth_iterations".into(),
                Json::from(self.smooth_iterations),
            ),
            (
                "velocity_fraction".into(),
                Json::number(self.velocity_fraction),
            ),
            (
                "acceleration_fraction".into(),
                Json::number(self.acceleration_fraction),
            ),
        ])
    }
}

/// A complete editable scene.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneSpec {
    pub name: String,
    pub robot: String,
    pub q: Vec<f64>,
    pub goal: GoalSpec,
    pub obstacles: Vec<ObstacleSpec>,
    pub planner: PlannerSpec,
}

impl SceneSpec {
    pub fn default_arm() -> SceneSpec {
        SceneSpec {
            name: "arm6-demo".to_owned(),
            robot: "arm6".to_owned(),
            q: default_config("arm6").unwrap_or_else(|| vec![0.0; 6]),
            goal: GoalSpec::Joints(vec![-0.25, 0.85, -0.95, 0.35, 0.55, 0.2]),
            obstacles: vec![
                ObstacleSpec {
                    name: "crate".to_owned(),
                    shape: Shape::box_shape(Vec3::new(0.16, 0.16, 0.18)),
                    pose: Transform::from_translation(Vec3::new(0.85, 0.55, 0.55)),
                    velocity: Vec3::ZERO,
                },
                ObstacleSpec {
                    name: "ball".to_owned(),
                    shape: Shape::sphere(0.14),
                    pose: Transform::from_translation(Vec3::new(0.45, -0.75, 0.85)),
                    velocity: Vec3::ZERO,
                },
            ],
            planner: PlannerSpec::default(),
        }
    }

    pub fn default_mobile() -> SceneSpec {
        SceneSpec {
            name: "mobile-demo".to_owned(),
            robot: "mobile".to_owned(),
            q: default_config("mobile").unwrap_or_else(|| vec![0.0; 6]),
            goal: GoalSpec::Joints(vec![1.4, 0.8, 0.7, 0.2, -0.5, 0.2]),
            obstacles: vec![
                ObstacleSpec {
                    name: "bench".to_owned(),
                    shape: Shape::box_shape(Vec3::new(0.45, 0.3, 0.22)),
                    pose: Transform::from_translation(Vec3::new(2.3, 1.2, 0.22)),
                    velocity: Vec3::ZERO,
                },
                ObstacleSpec {
                    name: "cart".to_owned(),
                    shape: Shape::capsule(0.14, 0.22),
                    pose: Transform::from_translation(Vec3::new(-0.9, -0.95, 0.36)),
                    velocity: Vec3::new(0.0, 0.15, 0.0),
                },
            ],
            planner: PlannerSpec::default(),
        }
    }

    pub fn defaults_for(robot: &str) -> Option<SceneSpec> {
        match robot {
            "arm6" => Some(SceneSpec::default_arm()),
            "mobile" => Some(SceneSpec::default_mobile()),
            _ => None,
        }
    }

    pub fn from_json(text: &str) -> Result<SceneSpec, SceneError> {
        let value = parse(text).map_err(|error| SceneError::new(error.to_string()))?;
        SceneSpec::from_value(&value)
    }

    pub fn from_value(value: &Json) -> Result<SceneSpec, SceneError> {
        let object = value
            .as_object()
            .ok_or_else(|| SceneError::new("scene must be a JSON object"))?;
        let _ = object;
        let robot = string_field(value, "robot", None)?;
        if !BUILTIN_ROBOTS.contains(&robot.as_str()) {
            return Err(SceneError::new(format!(
                "unknown robot `{}`; expected one of {:?}",
                robot, BUILTIN_ROBOTS
            )));
        }
        let robot_model =
            builtin_robot(&robot).ok_or_else(|| SceneError::new("built-in robot unavailable"))?;
        let name = string_field(value, "name", Some(&robot)).unwrap_or_else(|_| robot.clone());
        let q = if value.get("q").is_some() {
            number_array(value.get("q"), "q", robot_model.dof())?
        } else {
            default_config(&robot)
                .ok_or_else(|| SceneError::new("missing default configuration"))?
        };
        if q.len() != robot_model.dof() {
            return Err(SceneError::new(format!(
                "q has {} values, robot `{}` needs {}",
                q.len(),
                robot,
                robot_model.dof()
            )));
        }
        let goal_q = value.get("goal_q");
        let goal_pose = value.get("goal_pose");
        let goal = match (goal_q, goal_pose) {
            (Some(_), Some(_)) => {
                return Err(SceneError::new(
                    "scene must not contain both goal_q and goal_pose",
                ))
            }
            (Some(goal), None) => {
                GoalSpec::Joints(number_array(Some(goal), "goal_q", robot_model.dof())?)
            }
            (None, Some(goal)) => GoalSpec::Pose(parse_pose(goal, "goal_pose")?),
            (None, None) => {
                if let Some(default) = default_config(&robot) {
                    GoalSpec::Joints(default)
                } else {
                    return Err(SceneError::new("scene needs goal_q or goal_pose"));
                }
            }
        };
        let mut obstacles = Vec::new();
        if let Some(list) = value.get("obstacles") {
            let items = list
                .as_array()
                .ok_or_else(|| SceneError::new("obstacles must be an array"))?;
            if items.len() > MAX_SCENE_OBSTACLES {
                return Err(SceneError::new(format!(
                    "scene has {} obstacles, limit is {}",
                    items.len(),
                    MAX_SCENE_OBSTACLES
                )));
            }
            for (index, item) in items.iter().enumerate() {
                obstacles.push(parse_obstacle(item, index)?);
            }
        }
        for a in 0..obstacles.len() {
            for b in (a + 1)..obstacles.len() {
                if obstacles[a].name == obstacles[b].name {
                    return Err(SceneError::new(format!(
                        "duplicate obstacle name `{}`",
                        obstacles[a].name
                    )));
                }
            }
        }
        let planner = match value.get("planner") {
            Some(value) => parse_planner(value)?,
            None => PlannerSpec::default(),
        };
        validate_planner(&planner)?;
        let scene = SceneSpec {
            name,
            robot,
            q,
            goal,
            obstacles,
            planner,
        };
        scene.validate(&robot_model)?;
        Ok(scene)
    }

    /// Validates configuration and goal against a robot model.
    pub fn validate(&self, robot: &Robot) -> Result<(), SceneError> {
        if self.name.is_empty() || self.name.len() > 128 {
            return Err(SceneError::new(
                "scene name must contain between 1 and 128 bytes",
            ));
        }
        if self.robot != robot.name {
            return Err(SceneError::new("scene robot does not match the model"));
        }
        if self.obstacles.len() > MAX_SCENE_OBSTACLES {
            return Err(SceneError::new(format!(
                "scene has {} obstacles, limit is {}",
                self.obstacles.len(),
                MAX_SCENE_OBSTACLES
            )));
        }
        robot
            .validate_config(&self.q)
            .map_err(|error| SceneError::new(format!("q: {}", error.message)))?;
        match &self.goal {
            GoalSpec::Joints(q) => {
                if q.len() != robot.dof() {
                    return Err(SceneError::new(format!(
                        "goal_q has {} values, robot needs {}",
                        q.len(),
                        robot.dof()
                    )));
                }
                robot
                    .validate_config(q)
                    .map_err(|error| SceneError::new(format!("goal_q: {}", error.message)))?;
            }
            GoalSpec::Pose(pose) => {
                if !pose.is_finite() {
                    return Err(SceneError::new("goal pose must be finite"));
                }
                if pose.orientation.normalized().is_none() {
                    return Err(SceneError::new("goal orientation is degenerate"));
                }
            }
        }
        for obstacle in &self.obstacles {
            if obstacle.name.is_empty() || obstacle.name.len() > 128 {
                return Err(SceneError::new("obstacle name must be 1..128 bytes"));
            }
            obstacle.shape.validate().map_err(|error| {
                SceneError::new(format!("obstacle `{}`: {}", obstacle.name, error.message))
            })?;
            if !obstacle.pose.is_finite() || !obstacle.velocity.is_finite() {
                return Err(SceneError::new(format!(
                    "obstacle `{}` pose or velocity is not finite",
                    obstacle.name
                )));
            }
        }
        validate_planner(&self.planner)?;
        Ok(())
    }

    pub fn to_json(&self) -> String {
        to_string(&self.to_value())
    }

    pub fn to_value(&self) -> Json {
        let mut entries = vec![
            ("name".into(), Json::from(self.name.as_str())),
            ("robot".into(), Json::from(self.robot.as_str())),
            (
                "q".into(),
                Json::array(self.q.iter().map(|value| Json::number(*value)).collect()),
            ),
            (
                "obstacles".into(),
                Json::array(self.obstacles.iter().map(ObstacleSpec::to_value).collect()),
            ),
            ("planner".into(), self.planner.to_value()),
        ];
        match &self.goal {
            GoalSpec::Joints(q) => entries.push((
                "goal_q".into(),
                Json::array(q.iter().map(|value| Json::number(*value)).collect()),
            )),
            GoalSpec::Pose(pose) => entries.push(("goal_pose".into(), pose_to_value(*pose))),
        }
        Json::object(entries)
    }
}

impl ObstacleSpec {
    pub fn to_value(&self) -> Json {
        Json::object(vec![
            ("name".into(), Json::from(self.name.as_str())),
            ("shape".into(), shape_to_value(&self.shape)),
            ("pose".into(), pose_to_value(self.pose.to_pose())),
            (
                "velocity".into(),
                Json::array(vec![
                    Json::number(self.velocity.x),
                    Json::number(self.velocity.y),
                    Json::number(self.velocity.z),
                ]),
            ),
        ])
    }

    pub fn world_object(&self) -> Result<WorldObject, SceneError> {
        WorldObject::new(
            self.name.clone(),
            Collider::new(self.shape.clone(), self.pose),
            self.velocity,
        )
        .map_err(|error| SceneError::new(error.message))
    }
}

/// A validated scene with its robot and collision world.
#[derive(Clone, Debug)]
pub struct Scenario {
    pub spec: SceneSpec,
    pub robot: Robot,
    pub world: CollisionWorld,
}

impl Scenario {
    pub fn build(spec: SceneSpec) -> Result<Scenario, SceneError> {
        let robot = builtin_robot(&spec.robot)
            .ok_or_else(|| SceneError::new(format!("unknown robot `{}`", spec.robot)))?;
        spec.validate(&robot)?;
        let mut objects = Vec::with_capacity(spec.obstacles.len());
        for obstacle in &spec.obstacles {
            objects.push(obstacle.world_object()?);
        }
        let world = CollisionWorld::new(objects).map_err(|error| SceneError::new(error.message))?;
        Ok(Scenario { spec, robot, world })
    }

    pub fn from_json(text: &str) -> Result<Scenario, SceneError> {
        Scenario::build(SceneSpec::from_json(text)?)
    }

    pub fn default_arm() -> Result<Scenario, SceneError> {
        Scenario::build(SceneSpec::default_arm())
    }

    pub fn default_mobile() -> Result<Scenario, SceneError> {
        Scenario::build(SceneSpec::default_mobile())
    }

    pub fn space(&self) -> kinetic_plan::CollisionSpace {
        kinetic_plan::CollisionSpace::new(
            self.robot.clone(),
            self.world.clone(),
            CollisionOptions {
                margin: 0.005,
                max_reported_pairs: 64,
                include_self: true,
            },
        )
    }

    pub fn check(&self, q: &[f64]) -> Result<CollisionReport, SceneError> {
        self.world
            .check_robot(
                &self.robot,
                q,
                CollisionOptions {
                    margin: 0.005,
                    max_reported_pairs: 64,
                    include_self: true,
                },
            )
            .map_err(|error| SceneError::new(error.message))
    }

    pub fn pipeline_options(&self) -> PipelineOptions {
        self.spec.planner.pipeline_options()
    }
}

fn validate_planner(planner: &PlannerSpec) -> Result<(), SceneError> {
    if planner.max_iterations == 0 || planner.max_iterations > 1_000_000 {
        return Err(SceneError::new("max_iterations must be 1..1000000"));
    }
    if planner.max_nodes == 0 || planner.max_nodes > 200_000 {
        return Err(SceneError::new("max_nodes must be 1..200000"));
    }
    if !planner.step_size.is_finite() || planner.step_size <= 0.0 || planner.step_size > 4.0 {
        return Err(SceneError::new("step_size must be in (0, 4]"));
    }
    if !planner.goal_bias.is_finite() || !(0.0..=1.0).contains(&planner.goal_bias) {
        return Err(SceneError::new("goal_bias must be in [0, 1]"));
    }
    if !planner.goal_connect_radius.is_finite()
        || planner.goal_connect_radius <= 0.0
        || planner.goal_connect_radius > 10.0
    {
        return Err(SceneError::new("goal_connect_radius must be in (0, 10]"));
    }
    if planner.samples == 0 || planner.samples > 20_000 {
        return Err(SceneError::new("samples must be 1..20000"));
    }
    if planner.neighbors == 0 || planner.neighbors > 128 {
        return Err(SceneError::new("neighbors must be 1..128"));
    }
    if !planner.rewire_radius.is_finite() || planner.rewire_radius <= 0.0 {
        return Err(SceneError::new("rewire_radius must be positive"));
    }
    if !planner.velocity_fraction.is_finite() || !(0.01..=1.0).contains(&planner.velocity_fraction)
    {
        return Err(SceneError::new("velocity_fraction must be in [0.01, 1]"));
    }
    if !planner.acceleration_fraction.is_finite()
        || !(0.01..=1.0).contains(&planner.acceleration_fraction)
    {
        return Err(SceneError::new(
            "acceleration_fraction must be in [0.01, 1]",
        ));
    }
    Ok(())
}

fn string_field(value: &Json, key: &str, default: Option<&str>) -> Result<String, SceneError> {
    match value.get(key) {
        Some(item) => item
            .as_str()
            .map(str::to_owned)
            .ok_or_else(|| SceneError::new(format!("{} must be a string", key))),
        None => default
            .map(str::to_owned)
            .ok_or_else(|| SceneError::new(format!("missing string field `{}`", key))),
    }
}

fn number_array(value: Option<&Json>, name: &str, length: usize) -> Result<Vec<f64>, SceneError> {
    let array = value
        .ok_or_else(|| SceneError::new(format!("missing array `{}`", name)))?
        .as_array()
        .ok_or_else(|| SceneError::new(format!("{} must be an array", name)))?;
    if array.len() != length {
        return Err(SceneError::new(format!(
            "{} must have {} numbers",
            name, length
        )));
    }
    let mut output = Vec::with_capacity(length);
    for (index, item) in array.iter().enumerate() {
        let number = item.as_f64().ok_or_else(|| {
            SceneError::new(format!("{}[{}] must be a finite number", name, index))
        })?;
        output.push(number);
    }
    Ok(output)
}

fn vector3(value: Option<&Json>, name: &str) -> Result<Vec3, SceneError> {
    let array = number_array(value, name, 3)?;
    Ok(Vec3::new(array[0], array[1], array[2]))
}

fn quaternion(value: Option<&Json>, name: &str) -> Result<Quat, SceneError> {
    let array = number_array(value, name, 4)?;
    let quaternion = Quat::new(array[0], array[1], array[2], array[3]);
    quaternion
        .normalized()
        .ok_or_else(|| SceneError::new(format!("{} is degenerate", name)))
}

pub(crate) fn parse_pose(value: &Json, name: &str) -> Result<Pose, SceneError> {
    if !matches!(value, Json::Object(_)) {
        return Err(SceneError::new(format!("{} must be an object", name)));
    }
    let position = vector3(value.get("position"), &format!("{}.position", name))?;
    let orientation = if value.get("orientation").is_some() {
        quaternion(value.get("orientation"), &format!("{}.orientation", name))?
    } else if value.get("rpy").is_some() {
        let rpy = number_array(value.get("rpy"), &format!("{}.rpy", name), 3)?;
        Quat::from_mat3(kinetic_model::math::Mat3::from_euler_rpy(
            rpy[0], rpy[1], rpy[2],
        ))
    } else {
        Quat::IDENTITY
    };
    Ok(Pose::new(position, orientation))
}

fn pose_to_value(pose: Pose) -> Json {
    Json::object(vec![
        (
            "position".into(),
            Json::array(vec![
                Json::number(pose.position.x),
                Json::number(pose.position.y),
                Json::number(pose.position.z),
            ]),
        ),
        (
            "orientation".into(),
            Json::array(vec![
                Json::number(pose.orientation.w),
                Json::number(pose.orientation.x),
                Json::number(pose.orientation.y),
                Json::number(pose.orientation.z),
            ]),
        ),
    ])
}

fn parse_obstacle(value: &Json, index: usize) -> Result<ObstacleSpec, SceneError> {
    let name = string_field(value, "name", Some(&format!("obstacle_{}", index)))
        .map_err(|_| SceneError::new(format!("obstacle {} must have a string name", index)))?;
    let shape = parse_shape(
        value
            .get("shape")
            .ok_or_else(|| SceneError::new(format!("obstacle `{}` needs a shape", name)))?,
        &name,
    )?;
    let pose = if let Some(pose) = value.get("pose") {
        Transform::from_pose(parse_pose(pose, &format!("obstacle `{}` pose", name))?)
    } else {
        let position = vector3(
            value.get("position"),
            &format!("obstacle `{}` position", name),
        )
        .unwrap_or(Vec3::ZERO);
        let rotation = if value.get("orientation").is_some() {
            quaternion(
                value.get("orientation"),
                &format!("obstacle `{}` orientation", name),
            )?
        } else if value.get("rpy").is_some() {
            let rpy = number_array(value.get("rpy"), &format!("obstacle `{}` rpy", name), 3)?;
            Quat::from_mat3(kinetic_model::math::Mat3::from_euler_rpy(
                rpy[0], rpy[1], rpy[2],
            ))
        } else {
            Quat::IDENTITY
        };
        Transform::from_pose(Pose::new(position, rotation))
    };
    let velocity = if value.get("velocity").is_some() {
        vector3(
            value.get("velocity"),
            &format!("obstacle `{}` velocity", name),
        )?
    } else {
        Vec3::ZERO
    };
    Ok(ObstacleSpec {
        name,
        shape,
        pose,
        velocity,
    })
}

fn parse_shape(value: &Json, obstacle_name: &str) -> Result<Shape, SceneError> {
    if !matches!(value, Json::Object(_)) {
        return Err(SceneError::new(format!(
            "obstacle `{}` shape must be an object",
            obstacle_name
        )));
    }
    let kind = value
        .get("kind")
        .and_then(Json::as_str)
        .ok_or_else(|| SceneError::new(format!("obstacle `{}` shape needs kind", obstacle_name)))?;
    match kind {
        "sphere" => {
            let radius = value
                .get("radius")
                .and_then(Json::as_f64)
                .ok_or_else(|| SceneError::new("sphere needs a finite radius"))?;
            Ok(Shape::sphere(radius))
        }
        "capsule" => {
            let radius = value
                .get("radius")
                .and_then(Json::as_f64)
                .ok_or_else(|| SceneError::new("capsule needs a finite radius"))?;
            let half_height = value
                .get("half_height")
                .and_then(Json::as_f64)
                .ok_or_else(|| SceneError::new("capsule needs a finite half_height"))?;
            Ok(Shape::capsule(radius, half_height))
        }
        "box" => {
            let half_extents = vector3(value.get("half_extents"), "box half_extents")?;
            Ok(Shape::box_shape(half_extents))
        }
        "mesh" => {
            let vertices_value = value
                .get("vertices")
                .and_then(Json::as_array)
                .ok_or_else(|| SceneError::new("mesh needs a vertices array"))?;
            if vertices_value.len() > kinetic_model::geometry::MAX_MESH_VERTICES {
                return Err(SceneError::new("mesh has too many vertices"));
            }
            let mut vertices = Vec::with_capacity(vertices_value.len());
            for (index, item) in vertices_value.iter().enumerate() {
                vertices.push(vector3(Some(item), &format!("mesh vertex {}", index))?);
            }
            let triangles_value = value
                .get("triangles")
                .and_then(Json::as_array)
                .ok_or_else(|| SceneError::new("mesh needs a triangles array"))?;
            if triangles_value.len() > kinetic_model::geometry::MAX_MESH_TRIANGLES {
                return Err(SceneError::new("mesh has too many triangles"));
            }
            let mut triangles = Vec::with_capacity(triangles_value.len());
            for item in triangles_value {
                let indices = item
                    .as_array()
                    .ok_or_else(|| SceneError::new("mesh triangle must be an array"))?;
                if indices.len() != 3 {
                    return Err(SceneError::new("mesh triangle needs three indices"));
                }
                let mut triangle = [0u32; 3];
                for (slot, index_value) in indices.iter().enumerate() {
                    let value = index_value
                        .as_f64()
                        .ok_or_else(|| SceneError::new("mesh index must be a number"))?;
                    if value < 0.0 || value.fract() != 0.0 || value > u32::MAX as f64 {
                        return Err(SceneError::new("mesh index must be a non-negative integer"));
                    }
                    triangle[slot] = value as u32;
                }
                triangles.push(triangle);
            }
            let mesh = Mesh::new(vertices, triangles)
                .map_err(|error| SceneError::new(format!("mesh: {}", error.message)))?;
            Ok(Shape::mesh(mesh))
        }
        _ => Err(SceneError::new(format!("unknown shape kind `{}`", kind))),
    }
}

pub(crate) fn shape_to_value(shape: &Shape) -> Json {
    match shape {
        Shape::Sphere { radius } => Json::object(vec![
            ("kind".into(), Json::from("sphere")),
            ("radius".into(), Json::number(*radius)),
        ]),
        Shape::Capsule {
            radius,
            half_height,
        } => Json::object(vec![
            ("kind".into(), Json::from("capsule")),
            ("radius".into(), Json::number(*radius)),
            ("half_height".into(), Json::number(*half_height)),
        ]),
        Shape::Box { half_extents } => Json::object(vec![
            ("kind".into(), Json::from("box")),
            (
                "half_extents".into(),
                Json::array(vec![
                    Json::number(half_extents.x),
                    Json::number(half_extents.y),
                    Json::number(half_extents.z),
                ]),
            ),
        ]),
        Shape::Mesh(mesh) => Json::object(vec![
            ("kind".into(), Json::from("mesh")),
            (
                "vertices".into(),
                Json::array(
                    mesh.vertices
                        .iter()
                        .map(|vertex| {
                            Json::array(vec![
                                Json::number(vertex.x),
                                Json::number(vertex.y),
                                Json::number(vertex.z),
                            ])
                        })
                        .collect(),
                ),
            ),
            (
                "triangles".into(),
                Json::array(
                    mesh.triangles
                        .iter()
                        .map(|triangle| {
                            Json::array(vec![
                                Json::from(triangle[0] as usize),
                                Json::from(triangle[1] as usize),
                                Json::from(triangle[2] as usize),
                            ])
                        })
                        .collect(),
                ),
            ),
        ]),
    }
}

fn parse_planner(value: &Json) -> Result<PlannerSpec, SceneError> {
    let defaults = PlannerSpec::default();
    let kind = value
        .get("kind")
        .and_then(Json::as_str)
        .and_then(PlannerKind::parse)
        .ok_or_else(|| SceneError::new("planner.kind must be rrt, rrt_star or prm"))?;
    let number = |name: &str, default: f64| -> Result<f64, SceneError> {
        match value.get(name) {
            Some(item) => item
                .as_f64()
                .ok_or_else(|| SceneError::new(format!("planner.{} must be a number", name))),
            None => Ok(default),
        }
    };
    let integer = |name: &str, default: usize| -> Result<usize, SceneError> {
        match value.get(name) {
            Some(item) => {
                let number = item
                    .as_f64()
                    .ok_or_else(|| SceneError::new(format!("planner.{} must be a number", name)))?;
                if number < 0.0 || number > usize::MAX as f64 || number.fract() != 0.0 {
                    return Err(SceneError::new(format!(
                        "planner.{} must be a non-negative integer",
                        name
                    )));
                }
                Ok(number as usize)
            }
            None => Ok(default),
        }
    };
    let seed = match value.get("seed") {
        Some(item) => {
            let number = item
                .as_f64()
                .ok_or_else(|| SceneError::new("planner.seed must be a number"))?;
            if number < 0.0 || number > 9_007_199_254_740_991.0 || number.fract() != 0.0 {
                return Err(SceneError::new(
                    "planner.seed must be a safe non-negative integer",
                ));
            }
            number as u64
        }
        None => defaults.seed,
    };
    Ok(PlannerSpec {
        kind,
        seed,
        max_iterations: integer("max_iterations", defaults.max_iterations)?,
        max_nodes: integer("max_nodes", defaults.max_nodes)?,
        step_size: number("step_size", defaults.step_size)?,
        goal_bias: number("goal_bias", defaults.goal_bias)?,
        goal_connect_radius: number("goal_connect_radius", defaults.goal_connect_radius)?,
        samples: integer("samples", defaults.samples)?,
        neighbors: integer("neighbors", defaults.neighbors)?,
        rewire_radius: number("rewire_radius", defaults.rewire_radius)?,
        extra_iterations: integer("extra_iterations", defaults.extra_iterations)?,
        smooth_iterations: integer("smooth_iterations", defaults.smooth_iterations)?,
        velocity_fraction: number("velocity_fraction", defaults.velocity_fraction)?,
        acceleration_fraction: number("acceleration_fraction", defaults.acceleration_fraction)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinetic_plan::MotionSpace;

    #[test]
    fn default_scenes_are_valid_and_round_trip() {
        for scene in [SceneSpec::default_arm(), SceneSpec::default_mobile()] {
            let scenario = Scenario::build(scene.clone()).expect("scenario");
            assert_eq!(scenario.robot.name, scene.robot);
            let rendered = scene.to_json();
            let parsed = SceneSpec::from_json(&rendered).expect("round trip");
            assert_eq!(parsed, scene);
            let check = scenario.check(&scene.q).expect("check");
            assert!(!check.colliding, "{:?}", check);
        }
    }

    #[test]
    fn default_scenes_have_plannable_configurations() {
        for scene in [SceneSpec::default_arm(), SceneSpec::default_mobile()] {
            let scenario = Scenario::build(scene.clone()).expect("scenario");
            let GoalSpec::Joints(goal) = &scene.goal else {
                panic!("expected joint goal");
            };
            let space = scenario.space();
            assert!(space.is_valid(&scene.q));
            assert!(space.is_valid(goal));
        }
    }

    #[test]
    fn pose_goal_round_trips() {
        let mut scene = SceneSpec::default_arm();
        scene.goal = GoalSpec::Pose(Pose::from_xyz_rpy(0.4, 0.1, 1.1, 0.2, 0.3, 0.4));
        let scenario = Scenario::build(scene.clone()).expect("scenario");
        assert_eq!(scenario.spec.goal, scene.goal);
        let parsed = SceneSpec::from_json(&scene.to_json()).expect("parse");
        assert_eq!(parsed.goal, scene.goal);
    }

    #[test]
    fn rejects_bad_scenes() {
        let cases = [
            "{}",
            "[]",
            "{\"robot\":\"unknown\"}",
            "{\"robot\":\"arm6\",\"q\":[0,0]}",
            "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,99]}",
            "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0]}",
            "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0,0],\"goal_pose\":{}}",
            "{\"robot\":\"arm6\",\"obstacles\":[{\"name\":\"a\",\"shape\":{\"kind\":\"sphere\",\"radius\":0}},{\"name\":\"a\",\"shape\":{\"kind\":\"sphere\",\"radius\":1}}]}",
            "{\"robot\":\"arm6\",\"obstacles\":[{\"name\":\"a\",\"shape\":{\"kind\":\"cone\"}}]}",
            "{\"robot\":\"arm6\",\"planner\":{\"kind\":\"magic\"}}",
        ];
        for text in cases {
            assert!(SceneSpec::from_json(text).is_err(), "accepted {}", text);
        }
    }

    #[test]
    fn parses_obstacle_forms_and_mesh() {
        let mesh_scene = SceneSpec::from_json(
            "{\"robot\":\"arm6\",\"q\":[0,0.3,-0.5,0,0.4,0],\"goal_q\":[0,0.4,-0.6,0,0.4,0],\"obstacles\":[{\"name\":\"tri\",\"shape\":{\"kind\":\"mesh\",\"vertices\":[[0,0,0],[1,0,0],[0,1,0]],\"triangles\":[[0,1,2]]},\"position\":[0.5,0.5,0.5],\"rpy\":[0,0,0.3],\"velocity\":[0.1,0,0]}]}",
        )
        .expect("scene");
        assert_eq!(mesh_scene.obstacles.len(), 1);
        assert!(matches!(mesh_scene.obstacles[0].shape, Shape::Mesh(_)));
        let scenario = Scenario::build(mesh_scene).expect("scenario");
        assert_eq!(scenario.world.object_count(), 1);
        assert_eq!(scenario.world.dynamic_count(), 1);
    }

    #[test]
    fn planner_specs_validate_and_serialize() {
        let mut planner = PlannerSpec::default();
        planner.kind = PlannerKind::Prm;
        planner.samples = 0;
        let mut scene = SceneSpec::default_arm();
        scene.planner = planner;
        assert!(SceneSpec::from_json(&scene.to_json()).is_err());
        scene.planner = PlannerSpec::default();
        scene.planner.kind = PlannerKind::Prm;
        scene.planner.samples = 500;
        let parsed = SceneSpec::from_json(&scene.to_json()).expect("parse");
        assert_eq!(parsed.planner.kind, PlannerKind::Prm);
        assert_eq!(parsed.planner.samples, 500);
    }

    #[test]
    fn too_many_obstacles_are_rejected() {
        let mut scene = SceneSpec::default_arm();
        for index in 0..=MAX_SCENE_OBSTACLES {
            scene.obstacles.push(ObstacleSpec {
                name: format!("obs_{}", index),
                shape: Shape::sphere(0.1),
                pose: Transform::from_translation(Vec3::new(3.0, 0.0, 0.0)),
                velocity: Vec3::ZERO,
            });
        }
        assert!(Scenario::build(scene).is_err());
    }
}
