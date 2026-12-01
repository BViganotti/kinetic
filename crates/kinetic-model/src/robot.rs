//! Kinematic trees: links, joints, limits and validated robot models.
//!
//! A [`Robot`] can only be produced by [`RobotBuilder::build`], which validates
//! the tree, names, dimensions and limits and assigns deterministic
//! configuration indices. A planar mobile base contributes three leading
//! configuration values `(x, y, yaw)`; arm joints follow in depth-first order.

use crate::error::{ModelError, ModelResult};
use crate::geometry::Collider;
use crate::math::{wrap_angle, Transform, Vec3};

/// Maximum number of links in one robot.
pub const MAX_LINKS: usize = 128;
/// Maximum number of joints in one robot.
pub const MAX_JOINTS: usize = 255;
/// Maximum number of configuration variables accepted by planners.
pub const MAX_DOF: usize = 32;
/// Maximum colliders attached to one link.
pub const MAX_LINK_COLLIDERS: usize = 32;

/// A validated one-dimensional joint limit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub lower: f64,
    pub upper: f64,
    pub max_velocity: f64,
    pub max_acceleration: f64,
}

impl Limits {
    pub fn try_new(
        lower: f64,
        upper: f64,
        max_velocity: f64,
        max_acceleration: f64,
    ) -> ModelResult<Limits> {
        if !lower.is_finite() || !upper.is_finite() {
            return Err(ModelError::new("joint limits must be finite"));
        }
        if lower > upper {
            return Err(ModelError::new("joint lower limit exceeds upper limit"));
        }
        if !max_velocity.is_finite() || max_velocity <= 0.0 {
            return Err(ModelError::new("joint max velocity must be positive"));
        }
        if !max_acceleration.is_finite() || max_acceleration <= 0.0 {
            return Err(ModelError::new(
                "joint max acceleration must be positive",
            ));
        }
        if upper - lower > 1000.0 {
            return Err(ModelError::new("joint limit span is unreasonably large"));
        }
        Ok(Limits {
            lower,
            upper,
            max_velocity,
            max_acceleration,
        })
    }

    pub fn symmetric(limit: f64, max_velocity: f64, max_acceleration: f64) -> ModelResult<Limits> {
        Limits::try_new(-limit, limit, max_velocity, max_acceleration)
    }

    pub fn contains(&self, value: f64) -> bool {
        value.is_finite() && value >= self.lower && value <= self.upper
    }

    pub fn clamp(&self, value: f64) -> f64 {
        if !value.is_finite() {
            return 0.0;
        }
        value.clamp(self.lower, self.upper)
    }

    pub fn midpoint(&self) -> f64 {
        0.5 * (self.lower + self.upper)
    }

    pub fn span(&self) -> f64 {
        self.upper - self.lower
    }

    pub fn is_periodic(&self) -> bool {
        self.span() >= std::f64::consts::TAU - 1e-9
    }

    /// Clamps a configuration value, wrapping periodic limits first.
    pub fn clamp_periodic(&self, value: f64) -> f64 {
        if self.is_periodic() {
            self.clamp(wrap_angle(value))
        } else {
            self.clamp(value)
        }
    }

    /// Whether a value is inside the range after wrapping a full-turn range.
    pub fn contains_periodic(&self, value: f64) -> bool {
        if self.is_periodic() {
            self.contains(wrap_angle(value))
        } else {
            self.contains(value)
        }
    }
}

/// The motion type of a joint.
#[derive(Clone, Debug, PartialEq)]
pub enum JointKind {
    /// Rotation about a local axis in radians.
    Revolute { axis: Vec3 },
    /// Translation along a local axis in meters.
    Prismatic { axis: Vec3 },
    /// A rigid attachment with no configuration variable.
    Fixed,
}

impl JointKind {
    pub fn revolute(axis: Vec3) -> JointKind {
        JointKind::Revolute { axis }
    }

    pub fn prismatic(axis: Vec3) -> JointKind {
        JointKind::Prismatic { axis }
    }

    pub fn dof(&self) -> usize {
        match self {
            JointKind::Fixed => 0,
            JointKind::Revolute { .. } | JointKind::Prismatic { .. } => 1,
        }
    }

    pub fn axis(&self) -> Option<Vec3> {
        match self {
            JointKind::Revolute { axis } | JointKind::Prismatic { axis } => Some(*axis),
            JointKind::Fixed => None,
        }
    }

    pub fn is_revolute(&self) -> bool {
        matches!(self, JointKind::Revolute { .. })
    }

    pub fn is_prismatic(&self) -> bool {
        matches!(self, JointKind::Prismatic { .. })
    }

    pub fn kind_name(&self) -> &'static str {
        match self {
            JointKind::Revolute { .. } => "revolute",
            JointKind::Prismatic { .. } => "prismatic",
            JointKind::Fixed => "fixed",
        }
    }

    fn validate(&self, joint_name: &str) -> ModelResult<()> {
        if let Some(axis) = self.axis() {
            if !axis.is_finite() {
                return Err(ModelError::new(format!(
                    "joint `{}` axis must be finite",
                    joint_name
                )));
            }
            let norm = axis.norm();
            if norm <= 1e-9 || !norm.is_finite() {
                return Err(ModelError::new(format!(
                    "joint `{}` axis must be non-zero",
                    joint_name
                )));
            }
        }
        Ok(())
    }
}

/// A joint connecting two links.
#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub name: String,
    pub parent: usize,
    pub child: usize,
    pub origin: Transform,
    pub kind: JointKind,
    pub limits: Option<Limits>,
    /// Assigned by [`RobotBuilder::build`].
    pub q_index: Option<usize>,
}

impl Joint {
    pub fn revolute(
        name: impl Into<String>,
        parent: usize,
        child: usize,
        origin: Transform,
        axis: Vec3,
        limits: Limits,
    ) -> Joint {
        Joint {
            name: name.into(),
            parent,
            child,
            origin,
            kind: JointKind::Revolute { axis },
            limits: Some(limits),
            q_index: None,
        }
    }

    pub fn prismatic(
        name: impl Into<String>,
        parent: usize,
        child: usize,
        origin: Transform,
        axis: Vec3,
        limits: Limits,
    ) -> Joint {
        Joint {
            name: name.into(),
            parent,
            child,
            origin,
            kind: JointKind::Prismatic { axis },
            limits: Some(limits),
            q_index: None,
        }
    }

    pub fn fixed(name: impl Into<String>, parent: usize, child: usize, origin: Transform) -> Joint {
        Joint {
            name: name.into(),
            parent,
            child,
            origin,
            kind: JointKind::Fixed,
            limits: None,
            q_index: None,
        }
    }

    pub fn dof(&self) -> usize {
        self.kind.dof()
    }
}

/// A link with local-frame colliders and a display color.
#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    pub name: String,
    pub colliders: Vec<Collider>,
    pub color: [u8; 3],
}

impl Link {
    pub fn new(name: impl Into<String>) -> Link {
        Link {
            name: name.into(),
            colliders: Vec::new(),
            color: [150, 165, 190],
        }
    }

    pub fn with_collider(mut self, collider: Collider) -> Link {
        self.colliders.push(collider);
        self
    }

    pub fn with_color(mut self, color: [u8; 3]) -> Link {
        self.color = color;
        self
    }
}

/// The kind of base in front of the articulated chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BaseKind {
    /// The root link is fixed in the world.
    Fixed,
    /// The root link moves as `(x, y, yaw)` in the ground plane.
    Planar,
}

impl BaseKind {
    pub fn dof(self) -> usize {
        match self {
            BaseKind::Fixed => 0,
            BaseKind::Planar => 3,
        }
    }
}

/// A validated robot model.
#[derive(Clone, Debug, PartialEq)]
pub struct Robot {
    pub name: String,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub root: usize,
    pub base: BaseKind,
    pub end_effector: usize,
    q_size: usize,
    joint_order: Vec<usize>,
    q_limits: Vec<Limits>,
    q_periodic: Vec<bool>,
    q_joint: Vec<Option<usize>>,
    children: Vec<Vec<usize>>,
    parent_joint: Vec<Option<usize>>,
}

impl Robot {
    /// Total number of configuration variables, including planar base motion.
    pub fn dof(&self) -> usize {
        self.q_size
    }

    /// Limits in configuration order.
    pub fn limits(&self) -> &[Limits] {
        &self.q_limits
    }

    /// Whether a configuration variable wraps modulo `2*pi`.
    pub fn is_periodic(&self, q_index: usize) -> bool {
        self.q_periodic.get(q_index).copied().unwrap_or(false)
    }

    /// Joint indices in configuration order.
    pub fn joint_order(&self) -> &[usize] {
        &self.joint_order
    }

    /// Maps a configuration index back to a joint, or `None` for base DOFs.
    pub fn joint_for_q(&self, q_index: usize) -> Option<usize> {
        self.q_joint.get(q_index).copied().flatten()
    }

    /// Child joint indices of a link, in insertion order.
    pub fn child_joints(&self, link: usize) -> &[usize] {
        self.children
            .get(link)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// The joint whose child is `link`, if any.
    pub fn parent_joint(&self, link: usize) -> Option<usize> {
        self.parent_joint.get(link).copied().flatten()
    }

    pub fn base_dof(&self) -> usize {
        self.base.dof()
    }

    /// A neutral configuration: zero when inside the limits, otherwise the
    /// limit midpoint.
    pub fn home(&self) -> Vec<f64> {
        let mut q = vec![0.0; self.q_size];
        for (index, limits) in self.q_limits.iter().enumerate() {
            if !limits.contains(0.0) {
                q[index] = limits.midpoint();
            }
        }
        q
    }

    /// A configuration near the middle of each range.
    pub fn mid_range(&self) -> Vec<f64> {
        self.q_limits.iter().map(Limits::midpoint).collect()
    }

    /// Clamps every value to its limit, wrapping periodic variables.
    pub fn clamp(&self, q: &mut [f64]) {
        for (index, limits) in self.q_limits.iter().enumerate() {
            if let Some(value) = q.get_mut(index) {
                let raw = if self.q_periodic[index] {
                    wrap_angle(*value)
                } else {
                    *value
                };
                *value = limits.clamp(raw);
            }
        }
    }

    /// Validates length, finiteness and joint bounds.
    pub fn validate_config(&self, q: &[f64]) -> ModelResult<()> {
        if q.len() != self.q_size {
            return Err(ModelError::new(format!(
                "configuration has {} values, robot needs {}",
                q.len(),
                self.q_size
            )));
        }
        for (index, (&value, limits)) in q.iter().zip(self.q_limits.iter()).enumerate() {
            if !value.is_finite() {
                return Err(ModelError::new(format!(
                    "configuration value {} is not finite",
                    index
                )));
            }
            if !limits.contains(value) && !self.q_periodic[index] {
                return Err(ModelError::new(format!(
                    "configuration value {} = {} is outside [{}, {}]",
                    index, value, limits.lower, limits.upper
                )));
            }
            if self.q_periodic[index] && !limits.contains(wrap_angle(value)) {
                return Err(ModelError::new(format!(
                    "configuration value {} = {} is outside periodic range [{}, {}]",
                    index, value, limits.lower, limits.upper
                )));
            }
        }
        Ok(())
    }

    /// Returns `q` clamped to a valid configuration.
    pub fn sanitize(&self, q: &[f64]) -> Vec<f64> {
        let mut output = Vec::with_capacity(self.q_size);
        for index in 0..self.q_size {
            let value = q.get(index).copied().unwrap_or(0.0);
            let value = if value.is_finite() {
                let raw = if self.q_periodic[index] {
                    wrap_angle(value)
                } else {
                    value
                };
                self.q_limits[index].clamp(raw)
            } else {
                self.q_limits[index].clamp(0.0)
            };
            output.push(value);
        }
        output
    }

    /// True when two links are the same or directly connected by one joint.
    /// Self-collision checks skip these pairs.
    pub fn links_are_adjacent(&self, a: usize, b: usize) -> bool {
        if a == b {
            return true;
        }
        let parent_of = |child: usize| -> Option<usize> {
            self.parent_joint(child)
                .and_then(|joint| self.joints.get(joint))
                .map(|joint| joint.parent)
        };
        parent_of(a) == Some(b) || parent_of(b) == Some(a)
    }

    /// Base limits, if the base is planar.
    pub fn base_limits(&self) -> &[Limits] {
        &self.q_limits[..self.base_dof()]
    }

    /// Number of collision pairs that are not structurally adjacent.
    pub fn self_collision_pair_count(&self) -> usize {
        let mut count = 0;
        for a in 0..self.links.len() {
            for b in (a + 1)..self.links.len() {
                if !self.links_are_adjacent(a, b) {
                    count += 1;
                }
            }
        }
        count
    }
}

/// A builder that validates a complete robot.
#[derive(Clone, Debug)]
pub struct RobotBuilder {
    name: String,
    base: BaseKind,
    links: Vec<Link>,
    joints: Vec<Joint>,
    end_effector: Option<usize>,
    base_limits: Vec<Limits>,
}

impl RobotBuilder {
    pub fn new(name: impl Into<String>, base: BaseKind) -> RobotBuilder {
        let base_limits = match base {
            BaseKind::Fixed => Vec::new(),
            BaseKind::Planar => vec![
                Limits::try_new(-10.0, 10.0, 1.2, 2.4).expect("static base limits"),
                Limits::try_new(-10.0, 10.0, 1.2, 2.4).expect("static base limits"),
                Limits::try_new(
                    -std::f64::consts::PI,
                    std::f64::consts::PI,
                    1.8,
                    3.6,
                )
                .expect("static base limits"),
            ],
        };
        RobotBuilder {
            name: name.into(),
            base,
            links: Vec::new(),
            joints: Vec::new(),
            end_effector: None,
            base_limits,
        }
    }

    pub fn with_base_limits(mut self, limits: Vec<Limits>) -> RobotBuilder {
        self.base_limits = limits;
        self
    }

    pub fn add_link(&mut self, link: Link) -> usize {
        let index = self.links.len();
        self.links.push(link);
        index
    }

    pub fn add_joint(&mut self, joint: Joint) -> usize {
        let index = self.joints.len();
        self.joints.push(joint);
        index
    }

    pub fn end_effector(mut self, link: usize) -> RobotBuilder {
        self.end_effector = Some(link);
        self
    }

    /// Validates and freezes the model.
    pub fn build(mut self) -> ModelResult<Robot> {
        if self.name.is_empty() || self.name.len() > 128 {
            return Err(ModelError::new(
                "robot name must contain between 1 and 128 bytes",
            ));
        }
        if self.links.is_empty() {
            return Err(ModelError::new("robot needs at least one link"));
        }
        if self.links.len() > MAX_LINKS {
            return Err(ModelError::new(format!(
                "robot has {} links, limit is {}",
                self.links.len(),
                MAX_LINKS
            )));
        }
        if self.joints.len() > MAX_JOINTS {
            return Err(ModelError::new(format!(
                "robot has {} joints, limit is {}",
                self.joints.len(),
                MAX_JOINTS
            )));
        }
        let root = 0;
        if self.links.len() > 1 && self.joints.is_empty() {
            return Err(ModelError::new(
                "robot with multiple links needs at least one joint",
            ));
        }
        if self.root_has_parent() {
            return Err(ModelError::new("root link cannot have a parent joint"));
        }
        for (index, link) in self.links.iter().enumerate() {
            if link.name.is_empty() || link.name.len() > 128 {
                return Err(ModelError::new(format!(
                    "link {} name must contain between 1 and 128 bytes",
                    index
                )));
            }
            if link.colliders.len() > MAX_LINK_COLLIDERS {
                return Err(ModelError::new(format!(
                    "link `{}` has {} colliders, limit is {}",
                    link.name,
                    link.colliders.len(),
                    MAX_LINK_COLLIDERS
                )));
            }
            for collider in &link.colliders {
                collider.validate().map_err(|error| {
                    ModelError::new(format!("link `{}`: {}", link.name, error.message))
                })?;
            }
        }
        for (a, link) in self.links.iter().enumerate() {
            for other in (a + 1)..self.links.len() {
                if self.links[other].name == link.name {
                    return Err(ModelError::new(format!(
                        "duplicate link name `{}`",
                        link.name
                    )));
                }
            }
        }

        let mut parent_joint = vec![None; self.links.len()];
        let mut children = vec![Vec::new(); self.links.len()];
        for (index, joint) in self.joints.iter_mut().enumerate() {
            if joint.name.is_empty() || joint.name.len() > 128 {
                return Err(ModelError::new(format!(
                    "joint {} name must contain between 1 and 128 bytes",
                    index
                )));
            }
            if joint.parent >= self.links.len() || joint.child >= self.links.len() {
                return Err(ModelError::new(format!(
                    "joint `{}` references a link outside 0..{}",
                    joint.name,
                    self.links.len()
                )));
            }
            if joint.parent == joint.child {
                return Err(ModelError::new(format!(
                    "joint `{}` connects a link to itself",
                    joint.name
                )));
            }
            if joint.child == root {
                return Err(ModelError::new(format!(
                    "joint `{}` cannot have the root link as child",
                    joint.name
                )));
            }
            if parent_joint[joint.child].is_some() {
                return Err(ModelError::new(format!(
                    "link `{}` has multiple parent joints",
                    self.links[joint.child].name
                )));
            }
            if !joint.origin.is_finite() {
                return Err(ModelError::new(format!(
                    "joint `{}` origin must be finite",
                    joint.name
                )));
            }
            joint.kind.validate(&joint.name)?;
            match &joint.kind {
                JointKind::Fixed => {
                    if joint.limits.is_some() {
                        return Err(ModelError::new(format!(
                            "fixed joint `{}` must not have limits",
                            joint.name
                        )));
                    }
                }
                _ => match joint.limits {
                    Some(limits) => {
                        Limits::try_new(
                            limits.lower,
                            limits.upper,
                            limits.max_velocity,
                            limits.max_acceleration,
                        )
                        .map_err(|error| {
                            ModelError::new(format!(
                                "joint `{}`: {}",
                                joint.name, error.message
                            ))
                        })?;
                    }
                    None => {
                        return Err(ModelError::new(format!(
                            "movable joint `{}` needs limits",
                            joint.name
                        )));
                    }
                },
            }
            parent_joint[joint.child] = Some(index);
            children[joint.parent].push(index);
        }
        for (index, joint) in self.joints.iter().enumerate() {
            for other in (index + 1)..self.joints.len() {
                if self.joints[other].name == joint.name {
                    return Err(ModelError::new(format!(
                        "duplicate joint name `{}`",
                        joint.name
                    )));
                }
            }
        }
        // Reachability also detects cycles.
        let mut visited = vec![false; self.links.len()];
        let mut stack = vec![root];
        visited[root] = true;
        let mut reachable = 1;
        while let Some(link) = stack.pop() {
            for &joint_index in &children[link] {
                let child = self.joints[joint_index].child;
                if visited[child] {
                    return Err(ModelError::new(format!(
                        "cycle detected at link `{}`",
                        self.links[child].name
                    )));
                }
                visited[child] = true;
                reachable += 1;
                stack.push(child);
            }
        }
        if reachable != self.links.len() {
            return Err(ModelError::new(format!(
                "robot tree is disconnected: {} of {} links reachable",
                reachable,
                self.links.len()
            )));
        }
        let end_effector = self.end_effector.unwrap_or(root);
        if end_effector >= self.links.len() {
            return Err(ModelError::new(
                "end effector link index is out of range",
            ));
        }

        let mut q_limits = Vec::new();
        if self.base == BaseKind::Planar {
            if self.base_limits.len() != 3 {
                return Err(ModelError::new("planar base needs exactly 3 limits"));
            }
            for (index, limits) in self.base_limits.iter().enumerate() {
                Limits::try_new(
                    limits.lower,
                    limits.upper,
                    limits.max_velocity,
                    limits.max_acceleration,
                )
                .map_err(|error| {
                    ModelError::new(format!("base axis {}: {}", index, error.message))
                })?;
                q_limits.push(*limits);
            }
        }
        let base_dof = q_limits.len();
        let mut joint_order = Vec::new();
        let mut q_joint = vec![None; base_dof];
        let mut q_periodic = vec![false; base_dof];
        if self.base == BaseKind::Planar && base_dof == 3 {
            q_periodic[2] = true;
        }
        // Depth-first pre-order from the root. A joint's configuration index is
        // assigned when its child link is visited, which makes the order stable
        // and matches the visual chain order.
        let mut stack: Vec<(usize, Option<usize>)> = vec![(root, None)];
        while let Some((link, incoming)) = stack.pop() {
            if let Some(joint_index) = incoming {
                let joint = &mut self.joints[joint_index];
                if joint.dof() == 1 {
                    let limits = joint.limits.expect("validated movable joint");
                    let q_index = q_limits.len();
                    joint.q_index = Some(q_index);
                    q_limits.push(limits);
                    q_joint.push(Some(joint_index));
                    q_periodic.push(joint.kind.is_revolute() && limits.is_periodic());
                    joint_order.push(joint_index);
                }
            }
            let child_joints = children[link].clone();
            for &joint_index in child_joints.iter().rev() {
                let child = self.joints[joint_index].child;
                stack.push((child, Some(joint_index)));
            }
        }
        if q_limits.len() > MAX_DOF {
            return Err(ModelError::new(format!(
                "robot has {} DOF, limit is {}",
                q_limits.len(),
                MAX_DOF
            )));
        }
        for joint in &self.joints {
            if joint.dof() == 1 && joint.q_index.is_none() {
                return Err(ModelError::new(format!(
                    "movable joint `{}` was not assigned a configuration index",
                    joint.name
                )));
            }
        }
        Ok(Robot {
            name: self.name,
            links: self.links,
            joints: self.joints,
            root,
            base: self.base,
            end_effector,
            q_size: q_limits.len(),
            joint_order,
            q_limits,
            q_periodic,
            q_joint,
            children,
            parent_joint,
        })
    }

    fn root_has_parent(&self) -> bool {
        self.joints.iter().any(|joint| joint.child == 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Shape;

    fn limit() -> Limits {
        Limits::symmetric(2.0, 1.0, 2.0).expect("valid limits")
    }

    fn two_link_robot() -> Robot {
        let mut builder = RobotBuilder::new("two", BaseKind::Fixed);
        let base = builder.add_link(
            Link::new("base")
                .with_collider(Collider::at(Shape::sphere(0.1)))
                .with_color([10, 20, 30]),
        );
        let arm = builder.add_link(Link::new("arm"));
        builder.add_joint(Joint::revolute(
            "j1",
            base,
            arm,
            Transform::from_translation(Vec3::new(0.0, 0.0, 0.2)),
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.end_effector(arm).build().expect("valid robot")
    }

    #[test]
    fn builds_two_link_tree() {
        let robot = two_link_robot();
        assert_eq!(robot.dof(), 1);
        assert_eq!(robot.links.len(), 2);
        assert_eq!(robot.joints.len(), 1);
        assert_eq!(robot.root, 0);
        assert_eq!(robot.end_effector, 1);
        assert_eq!(robot.joint_order(), &[0]);
        assert_eq!(robot.joints[0].q_index, Some(0));
        assert_eq!(robot.child_joints(0), &[0]);
        assert_eq!(robot.parent_joint(1), Some(0));
        assert_eq!(robot.links[0].color, [10, 20, 30]);
        assert_eq!(robot.home(), vec![0.0]);
        assert_eq!(robot.limits()[0], limit());
    }

    #[test]
    fn planar_base_contributes_three_leading_dofs() {
        let mut builder = RobotBuilder::new("mobile", BaseKind::Planar);
        let base = builder.add_link(Link::new("base"));
        let mast = builder.add_link(Link::new("mast"));
        builder.add_joint(Joint::revolute(
            "yaw",
            base,
            mast,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        let robot = builder.end_effector(mast).build().expect("valid");
        assert_eq!(robot.dof(), 4);
        assert_eq!(robot.base_dof(), 3);
        assert!(robot.is_periodic(2));
        assert!(!robot.is_periodic(3));
        assert_eq!(robot.joint_order(), &[0]);
        assert_eq!(robot.joints[0].q_index, Some(3));
        assert_eq!(robot.joint_for_q(0), None);
        assert_eq!(robot.joint_for_q(3), Some(0));
        let mut q = vec![0.0, 0.0, 0.0, 0.0];
        robot.clamp(&mut q);
        assert_eq!(q.len(), 4);
        assert!(robot.validate_config(&[0.0, 0.0, 0.0, 0.0]).is_ok());
        assert!(robot.validate_config(&[20.0, 0.0, 0.0, 0.0]).is_err());
    }

    #[test]
    fn depth_first_order_is_deterministic() {
        let mut builder = RobotBuilder::new("branched", BaseKind::Fixed);
        let base = builder.add_link(Link::new("base"));
        let a = builder.add_link(Link::new("a"));
        let b = builder.add_link(Link::new("b"));
        let c = builder.add_link(Link::new("c"));
        // Add joints out of index order; insertion order at each parent wins.
        builder.add_joint(Joint::revolute(
            "j_b",
            base,
            b,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.add_joint(Joint::revolute(
            "j_a",
            base,
            a,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.add_joint(Joint::revolute(
            "j_c",
            b,
            c,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        let robot = builder.build().expect("valid");
        assert_eq!(robot.dof(), 3);
        let names: Vec<&str> = robot
            .joint_order()
            .iter()
            .map(|&index| robot.joints[index].name.as_str())
            .collect();
        assert_eq!(names, vec!["j_b", "j_c", "j_a"]);
        assert_eq!(robot.joints[0].q_index, Some(0));
        assert_eq!(robot.joints[2].q_index, Some(1));
    }

    #[test]
    fn rejects_invalid_structures() {
        let mut builder = RobotBuilder::new("bad", BaseKind::Fixed);
        let base = builder.add_link(Link::new("base"));
        let arm = builder.add_link(Link::new("arm"));
        builder.add_joint(Joint::revolute(
            "j1",
            base,
            arm,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        // Second parent for the same child.
        builder.add_joint(Joint::revolute(
            "j2",
            base,
            arm,
            Transform::IDENTITY,
            Vec3::UNIT_X,
            limit(),
        ));
        assert!(builder.build().is_err());
    }

    #[test]
    fn rejects_cycles_and_disconnected_links() {
        let mut builder = RobotBuilder::new("cycle", BaseKind::Fixed);
        let a = builder.add_link(Link::new("a"));
        let b = builder.add_link(Link::new("b"));
        let c = builder.add_link(Link::new("c"));
        builder.add_joint(Joint::revolute(
            "ab",
            a,
            b,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.add_joint(Joint::revolute(
            "bc",
            b,
            c,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.add_joint(Joint::revolute(
            "ca",
            c,
            a,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        assert!(builder.build().is_err());

        let mut builder = RobotBuilder::new("disconnected", BaseKind::Fixed);
        builder.add_link(Link::new("a"));
        builder.add_link(Link::new("b"));
        assert!(builder.build().is_err());
    }

    #[test]
    fn rejects_bad_joint_data() {
        let make = |axis: Vec3, limits: Option<Limits>| {
            let mut builder = RobotBuilder::new("bad", BaseKind::Fixed);
            let base = builder.add_link(Link::new("base"));
            let arm = builder.add_link(Link::new("arm"));
            let mut joint = Joint::revolute(
                "j",
                base,
                arm,
                Transform::IDENTITY,
                axis,
                limits.unwrap_or(limit()),
            );
            joint.limits = limits;
            builder.add_joint(joint);
            builder.build()
        };
        assert!(make(Vec3::ZERO, Some(limit())).is_err());
        assert!(make(Vec3::new(f64::NAN, 0.0, 0.0), Some(limit())).is_err());
        assert!(make(Vec3::UNIT_Z, None).is_err());
        assert!(make(Vec3::UNIT_Z, Some(limit())).is_ok());
    }

    #[test]
    fn rejects_fixed_joint_with_limits() {
        let mut builder = RobotBuilder::new("fixed-limit", BaseKind::Fixed);
        let base = builder.add_link(Link::new("base"));
        let arm = builder.add_link(Link::new("arm"));
        let mut joint = Joint::fixed("weld", base, arm, Transform::IDENTITY);
        joint.limits = Some(limit());
        builder.add_joint(joint);
        assert!(builder.build().is_err());
    }

    #[test]
    fn rejects_bad_limits() {
        assert!(Limits::try_new(1.0, -1.0, 1.0, 1.0).is_err());
        assert!(Limits::try_new(0.0, 1.0, 0.0, 1.0).is_err());
        assert!(Limits::try_new(0.0, 1.0, 1.0, f64::NAN).is_err());
        let limits = Limits::try_new(-1.0, 1.0, 2.0, 3.0).expect("valid");
        assert_eq!(limits.midpoint(), 0.0);
        assert_eq!(limits.span(), 2.0);
        assert_eq!(limits.clamp(5.0), 1.0);
        assert!(!limits.is_periodic());
        assert!(limit().contains(1.0));
    }

    #[test]
    fn sanitize_and_validate_configs() {
        let robot = two_link_robot();
        assert!(robot.validate_config(&[]).is_err());
        assert!(robot.validate_config(&[0.0, 0.0]).is_err());
        assert!(robot.validate_config(&[f64::NAN]).is_err());
        assert!(robot.validate_config(&[3.0]).is_err());
        assert_eq!(robot.sanitize(&[5.0]), vec![2.0]);
        assert_eq!(robot.sanitize(&[f64::INFINITY]), vec![0.0]);
    }

    #[test]
    fn adjacency_and_pair_counts() {
        let robot = two_link_robot();
        assert!(robot.links_are_adjacent(0, 0));
        assert!(robot.links_are_adjacent(0, 1));
        assert!(robot.links_are_adjacent(1, 0));
        assert_eq!(robot.self_collision_pair_count(), 0);
    }

    #[test]
    fn duplicate_names_are_rejected() {
        let mut builder = RobotBuilder::new("dup", BaseKind::Fixed);
        builder.add_link(Link::new("same"));
        builder.add_link(Link::new("same"));
        assert!(builder.build().is_err());
    }

    #[test]
    fn three_link_pair_count_and_colors() {
        let mut builder = RobotBuilder::new("three", BaseKind::Fixed);
        let a = builder.add_link(Link::new("a"));
        let b = builder.add_link(Link::new("b"));
        let c = builder.add_link(Link::new("c"));
        builder.add_joint(Joint::revolute(
            "ab",
            a,
            b,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        builder.add_joint(Joint::revolute(
            "bc",
            b,
            c,
            Transform::IDENTITY,
            Vec3::UNIT_Z,
            limit(),
        ));
        let robot = builder.build().expect("valid");
        assert_eq!(robot.self_collision_pair_count(), 1);
        assert!(!robot.links_are_adjacent(0, 2));
        assert_eq!(robot.home(), vec![0.0, 0.0]);
        assert_eq!(robot.mid_range(), vec![0.0, 0.0]);
    }
}
