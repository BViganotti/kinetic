//! Small JSON helpers shared by HTTP handlers and the Studio API.

use kinetic_json::{to_string, Json};
use kinetic_model::math::{Pose, Transform, Vec3};

pub fn error_body(message: &str) -> String {
    to_string(&Json::object(vec![(
        "error".to_owned(),
        Json::from(message),
    )]))
}

pub fn ok_body() -> String {
    to_string(&Json::object(vec![(
        "ok".to_owned(),
        Json::Bool(true),
    )]))
}

pub fn value_to_string(value: &Json) -> String {
    to_string(value)
}

pub fn array_f64(values: &[f64]) -> Json {
    Json::array(values.iter().map(|value| Json::number(*value)).collect())
}

pub fn vec3_json(value: Vec3) -> Json {
    Json::array(vec![
        Json::number(value.x),
        Json::number(value.y),
        Json::number(value.z),
    ])
}

pub fn quat_json(value: kinetic_model::math::Quat) -> Json {
    Json::array(vec![
        Json::number(value.w),
        Json::number(value.x),
        Json::number(value.y),
        Json::number(value.z),
    ])
}

pub fn pose_json(pose: Pose) -> Json {
    Json::object(vec![
        ("position".to_owned(), vec3_json(pose.position)),
        ("orientation".to_owned(), quat_json(pose.orientation)),
    ])
}

pub fn transform_json(transform: Transform) -> Json {
    pose_json(transform.to_pose())
}

pub fn object(entries: Vec<(&str, Json)>) -> Json {
    Json::Object(
        entries
            .into_iter()
            .map(|(key, value)| (key.to_owned(), value))
            .collect(),
    )
}

pub fn field<'a>(value: &'a Json, key: &str) -> Option<&'a Json> {
    value.get(key)
}

pub fn string_field<'a>(value: &'a Json, key: &str) -> Option<&'a str> {
    value.get(key).and_then(Json::as_str)
}

pub fn number_field(value: &Json, key: &str) -> Option<f64> {
    value.get(key).and_then(Json::as_f64)
}

pub fn bool_field(value: &Json, key: &str) -> Option<bool> {
    value.get(key).and_then(Json::as_bool)
}

pub fn array_field<'a>(value: &'a Json, key: &str) -> Option<&'a [Json]> {
    value.get(key).and_then(Json::as_array)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn error_body_is_json() {
        let body = error_body("bad \"thing\"");
        assert!(body.contains("\"error\""));
        assert!(body.contains("bad \\\"thing\\\""));
    }

    #[test]
    fn geometry_json_shapes() {
        let value = vec3_json(Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(value.index(0).and_then(Json::as_f64), Some(1.0));
        let pose = pose_json(Pose::from_xyz_rpy(1.0, 2.0, 3.0, 0.0, 0.0, 0.0));
        assert!(pose.get("position").is_some());
        assert!(pose.get("orientation").is_some());
        let object = object(vec![("ok", Json::Bool(true))]);
        assert_eq!(bool_field(&object, "ok"), Some(true));
    }
}
