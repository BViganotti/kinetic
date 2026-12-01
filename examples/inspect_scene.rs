//! Headless example: validate a scene and print model/collision facts.

use kinetic_studio::scene::Scenario;

fn main() {
    for path in [
        "examples/scenes/arm6_reach.json",
        "examples/scenes/mobile_navigate.json",
    ] {
        let text = std::fs::read_to_string(path).expect("scene file");
        let scenario = Scenario::from_json(&text).expect("valid scene");
        let report = scenario.check(&scenario.spec.q).expect("collision query");
        println!(
            "{}: robot={} dof={} links={} obstacles={} colliding={} clearance={:?}",
            path,
            scenario.robot.name,
            scenario.robot.dof(),
            scenario.robot.links.len(),
            scenario.world.object_count(),
            report.colliding,
            report.clearance_limit()
        );
    }
}
