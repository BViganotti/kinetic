//! Headless example: render a scene with the software rasterizer.

use kinetic_studio::render::render_png;
use kinetic_studio::scene::{Scenario, SceneSpec};

fn main() {
    let scenario = Scenario::build(SceneSpec::default_arm()).expect("scenario");
    let png = render_png(&scenario, &scenario.spec.q, 640, 480).expect("render");
    let path = "kinetic-render.png";
    std::fs::write(path, &png).expect("write png");
    println!("wrote {} ({} bytes)", path, png.len());
}
