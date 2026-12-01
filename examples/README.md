# Examples

Run from the repository root:

```sh
cargo run --release --example plan_arm
cargo run --release --example inspect_scene
cargo run --release --example render_scene
```

Scenes in `examples/scenes/` are plain JSON accepted by the Studio and the
library. `plan_arm` runs the same planner/smoother/time parameterizer used by
the Studio and prints honest residuals and validation ratios. `inspect_scene`
validates both built-in robot scenes and prints collision facts. `render_scene`
writes `kinetic-render.png` using the Studio software rasterizer.

The example runner is not the product interface; the browser Studio remains the
user-facing workbench.
