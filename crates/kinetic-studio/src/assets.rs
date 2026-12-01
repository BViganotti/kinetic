//! Original Studio assets compiled into the binary.

pub const INDEX_HTML: &str = include_str!("../../../assets/index.html");
pub const STUDIO_CSS: &str = include_str!("../../../assets/studio.css");
pub const STUDIO_JS: &str = include_str!("../../../assets/studio.js");
pub const FAVICON_SVG: &str = include_str!("../../../assets/favicon.svg");

/// Looks up an embedded asset by its request path.
pub fn get(path: &str) -> Option<(&'static str, &'static [u8])> {
    match path {
        "/assets/studio.css" => Some(("text/css; charset=utf-8", STUDIO_CSS.as_bytes())),
        "/assets/studio.js" => Some(("text/javascript; charset=utf-8", STUDIO_JS.as_bytes())),
        "/assets/favicon.svg" => Some(("image/svg+xml", FAVICON_SVG.as_bytes())),
        _ => None,
    }
}
