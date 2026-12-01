//! Loopback HTTP/SSE Studio server.

use crate::api;
use crate::assets;
use crate::http::{read_request, write_response, Method, Request, Response};
use crate::jobs::JobStore;
use crate::scene::{GoalSpec, Scenario, SceneError, SceneSpec};
use crate::sse::Broadcaster;
use kinetic_json::{parse, to_string, Json};
use kinetic_kinematics::{solve, IkOptions};
use kinetic_plan::run_pipeline;
use kinetic_plan::task::{follow_path, pick_place, reach, TaskOptions, TaskResult};
use std::fmt;
use std::hash::{BuildHasher, Hasher};
use std::io::{self, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Maximum simultaneous HTTP/SSE connections.
pub const MAX_CONNECTIONS: usize = 32;
/// Maximum simultaneous planning workers.
pub const MAX_PLAN_WORKERS: usize = 4;
/// Read timeout for request headers and bodies.
const READ_TIMEOUT: Duration = Duration::from_secs(5);

/// Server configuration.
#[derive(Clone, Debug)]
pub struct ServerConfig {
    pub port: u16,
}

impl Default for ServerConfig {
    fn default() -> Self {
        ServerConfig { port: 0 }
    }
}

/// A server error.
#[derive(Clone, Debug)]
pub struct ServerError {
    pub message: String,
}

impl ServerError {
    fn new(message: impl Into<String>) -> ServerError {
        ServerError {
            message: message.into(),
        }
    }
}

impl fmt::Display for ServerError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for ServerError {}

impl From<io::Error> for ServerError {
    fn from(error: io::Error) -> ServerError {
        ServerError::new(format!("io error: {}", error))
    }
}

impl From<SceneError> for ServerError {
    fn from(error: SceneError) -> ServerError {
        ServerError::new(error.message)
    }
}

struct ServerState {
    scenario: Mutex<Scenario>,
    jobs: Arc<JobStore>,
    bus: Broadcaster,
    workers: Arc<AtomicUsize>,
    started: Instant,
}

impl ServerState {
    fn scenario(&self) -> std::sync::MutexGuard<'_, Scenario> {
        match self.scenario.lock() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        }
    }

    fn uptime_seconds(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }
}

/// A running Studio server handle.
pub struct ServerHandle {
    addr: SocketAddr,
    url: String,
    token: String,
    state: Arc<ServerState>,
    shutdown: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl ServerHandle {
    pub fn addr(&self) -> SocketAddr {
        self.addr
    }

    pub fn url(&self) -> &str {
        &self.url
    }

    pub fn token(&self) -> &str {
        &self.token
    }

    /// Stops accepting connections and joins the accept thread.
    pub fn stop(mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        self.state.bus.close();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Drop for ServerHandle {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::SeqCst);
        self.state.bus.close();
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Binds a loopback listener, starts the accept thread and returns its handle.
pub fn start(config: ServerConfig) -> Result<ServerHandle, ServerError> {
    let listener = TcpListener::bind(("127.0.0.1", config.port))?;
    let addr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    let token = generate_token();
    let scenario = Scenario::default_arm()?;
    let state = Arc::new(ServerState {
        scenario: Mutex::new(scenario),
        jobs: Arc::new(JobStore::new()),
        bus: Broadcaster::new(256),
        workers: Arc::new(AtomicUsize::new(0)),
        started: Instant::now(),
    });
    let url = format!("http://{}/?token={}", addr, token);
    let shutdown = Arc::new(AtomicBool::new(false));
    let connections = Arc::new(AtomicUsize::new(0));
    let thread_state = state.clone();
    let thread_token = token.clone();
    let thread_shutdown = shutdown.clone();
    let join = thread::Builder::new()
        .name("kinetic-accept".to_owned())
        .spawn(move || {
            accept_loop(
                listener,
                thread_state,
                thread_token,
                thread_shutdown,
                connections,
            );
        })
        .map_err(|error| ServerError::new(format!("could not start accept thread: {}", error)))?;
    Ok(ServerHandle {
        addr,
        url,
        token,
        state,
        shutdown,
        join: Some(join),
    })
}

fn accept_loop(
    listener: TcpListener,
    state: Arc<ServerState>,
    token: String,
    shutdown: Arc<AtomicBool>,
    connections: Arc<AtomicUsize>,
) {
    while !shutdown.load(Ordering::SeqCst) {
        match listener.accept() {
            Ok((stream, _peer)) => {
                let _ = stream.set_nonblocking(false);
                let active = connections.fetch_add(1, Ordering::SeqCst) + 1;
                if active > MAX_CONNECTIONS {
                    connections.fetch_sub(1, Ordering::SeqCst);
                    let mut stream = stream;
                    let response = Response::text(503, "too many connections");
                    let _ = write_response(&mut stream, &response, false);
                    continue;
                }
                let state = state.clone();
                let token = token.clone();
                let shutdown = shutdown.clone();
                let worker_connections = connections.clone();
                let spawned = thread::Builder::new()
                    .name("kinetic-http".to_owned())
                    .spawn(move || {
                        handle_connection(stream, state, token, shutdown);
                        worker_connections.fetch_sub(1, Ordering::SeqCst);
                    });
                if spawned.is_err() {
                    connections.fetch_sub(1, Ordering::SeqCst);
                }
            }
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(8));
            }
            Err(_) => {
                thread::sleep(Duration::from_millis(20));
            }
        }
    }
    state.bus.close();
}

fn handle_connection(
    mut stream: TcpStream,
    state: Arc<ServerState>,
    token: String,
    shutdown: Arc<AtomicBool>,
) {
    let _ = stream.set_read_timeout(Some(READ_TIMEOUT));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
    let request = match read_request(&mut stream) {
        Ok(request) => request,
        Err(error) => {
            let response = Response::error(400, error.message);
            let _ = write_response(&mut stream, &response, false);
            return;
        }
    };
    if request.path == "/api/events" {
        if !authorized(&request, &token) {
            let response = Response::error(401, "invalid or missing token");
            let _ = write_response(&mut stream, &response, false);
            return;
        }
        serve_events(stream, state, shutdown);
        return;
    }
    let response = route(&state, &token, &request);
    let head_only = request.method == Method::Head;
    let _ = write_response(&mut stream, &response, head_only);
}

fn serve_events(mut stream: TcpStream, state: Arc<ServerState>, shutdown: Arc<AtomicBool>) {
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
    let mut subscription = state.bus.subscribe();
    let header = b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream; charset=utf-8\r\nCache-Control: no-cache\r\nConnection: keep-alive\r\nX-Accel-Buffering: no\r\n\r\nretry: 1500\n\n";
    if stream.write_all(header).is_err() {
        return;
    }
    let hello = format!(
        "event: hello\ndata: {{\"ok\":true,\"uptime_s\":{:.3}}}\n\n",
        state.uptime_seconds()
    );
    if stream.write_all(hello.as_bytes()).is_err() {
        return;
    }
    let _ = stream.flush();
    let mut last_beat = Instant::now();
    while !shutdown.load(Ordering::SeqCst) {
        match subscription.next(Duration::from_millis(500)) {
            Some(event) => {
                let data = event.data.replace('\n', "\ndata: ");
                let message = format!(
                    "id: {}\nevent: {}\ndata: {}\n\n",
                    event.id, event.name, data
                );
                if stream.write_all(message.as_bytes()).is_err() {
                    break;
                }
                if stream.flush().is_err() {
                    break;
                }
                last_beat = Instant::now();
            }
            None => {
                if last_beat.elapsed() >= Duration::from_secs(10) {
                    if stream.write_all(b": heartbeat\n\n").is_err() {
                        break;
                    }
                    let _ = stream.flush();
                    last_beat = Instant::now();
                }
            }
        }
    }
}

fn authorized(request: &Request, token: &str) -> bool {
    if let Some(value) = request.header("x-kinetic-token") {
        if constant_time_eq(value.as_bytes(), token.as_bytes()) {
            return true;
        }
    }
    if let Some(value) = request.query_value("token") {
        return constant_time_eq(value.as_bytes(), token.as_bytes());
    }
    false
}

fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut difference = 0u8;
    for (x, y) in a.iter().zip(b.iter()) {
        difference |= x ^ y;
    }
    difference == 0
}

fn route(state: &Arc<ServerState>, token: &str, request: &Request) -> Response {
    let path = request.path.as_str();
    if path == "/" {
        if !authorized(request, token) {
            return Response::text(
                401,
                "Kinetic Studio requires the token printed by the launcher",
            );
        }
        if !matches!(request.method, Method::Get | Method::Head) {
            return method_not_allowed("GET");
        }
        return Response::html(assets::INDEX_HTML);
    }
    if path == "/favicon.ico" {
        return Response::new(204);
    }
    if let Some((content_type, bytes)) = assets::get(path) {
        if !matches!(request.method, Method::Get | Method::Head) {
            return method_not_allowed("GET");
        }
        return Response::ok().with_body(content_type, bytes.to_vec());
    }
    if path == "/api/health" {
        let body = to_string(&Json::object(vec![
            ("ok".to_owned(), Json::Bool(true)),
            ("uptime_s".to_owned(), Json::number(state.uptime_seconds())),
            ("jobs".to_owned(), Json::from(state.jobs.running_count())),
            (
                "workers".to_owned(),
                Json::from(state.workers.load(Ordering::SeqCst)),
            ),
        ]));
        return Response::json(200, body);
    }
    if !path.starts_with("/api/") {
        return Response::error(404, "not found");
    }
    if !authorized(request, token) {
        return Response::error(401, "invalid or missing token");
    }
    if request.method == Method::Options {
        return Response::new(204).with_header("Allow", "GET, HEAD, POST, OPTIONS");
    }
    let method = &request.method;
    match path {
        "/api/meta" => {
            if !matches!(method, Method::Get | Method::Head) {
                return method_not_allowed("GET");
            }
            Response::json(200, to_string(&api::meta_json()))
        }
        "/api/scene" => match method {
            Method::Get | Method::Head => {
                let scenario = state.scenario();
                Response::json(200, to_string(&scene_payload(&scenario)))
            }
            Method::Post => match load_scene(state, request) {
                Ok(response) => response,
                Err(message) => Response::error(400, message),
            },
            _ => method_not_allowed("GET, POST"),
        },
        "/api/export" => {
            if !matches!(method, Method::Get | Method::Head) {
                return method_not_allowed("GET");
            }
            let scenario = state.scenario();
            let body = scenario.spec.to_json();
            Response::json(200, body).with_header(
                "Content-Disposition",
                "attachment; filename=\"kinetic-scene.json\"",
            )
        }
        "/api/fk" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            match request.body_text() {
                Ok(body) => match api::parse_q_request(body) {
                    Ok(q) => {
                        let scenario = state.scenario();
                        match api::fk_json(&scenario.robot, &q) {
                            Ok(payload) => Response::json(200, to_string(&payload)),
                            Err(message) => Response::error(400, message),
                        }
                    }
                    Err(message) => Response::error(400, message),
                },
                Err(error) => Response::error(400, error.message),
            }
        }
        "/api/check" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            handle_check(state, request)
        }
        "/api/ik" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            handle_ik(state, request)
        }
        "/api/plan" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            handle_plan(state, request)
        }
        "/api/task/reach" | "/api/task/pick_place" | "/api/task/follow" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            handle_task(state, request, path)
        }
        "/api/render" => {
            if *method != Method::Post {
                return method_not_allowed("POST");
            }
            handle_render(state, request)
        }
        _ if path.starts_with("/api/jobs/") => {
            if !matches!(method, Method::Get | Method::Head) {
                return method_not_allowed("GET");
            }
            let id = path.trim_start_matches("/api/jobs/");
            match id.parse::<u64>() {
                Ok(id) => match state.jobs.get(id) {
                    Some(snapshot) => {
                        let result = snapshot
                            .result
                            .as_ref()
                            .and_then(|text| parse(text).ok())
                            .unwrap_or(Json::Null);
                        let body = Json::object(vec![
                            ("id".to_owned(), Json::from(snapshot.id)),
                            ("kind".to_owned(), Json::from(snapshot.kind.as_str())),
                            ("state".to_owned(), Json::from(snapshot.state.as_str())),
                            ("result".to_owned(), result),
                            (
                                "error".to_owned(),
                                snapshot
                                    .error
                                    .as_deref()
                                    .map(Json::from)
                                    .unwrap_or(Json::Null),
                            ),
                        ]);
                        Response::json(200, to_string(&body))
                    }
                    None => Response::error(404, "job not found"),
                },
                Err(_) => Response::error(400, "job id must be a number"),
            }
        }
        _ => Response::error(404, "unknown API route"),
    }
}

fn method_not_allowed(allow: &str) -> Response {
    Response::error(405, "method not allowed").with_header("Allow", allow)
}

fn scene_payload(scenario: &Scenario) -> Json {
    Json::object(vec![
        ("scene".to_owned(), scenario.spec.to_value()),
        ("robot".to_owned(), api::robot_descriptor(&scenario.robot)),
        ("summary".to_owned(), api::scene_summary(scenario)),
    ])
}

fn load_scene(state: &Arc<ServerState>, request: &Request) -> Result<Response, String> {
    let body = request.body_text().map_err(|error| error.message)?;
    let value = parse(body).map_err(|error| error.to_string())?;
    let scene_value = value.get("scene").unwrap_or(&value);
    let spec = SceneSpec::from_value(scene_value).map_err(|error| error.message)?;
    let scenario = Scenario::build(spec).map_err(|error| error.message)?;
    {
        let mut current = state.scenario();
        *current = scenario.clone();
    }
    state.bus.publish(
        "log",
        format!("{{\"message\":\"scene loaded\",\"level\":\"ok\"}}"),
    );
    let payload = scene_payload(&scenario);
    Ok(Response::json(200, to_string(&payload)))
}

fn parse_optional_scene(state: &Arc<ServerState>, value: &Json) -> Result<Scenario, String> {
    if let Some(scene_value) = value.get("scene") {
        let spec = SceneSpec::from_value(scene_value).map_err(|error| error.message)?;
        let scenario = Scenario::build(spec).map_err(|error| error.message)?;
        {
            let mut current = state.scenario();
            *current = scenario.clone();
        }
        Ok(scenario)
    } else {
        Ok(state.scenario().clone())
    }
}

fn handle_check(state: &Arc<ServerState>, request: &Request) -> Response {
    let body = match request.body_text() {
        Ok(body) => body,
        Err(error) => return Response::error(400, error.message),
    };
    let value = match parse(body) {
        Ok(value) => value,
        Err(error) => return Response::error(400, error.to_string()),
    };
    let q = match api::parse_q_value(&value, "q") {
        Ok(q) => q,
        Err(message) => return Response::error(400, message),
    };
    let scenario = match parse_optional_scene(state, &value) {
        Ok(scenario) => scenario,
        Err(message) => return Response::error(400, message),
    };
    match api::check_json(&scenario, &q) {
        Ok(payload) => Response::json(200, to_string(&payload)),
        Err(message) => Response::error(400, message),
    }
}

fn handle_ik(state: &Arc<ServerState>, request: &Request) -> Response {
    let body = match request.body_text() {
        Ok(body) => body,
        Err(error) => return Response::error(400, error.message),
    };
    let scenario = state.scenario().clone();
    match api::parse_ik_request(body, &scenario) {
        Ok((target, seed)) => match api::ik_json(&scenario, target, seed) {
            Ok(payload) => Response::json(200, to_string(&payload)),
            Err(message) => Response::error(400, message),
        },
        Err(message) => Response::error(400, message),
    }
}

fn handle_plan(state: &Arc<ServerState>, request: &Request) -> Response {
    let body = match request.body_text() {
        Ok(body) => body,
        Err(error) => return Response::error(400, error.message),
    };
    let value = if body.trim().is_empty() {
        Json::Object(Vec::new())
    } else {
        match parse(body) {
            Ok(value) => value,
            Err(error) => return Response::error(400, error.to_string()),
        }
    };
    let scenario = match parse_optional_scene(state, &value) {
        Ok(scenario) => scenario,
        Err(message) => return Response::error(400, message),
    };
    let seed = scenario.spec.planner.seed;
    let start = scenario.spec.q.clone();
    let goal_q = match &scenario.spec.goal {
        GoalSpec::Joints(q) => q.clone(),
        GoalSpec::Pose(target) => {
            let solution = match solve(
                &scenario.robot,
                *target,
                &start,
                IkOptions {
                    seed,
                    ..IkOptions::default()
                },
            ) {
                Ok(solution) => solution,
                Err(error) => return Response::error(400, error.message),
            };
            if !solution.success {
                let body = Json::object(vec![
                    (
                        "error".to_owned(),
                        Json::from("goal pose is not reachable by IK"),
                    ),
                    (
                        "position_error".to_owned(),
                        Json::number(solution.position_error),
                    ),
                    (
                        "orientation_error".to_owned(),
                        Json::number(solution.orientation_error),
                    ),
                ]);
                return Response::json(400, to_string(&body));
            }
            solution.q
        }
    };
    let active = state.workers.fetch_add(1, Ordering::SeqCst) + 1;
    if active > MAX_PLAN_WORKERS {
        state.workers.fetch_sub(1, Ordering::SeqCst);
        return Response::error(429, "too many concurrent planning jobs");
    }
    let job_id = match state.jobs.create("plan") {
        Some(id) => id,
        None => {
            state.workers.fetch_sub(1, Ordering::SeqCst);
            return Response::error(429, "job table is full");
        }
    };
    let options = scenario.pipeline_options();
    let robot = scenario.robot.clone();
    let start_for_worker = start;
    let goal_for_worker = goal_q.clone();
    let scenario_for_worker = scenario.clone();
    let jobs = state.jobs.clone();
    let bus = state.bus.clone();
    let workers = state.workers.clone();
    let spawned = thread::Builder::new()
        .name(format!("kinetic-plan-{}", job_id))
        .spawn(move || {
            jobs.start(job_id);
            let running = format!("{{\"id\":{},\"state\":\"running\"}}", job_id);
            bus.publish("job", running);
            let mut space = scenario_for_worker.space();
            let result = run_pipeline(
                &mut space,
                &robot,
                &start_for_worker,
                &goal_for_worker,
                &options,
            );
            let payload = api::plan_result_json(&scenario_for_worker, &result, &goal_for_worker);
            let text = to_string(&payload);
            jobs.succeed(job_id, text);
            let done = format!("{{\"id\":{},\"state\":\"done\"}}", job_id);
            bus.publish("job", done);
            workers.fetch_sub(1, Ordering::SeqCst);
        });
    if spawned.is_err() {
        state.jobs.fail(job_id, "could not spawn planning thread");
        state.workers.fetch_sub(1, Ordering::SeqCst);
        return Response::error(500, "could not spawn planning thread");
    }
    state.bus.publish(
        "log",
        format!(
            "{{\"message\":\"planning job {} queued\",\"level\":\"\"}}",
            job_id
        ),
    );
    let body = Json::object(vec![
        ("job_id".to_owned(), Json::from(job_id)),
        ("state".to_owned(), Json::from("queued")),
    ]);
    Response::json(202, to_string(&body))
}

fn task_options(scenario: &Scenario) -> TaskOptions {
    let pipeline = scenario.pipeline_options();
    TaskOptions {
        ik: IkOptions {
            seed: scenario.spec.planner.seed,
            ..IkOptions::default()
        },
        smoothing: pipeline.smooth.clone(),
        time: pipeline.time.clone(),
        pipeline,
        ..TaskOptions::default()
    }
}

fn start_task(
    state: &Arc<ServerState>,
    kind: &'static str,
    scenario: Scenario,
    work: impl FnOnce(&mut kinetic_plan::CollisionSpace) -> TaskResult + Send + 'static,
) -> Response {
    spawn_job(state, kind, move || {
        let mut space = scenario.space();
        let result = work(&mut space);
        to_string(&api::task_result_json(kind, &result))
    })
}

fn handle_task(state: &Arc<ServerState>, request: &Request, path: &str) -> Response {
    let body = match request.body_text() {
        Ok(body) => body,
        Err(error) => return Response::error(400, error.message),
    };
    let value = match parse(body) {
        Ok(value) => value,
        Err(error) => return Response::error(400, error.to_string()),
    };
    let scenario = match parse_optional_scene(state, &value) {
        Ok(scenario) => scenario,
        Err(message) => return Response::error(400, message),
    };
    let default_start = scenario.spec.q.clone();
    let options = task_options(&scenario);
    match path {
        "/api/task/reach" => {
            let (target, start) = match api::parse_reach_request(&body) {
                Ok(parsed) => parsed,
                Err(message) => return Response::error(400, message),
            };
            let start = start.unwrap_or(default_start);
            if let Err(error) = scenario.robot.validate_config(&start) {
                return Response::error(400, error.message);
            }
            let robot = scenario.robot.clone();
            start_task(state, "reach", scenario, move |space| {
                let _ = &robot;
                reach(space, &start, target, options)
            })
        }
        "/api/task/pick_place" => {
            let (object, place, start) = match api::parse_pick_place_request(&body) {
                Ok(parsed) => parsed,
                Err(message) => return Response::error(400, message),
            };
            let start = start.unwrap_or(default_start);
            if let Err(error) = scenario.robot.validate_config(&start) {
                return Response::error(400, error.message);
            }
            start_task(state, "pick_place", scenario, move |space| {
                pick_place(space, &start, object, place, options)
            })
        }
        "/api/task/follow" => {
            let (waypoints, start) = match api::parse_follow_request(&body) {
                Ok(parsed) => parsed,
                Err(message) => return Response::error(400, message),
            };
            let start = start.unwrap_or(default_start);
            if let Err(error) = scenario.robot.validate_config(&start) {
                return Response::error(400, error.message);
            }
            start_task(state, "follow", scenario, move |space| {
                follow_path(space, &start, &waypoints, options)
            })
        }
        _ => Response::error(404, "unknown task"),
    }
}

fn spawn_job(
    state: &Arc<ServerState>,
    kind: &'static str,
    work: impl FnOnce() -> String + Send + 'static,
) -> Response {
    let active = state.workers.fetch_add(1, Ordering::SeqCst) + 1;
    if active > MAX_PLAN_WORKERS {
        state.workers.fetch_sub(1, Ordering::SeqCst);
        return Response::error(429, "too many concurrent jobs");
    }
    let job_id = match state.jobs.create(kind) {
        Some(id) => id,
        None => {
            state.workers.fetch_sub(1, Ordering::SeqCst);
            return Response::error(429, "job table is full");
        }
    };
    let jobs = state.jobs.clone();
    let bus = state.bus.clone();
    let workers = state.workers.clone();
    let started = thread::Builder::new()
        .name(format!("kinetic-{}-{}", kind, job_id))
        .spawn(move || {
            jobs.start(job_id);
            bus.publish(
                "job",
                format!("{{\"id\":{},\"state\":\"running\"}}", job_id),
            );
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(work));
            match outcome {
                Ok(payload) => {
                    jobs.succeed(job_id, payload);
                    bus.publish("job", format!("{{\"id\":{},\"state\":\"done\"}}", job_id));
                }
                Err(_) => {
                    jobs.fail(job_id, "task worker panicked");
                    bus.publish("job", format!("{{\"id\":{},\"state\":\"failed\"}}", job_id));
                }
            }
            workers.fetch_sub(1, Ordering::SeqCst);
        });
    if started.is_err() {
        state.jobs.fail(job_id, "could not spawn task thread");
        state.workers.fetch_sub(1, Ordering::SeqCst);
        return Response::error(500, "could not spawn task thread");
    }
    let body = Json::object(vec![
        ("job_id".to_owned(), Json::from(job_id)),
        ("state".to_owned(), Json::from("queued")),
        ("kind".to_owned(), Json::from(kind)),
    ]);
    Response::json(202, to_string(&body))
}

fn handle_render(state: &Arc<ServerState>, request: &Request) -> Response {
    let body = match request.body_text() {
        Ok(body) => body,
        Err(error) => return Response::error(400, error.message),
    };
    let value = match parse(body) {
        Ok(value) => value,
        Err(error) => return Response::error(400, error.to_string()),
    };
    let scenario = match parse_optional_scene(state, &value) {
        Ok(scenario) => scenario,
        Err(message) => return Response::error(400, message),
    };
    let q = if value.get("q").is_some() {
        match api::parse_q_value(&value, "q") {
            Ok(q) => q,
            Err(message) => return Response::error(400, message),
        }
    } else {
        scenario.spec.q.clone()
    };
    let width = value
        .get("width")
        .and_then(Json::as_f64)
        .map(|value| value.clamp(0.0, 4096.0) as u32)
        .unwrap_or(640);
    let height = value
        .get("height")
        .and_then(Json::as_f64)
        .map(|value| value.clamp(0.0, 4096.0) as u32)
        .unwrap_or(480);
    let path = match value.get("path").and_then(Json::as_array) {
        Some(items) => {
            if items.len() > crate::render::MAX_RENDER_PATH_POINTS {
                return Response::error(400, "render path has too many points");
            }
            let mut path = Vec::with_capacity(items.len());
            for item in items {
                let values = match item.as_array() {
                    Some(values) if !values.is_empty() && values.len() <= 64 => values,
                    _ => return Response::error(400, "render path points must be arrays"),
                };
                let mut q = Vec::with_capacity(values.len());
                for value in values {
                    match value.as_f64() {
                        Some(value) => q.push(value),
                        None => return Response::error(400, "render path values must be finite"),
                    }
                }
                path.push(q);
            }
            Some(path)
        }
        None => None,
    };
    let result = match &path {
        Some(path) => crate::render::render_path_png(&scenario, &q, path, width, height),
        None => crate::render::render_png(&scenario, &q, width, height),
    };
    match result {
        Ok(png) => Response::new(200).with_body("image/png", png),
        Err(error) => Response::error(400, error.message),
    }
}

fn generate_token() -> String {
    let mut output = String::with_capacity(32);
    for round in 0..4u64 {
        let mut first = std::collections::hash_map::RandomState::new().build_hasher();
        first.write_u64(round);
        first.write_u64(
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|duration| duration.as_nanos() as u64)
                .unwrap_or(0),
        );
        first.write_u64(std::process::id() as u64);
        let value = first.finish();
        output.push_str(&format!("{:016x}", value));
    }
    output
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpStream;

    fn start_test_server() -> ServerHandle {
        start(ServerConfig { port: 0 }).expect("server")
    }

    fn raw_request_bytes(addr: SocketAddr, raw: &str) -> (u16, Vec<u8>) {
        let mut stream = TcpStream::connect(addr).expect("connect");
        stream
            .set_read_timeout(Some(Duration::from_secs(30)))
            .expect("timeout");
        stream.write_all(raw.as_bytes()).expect("write");
        stream.shutdown(std::net::Shutdown::Write).ok();
        let mut response = Vec::new();
        let mut buffer = [0u8; 8192];
        loop {
            match stream.read(&mut buffer) {
                Ok(0) => break,
                Ok(read) => response.extend_from_slice(&buffer[..read]),
                Err(error) if error.kind() == std::io::ErrorKind::ConnectionReset => break,
                Err(error) => panic!("read failed: {}", error),
            }
        }
        let marker = b"\r\n\r\n";
        let split = response
            .windows(marker.len())
            .position(|window| window == marker)
            .unwrap_or(response.len());
        let head = String::from_utf8_lossy(&response[..split]);
        let body = if split + marker.len() <= response.len() {
            response[split + marker.len()..].to_vec()
        } else {
            Vec::new()
        };
        let status = head
            .lines()
            .next()
            .and_then(|line| line.split_whitespace().nth(1))
            .and_then(|value| value.parse().ok())
            .unwrap_or(0);
        (status, body)
    }

    fn raw_request(addr: SocketAddr, raw: &str) -> (u16, String) {
        let (status, body) = raw_request_bytes(addr, raw);
        (status, String::from_utf8_lossy(&body).into_owned())
    }

    fn get(addr: SocketAddr, path: &str, token: Option<&str>) -> (u16, String) {
        let token_header = token
            .map(|value| format!("X-Kinetic-Token: {}\r\n", value))
            .unwrap_or_default();
        raw_request(
            addr,
            &format!(
                "GET {} HTTP/1.1\r\nHost: localhost\r\n{}\r\n",
                path, token_header
            ),
        )
    }

    fn post(addr: SocketAddr, path: &str, token: &str, body: &str) -> (u16, String) {
        raw_request(
            addr,
            &format!(
                "POST {} HTTP/1.1\r\nHost: localhost\r\nX-Kinetic-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
                path,
                token,
                body.len(),
                body
            ),
        )
    }

    #[test]
    fn root_requires_token_and_serves_html() {
        let server = start_test_server();
        let (status, _) = get(server.addr(), "/", None);
        assert_eq!(status, 401);
        let (status, body) = get(server.addr(), &format!("/?token={}", server.token()), None);
        assert_eq!(status, 200);
        assert!(body.contains("Kinetic"));
        assert!(body.contains("/assets/studio.js"));
        let (status, _) = get(server.addr(), "/assets/studio.css", None);
        assert_eq!(status, 200);
    }

    #[test]
    fn api_requires_token() {
        let server = start_test_server();
        let (status, _) = get(server.addr(), "/api/meta", None);
        assert_eq!(status, 401);
        let (status, body) = get(server.addr(), "/api/meta", Some(server.token()));
        assert_eq!(status, 200);
        let value = parse(&body).expect("json");
        assert!(value.get("robots").is_some());
    }

    #[test]
    fn scene_fk_and_check_round_trip() {
        let server = start_test_server();
        let (status, body) = get(server.addr(), "/api/scene", Some(server.token()));
        assert_eq!(status, 200);
        let scene = parse(&body)
            .expect("json")
            .get("scene")
            .cloned()
            .expect("scene");
        let q = scene.get("q").cloned().expect("q");
        let q_text = to_string(&q);
        let (status, fk_body) = post(
            server.addr(),
            "/api/fk",
            server.token(),
            &format!("{{\"q\":{}}}", q_text),
        );
        assert_eq!(status, 200);
        assert!(parse(&fk_body).expect("fk").get("links").is_some());
        let (status, check_body) = post(
            server.addr(),
            "/api/check",
            server.token(),
            &format!("{{\"q\":{},\"scene\":{}}}", q_text, to_string(&scene)),
        );
        assert_eq!(status, 200);
        let check = parse(&check_body).expect("check");
        assert!(check
            .get("report")
            .and_then(|report| report.get("checked_pairs"))
            .is_some());
        let (status, _) = post(server.addr(), "/api/check", server.token(), "{\"q\":[]}");
        assert_eq!(status, 400);
    }

    #[test]
    fn bad_scene_is_rejected() {
        let server = start_test_server();
        let (status, body) = post(
            server.addr(),
            "/api/scene",
            server.token(),
            "{\"robot\":\"nope\"}",
        );
        assert_eq!(status, 400);
        assert!(body.contains("error"));
    }

    #[test]
    fn plan_job_runs_and_reports_result() {
        let server = start_test_server();
        let mut scene = SceneSpec::default_arm();
        scene.goal = GoalSpec::Joints(scene.q.clone());
        scene.planner.max_iterations = 50;
        scene.planner.max_nodes = 50;
        let body = format!("{{\"scene\":{}}}", scene.to_json());
        let (status, body) = post(server.addr(), "/api/plan", server.token(), &body);
        assert_eq!(status, 202, "{}", body);
        let job = parse(&body).expect("json");
        let id = job.get("job_id").and_then(Json::as_i64).expect("job id");
        let deadline = Instant::now() + Duration::from_secs(30);
        loop {
            let (status, body) = get(
                server.addr(),
                &format!("/api/jobs/{}", id),
                Some(server.token()),
            );
            assert_eq!(status, 200);
            let value = parse(&body).expect("json");
            let job_state = value.get("state").and_then(Json::as_str).unwrap_or("");
            if job_state == "done" || job_state == "failed" {
                assert_eq!(job_state, "done");
                let result = value.get("result").expect("result");
                assert_eq!(result.get("success").and_then(Json::as_bool), Some(true));
                break;
            }
            assert!(Instant::now() < deadline, "job did not finish");
            thread::sleep(Duration::from_millis(50));
        }
    }

    #[test]
    fn reach_task_job_runs() {
        let server = start_test_server();
        let scenario = Scenario::default_arm().expect("scenario");
        let goal = match &scenario.spec.goal {
            GoalSpec::Joints(q) => q.clone(),
            _ => scenario.spec.q.clone(),
        };
        let target = kinetic_kinematics::fk(&scenario.robot, &goal)
            .expect("fk")
            .ee_pose
            .to_pose();
        let body = Json::object(vec![(
            "target".to_owned(),
            crate::json_util::pose_json(target),
        )]);
        let (status, body) = post(
            server.addr(),
            "/api/task/reach",
            server.token(),
            &to_string(&body),
        );
        assert_eq!(status, 202, "{}", body);
        let job = parse(&body).expect("json");
        let id = job.get("job_id").and_then(Json::as_i64).expect("job id");
        let deadline = Instant::now() + Duration::from_secs(30);
        loop {
            let (status, body) = get(
                server.addr(),
                &format!("/api/jobs/{}", id),
                Some(server.token()),
            );
            assert_eq!(status, 200);
            let value = parse(&body).expect("json");
            let job_state = value.get("state").and_then(Json::as_str).unwrap_or("");
            if job_state == "done" {
                let result = value.get("result").expect("result");
                assert_eq!(result.get("kind").and_then(Json::as_str), Some("reach"));
                assert_eq!(result.get("success").and_then(Json::as_bool), Some(true));
                assert!(result.get("stages").and_then(Json::as_array).is_some());
                break;
            }
            assert_eq!(job_state, "running");
            assert!(Instant::now() < deadline, "task did not finish");
            thread::sleep(Duration::from_millis(50));
        }
    }

    #[test]
    fn sse_stream_sends_hello() {
        let server = start_test_server();
        let mut stream = TcpStream::connect(server.addr()).expect("connect");
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .expect("timeout");
        let request = format!(
            "GET /api/events?token={} HTTP/1.1\r\nHost: localhost\r\n\r\n",
            server.token()
        );
        stream.write_all(request.as_bytes()).expect("write");
        let mut text = String::new();
        let mut buffer = [0u8; 2048];
        let deadline = Instant::now() + Duration::from_secs(3);
        while !text.contains("event: hello") && Instant::now() < deadline {
            let read = stream.read(&mut buffer).expect("read");
            if read == 0 {
                break;
            }
            text.push_str(&String::from_utf8_lossy(&buffer[..read]));
        }
        assert!(text.starts_with("HTTP/1.1 200 OK"));
        assert!(text.contains("event: hello"), "{}", text);
    }

    #[test]
    fn unknown_routes_and_methods() {
        let server = start_test_server();
        let (status, _) = get(server.addr(), "/api/nope", Some(server.token()));
        assert_eq!(status, 404);
        let (status, _) = get(server.addr(), "/api/fk", Some(server.token()));
        assert_eq!(status, 405);
    }

    #[test]
    fn render_endpoint_returns_png() {
        let server = start_test_server();
        let body = "{\"width\":192,\"height\":144}";
        let (status, bytes) = raw_request_bytes(
            server.addr(),
            &format!(
                "POST /api/render HTTP/1.1\r\nHost: localhost\r\nX-Kinetic-Token: {}\r\nContent-Length: {}\r\n\r\n{}",
                server.token(),
                body.len(),
                body
            ),
        );
        assert_eq!(status, 200);
        assert_eq!(
            &bytes[..8],
            &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]
        );
        assert_eq!(
            u32::from_be_bytes(bytes[16..20].try_into().expect("width")),
            192
        );
        assert_eq!(
            u32::from_be_bytes(bytes[20..24].try_into().expect("height")),
            144
        );
    }

    #[test]
    fn token_comparison_is_exact() {
        assert!(constant_time_eq(b"abcd", b"abcd"));
        assert!(!constant_time_eq(b"abcd", b"abce"));
        assert!(!constant_time_eq(b"abcd", b"abc"));
    }
}
