//! Bounded asynchronous job records for planning requests.

use std::collections::BTreeMap;
use std::sync::Mutex;

/// Maximum jobs retained by the store.
pub const MAX_JOBS: usize = 64;

/// Lifecycle state of a job.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum JobState {
    Queued,
    Running,
    Done,
    Failed,
}

impl JobState {
    pub fn as_str(&self) -> &'static str {
        match self {
            JobState::Queued => "queued",
            JobState::Running => "running",
            JobState::Done => "done",
            JobState::Failed => "failed",
        }
    }
}

/// A snapshot of a job, safe to serialize.
#[derive(Clone, Debug, PartialEq)]
pub struct JobSnapshot {
    pub id: u64,
    pub kind: String,
    pub state: JobState,
    pub result: Option<String>,
    pub error: Option<String>,
}

struct Job {
    id: u64,
    kind: String,
    state: JobState,
    result: Option<String>,
    error: Option<String>,
}

/// A fixed-capacity job table.
pub struct JobStore {
    jobs: Mutex<BTreeMap<u64, Job>>,
    next_id: Mutex<u64>,
}

impl JobStore {
    pub fn new() -> JobStore {
        JobStore {
            jobs: Mutex::new(BTreeMap::new()),
            next_id: Mutex::new(1),
        }
    }

    /// Creates a job, evicting the oldest finished job when full. Returns `None`
    /// when every retained job is still running.
    pub fn create(&self, kind: impl Into<String>) -> Option<u64> {
        let mut jobs = self.lock();
        if jobs.len() >= MAX_JOBS {
            let finished = jobs
                .iter()
                .find(|(_, job)| matches!(job.state, JobState::Done | JobState::Failed))
                .map(|(id, _)| *id);
            match finished {
                Some(id) => {
                    jobs.remove(&id);
                }
                None => return None,
            }
        }
        let mut next = match self.next_id.lock() {
            Ok(next) => next,
            Err(poisoned) => poisoned.into_inner(),
        };
        let id = *next;
        *next = next.wrapping_add(1);
        jobs.insert(
            id,
            Job {
                id,
                kind: kind.into(),
                state: JobState::Queued,
                result: None,
                error: None,
            },
        );
        Some(id)
    }

    pub fn start(&self, id: u64) -> bool {
        let mut jobs = self.lock();
        match jobs.get_mut(&id) {
            Some(job) if job.state == JobState::Queued => {
                job.state = JobState::Running;
                true
            }
            _ => false,
        }
    }

    pub fn succeed(&self, id: u64, result: impl Into<String>) -> bool {
        let mut jobs = self.lock();
        match jobs.get_mut(&id) {
            Some(job) if matches!(job.state, JobState::Queued | JobState::Running) => {
                job.state = JobState::Done;
                job.result = Some(result.into());
                true
            }
            _ => false,
        }
    }

    pub fn fail(&self, id: u64, error: impl Into<String>) -> bool {
        let mut jobs = self.lock();
        match jobs.get_mut(&id) {
            Some(job) if matches!(job.state, JobState::Queued | JobState::Running) => {
                job.state = JobState::Failed;
                job.error = Some(error.into());
                true
            }
            _ => false,
        }
    }

    pub fn get(&self, id: u64) -> Option<JobSnapshot> {
        let jobs = self.lock();
        jobs.get(&id).map(|job| JobSnapshot {
            id: job.id,
            kind: job.kind.clone(),
            state: job.state.clone(),
            result: job.result.clone(),
            error: job.error.clone(),
        })
    }

    pub fn len(&self) -> usize {
        self.lock().len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn running_count(&self) -> usize {
        self.lock()
            .values()
            .filter(|job| matches!(job.state, JobState::Queued | JobState::Running))
            .count()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, BTreeMap<u64, Job>> {
        match self.jobs.lock() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        }
    }
}

impl Default for JobStore {
    fn default() -> Self {
        JobStore::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lifecycle() {
        let store = JobStore::new();
        let id = store.create("plan").expect("job");
        assert_eq!(store.get(id).expect("snapshot").state, JobState::Queued);
        assert!(store.start(id));
        assert_eq!(store.get(id).expect("snapshot").state, JobState::Running);
        assert!(store.succeed(id, "{\"ok\":true}"));
        let snapshot = store.get(id).expect("snapshot");
        assert_eq!(snapshot.state, JobState::Done);
        assert_eq!(snapshot.result.as_deref(), Some("{\"ok\":true}"));
        assert!(!store.succeed(id, "again"));
        assert!(!store.start(id));
    }

    #[test]
    fn failures_are_recorded() {
        let store = JobStore::new();
        let id = store.create("plan").expect("job");
        assert!(store.fail(id, "boom"));
        let snapshot = store.get(id).expect("snapshot");
        assert_eq!(snapshot.state, JobState::Failed);
        assert_eq!(snapshot.error.as_deref(), Some("boom"));
    }

    #[test]
    fn capacity_evicts_finished_jobs() {
        let store = JobStore::new();
        let mut ids = Vec::new();
        for index in 0..MAX_JOBS {
            let id = store.create(format!("job-{}", index)).expect("job");
            store.succeed(id, "done");
            ids.push(id);
        }
        assert_eq!(store.len(), MAX_JOBS);
        let new_id = store.create("replacement").expect("job");
        assert_eq!(store.len(), MAX_JOBS);
        assert!(store.get(ids[0]).is_none());
        assert!(store.get(new_id).is_some());
    }

    #[test]
    fn all_running_store_refuses_new_jobs() {
        let store = JobStore::new();
        for _ in 0..MAX_JOBS {
            let id = store.create("running").expect("job");
            store.start(id);
        }
        assert!(store.create("extra").is_none());
        assert_eq!(store.running_count(), MAX_JOBS);
    }

    #[test]
    fn missing_jobs_return_none() {
        let store = JobStore::new();
        assert!(store.get(999).is_none());
        assert!(!store.start(999));
        assert!(!store.succeed(999, "x"));
        assert!(!store.fail(999, "x"));
    }
}
