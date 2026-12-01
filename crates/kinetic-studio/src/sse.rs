//! A bounded server-sent-events broadcaster.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

/// One server-sent event.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Event {
    pub id: u64,
    pub name: String,
    pub data: String,
}

#[derive(Default)]
struct State {
    next_id: u64,
    events: VecDeque<Event>,
    closed: bool,
}

/// Thread-safe event fan-out with a bounded history.
#[derive(Clone)]
pub struct Broadcaster {
    state: Arc<(Mutex<State>, Condvar)>,
    capacity: usize,
}

impl Broadcaster {
    pub fn new(capacity: usize) -> Broadcaster {
        Broadcaster {
            state: Arc::new((Mutex::new(State::default()), Condvar::new())),
            capacity: capacity.clamp(1, 4_096),
        }
    }

    /// Publishes an event, dropping the oldest when the history is full.
    pub fn publish(&self, name: impl Into<String>, data: impl Into<String>) -> u64 {
        let (lock, condvar) = &*self.state;
        let mut state = match lock.lock() {
            Ok(state) => state,
            Err(poisoned) => poisoned.into_inner(),
        };
        if state.closed {
            return state.next_id;
        }
        state.next_id = state.next_id.wrapping_add(1);
        let event = Event {
            id: state.next_id,
            name: name.into(),
            data: data.into(),
        };
        let id = event.id;
        state.events.push_back(event);
        while state.events.len() > self.capacity {
            state.events.pop_front();
        }
        condvar.notify_all();
        id
    }

    /// Subscribes to events published after this call.
    pub fn subscribe(&self) -> Subscription {
        let (lock, _) = &*self.state;
        let state = match lock.lock() {
            Ok(state) => state,
            Err(poisoned) => poisoned.into_inner(),
        };
        Subscription {
            broadcaster: self.clone(),
            next_id: state.next_id,
        }
    }

    /// Prevents future publishes and wakes subscribers.
    pub fn close(&self) {
        let (lock, condvar) = &*self.state;
        let mut state = match lock.lock() {
            Ok(state) => state,
            Err(poisoned) => poisoned.into_inner(),
        };
        state.closed = true;
        condvar.notify_all();
    }

    pub fn last_id(&self) -> u64 {
        let (lock, _) = &*self.state;
        let state = match lock.lock() {
            Ok(state) => state,
            Err(poisoned) => poisoned.into_inner(),
        };
        state.next_id
    }

    fn next_after(&self, last: u64, timeout: Duration) -> Option<(Event, u64)> {
        let (lock, condvar) = &*self.state;
        let mut state = match lock.lock() {
            Ok(state) => state,
            Err(poisoned) => poisoned.into_inner(),
        };
        loop {
            if let Some(event) = state.events.iter().find(|event| event.id > last) {
                return Some((event.clone(), event.id));
            }
            if state.closed {
                return None;
            }
            let (next_state, wait) = match condvar.wait_timeout(state, timeout) {
                Ok((state, result)) => (state, result),
                Err(poisoned) => {
                    let (state, result) = poisoned.into_inner();
                    (state, result)
                }
            };
            state = next_state;
            if wait.timed_out() {
                return None;
            }
        }
    }
}

/// A subscription cursor. Lagging subscribers skip dropped events.
pub struct Subscription {
    broadcaster: Broadcaster,
    next_id: u64,
}

impl Subscription {
    /// Waits for the next event, returning `None` on timeout or close.
    pub fn next(&mut self, timeout: Duration) -> Option<Event> {
        match self.broadcaster.next_after(self.next_id, timeout) {
            Some((event, id)) => {
                self.next_id = id;
                Some(event)
            }
            None => None,
        }
    }

    pub fn last_id(&self) -> u64 {
        self.next_id
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;
    use std::time::Duration;

    #[test]
    fn delivers_events_in_order() {
        let bus = Broadcaster::new(8);
        let mut subscription = bus.subscribe();
        assert_eq!(bus.publish("hello", "one"), 1);
        assert_eq!(bus.publish("hello", "two"), 2);
        let first = subscription.next(Duration::from_millis(50)).expect("event");
        assert_eq!(first.data, "one");
        assert_eq!(first.id, 1);
        let second = subscription.next(Duration::from_millis(50)).expect("event");
        assert_eq!(second.data, "two");
        assert!(subscription.next(Duration::from_millis(10)).is_none());
    }

    #[test]
    fn subscription_sees_only_new_events() {
        let bus = Broadcaster::new(8);
        bus.publish("old", "ignored");
        let mut subscription = bus.subscribe();
        bus.publish("new", "seen");
        let event = subscription.next(Duration::from_millis(50)).expect("event");
        assert_eq!(event.data, "seen");
    }

    #[test]
    fn history_is_bounded_and_lagging_subscriptions_skip() {
        let bus = Broadcaster::new(2);
        let mut subscription = bus.subscribe();
        bus.publish("a", "1");
        bus.publish("b", "2");
        bus.publish("c", "3");
        let event = subscription.next(Duration::from_millis(50)).expect("event");
        assert_eq!(event.data, "2");
        let event = subscription.next(Duration::from_millis(50)).expect("event");
        assert_eq!(event.data, "3");
        assert!(bus.last_id() >= 3);
    }

    #[test]
    fn waiting_subscriber_is_woken() {
        let bus = Broadcaster::new(8);
        let mut subscription = bus.subscribe();
        let handle = thread::spawn(move || {
            subscription
                .next(Duration::from_secs(1))
                .map(|event| event.data)
        });
        thread::sleep(Duration::from_millis(10));
        bus.publish("wake", "up");
        assert_eq!(handle.join().expect("thread"), Some("up".to_owned()));
    }

    #[test]
    fn close_wakes_subscribers() {
        let bus = Broadcaster::new(8);
        let mut subscription = bus.subscribe();
        let cloned = bus.clone();
        let handle = thread::spawn(move || {
            thread::sleep(Duration::from_millis(10));
            cloned.close();
        });
        assert!(subscription.next(Duration::from_secs(1)).is_none());
        handle.join().expect("thread");
        assert_eq!(bus.publish("late", "dropped"), bus.last_id());
    }
}
