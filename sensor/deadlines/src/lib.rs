// SPDX-License-Identifier: BSD-3-Clause
//! One deadline for each of several clients, behind a single alarm, such as
//! one compare of a timer.
//!
//! A client sets a deadline and is signalled once when it has passed. The
//! alarm is kept at the earliest deadline there is. The clock decides, not
//! the alarm: a client is signalled only once the clock says that its deadline
//! has passed, so an alarm that is a little early, or that cannot reach as far
//! as the deadline, is set again and no client sees it.
//!
//! Every operation ends in bounded time whatever the clients ask for, so a
//! server can run it inside a call. Each time round its loop, [`Deadlines`]
//! signals a client, or leaves with the alarm set, or has found the earliest
//! deadline passed by the alarm's count, which the clock then agrees with in
//! at most the time the two can differ.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use sensor_core::bus::{Clock, Instant};

/// Interrupts once, at a time.
pub trait Alarm {
    /// Asks for an interrupt at `at`, in place of any asked for before. `now`
    /// is the clock's last reading, and is before `at`. `false` if the alarm
    /// finds that `at` has already passed: no interrupt will come.
    fn set(&mut self, at: Instant, now: Instant) -> bool;

    /// Asks for none.
    fn clear(&mut self);
}

/// The deadlines of `N` clients.
pub struct Deadlines<const N: usize> {
    at: [Option<Instant>; N],
    /// What the alarm is set to.
    armed: Option<Instant>,
}

impl<const N: usize> Default for Deadlines<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Deadlines<N> {
    pub const fn new() -> Self {
        Deadlines {
            at: [None; N],
            armed: None,
        }
    }

    /// Sets the client's deadline, in place of any it had. `true` if it is
    /// signalled for it, now or later; `false` if the deadline had already
    /// passed, and then it is not.
    ///
    /// `signal` is called with every client whose deadline has passed, whoever
    /// is calling.
    ///
    /// Panics unless `client < N`: the number is the server's own.
    pub fn set(
        &mut self,
        client: usize,
        deadline: Instant,
        clock: &impl Clock,
        alarm: &mut impl Alarm,
        signal: impl FnMut(usize),
    ) -> bool {
        let ahead = deadline > clock.now();
        self.at[client] = ahead.then_some(deadline);
        self.settle(clock, alarm, signal);
        ahead
    }

    /// Drops the client's deadline. A signal already sent for it stands.
    ///
    /// Panics unless `client < N`.
    pub fn cancel(
        &mut self,
        client: usize,
        clock: &impl Clock,
        alarm: &mut impl Alarm,
        signal: impl FnMut(usize),
    ) {
        self.at[client] = None;
        self.settle(clock, alarm, signal);
    }

    /// The alarm has interrupted, and will not again until it is set.
    pub fn alarmed(
        &mut self,
        clock: &impl Clock,
        alarm: &mut impl Alarm,
        signal: impl FnMut(usize),
    ) {
        self.armed = None;
        self.settle(clock, alarm, signal);
    }

    /// Signals the clients whose deadline has passed although the alarm has not
    /// rung, and otherwise does nothing. A server that calls this whenever it
    /// runs for another reason is late, but not for ever, if an alarm fails.
    pub fn catch_up(
        &mut self,
        clock: &impl Clock,
        alarm: &mut impl Alarm,
        signal: impl FnMut(usize),
    ) {
        self.settle(clock, alarm, signal);
    }

    /// Signals the clients whose deadline has passed, and sets the alarm to
    /// the earliest that has not.
    fn settle(
        &mut self,
        clock: &impl Clock,
        alarm: &mut impl Alarm,
        mut signal: impl FnMut(usize),
    ) {
        loop {
            let now = clock.now();
            for (client, at) in self.at.iter_mut().enumerate() {
                if at.is_some_and(|t| t <= now) {
                    *at = None;
                    signal(client);
                }
            }
            let next = self.at.iter().flatten().min().copied();
            if next == self.armed {
                return;
            }
            self.armed = next;
            match next {
                None => return alarm.clear(),
                Some(t) if alarm.set(t, now) => return,
                Some(_) => self.armed = None,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    /// A clock that moves on by `step` each time it is read.
    struct StepClock {
        ns: Cell<i64>,
        step: i64,
    }

    impl Clock for StepClock {
        fn now(&self) -> Instant {
            self.ns.set(self.ns.get() + self.step);
            Instant::from_nanos(self.ns.get())
        }

        fn sleep_until(&self, _: Instant) {
            unreachable!("nothing here sleeps");
        }
    }

    /// An alarm that rings `early` before it should, and never further ahead
    /// than `reach`.
    struct FakeAlarm {
        early: i64,
        reach: i64,
        rings: Option<i64>,
        sets: u32,
    }

    impl Alarm for FakeAlarm {
        fn set(&mut self, at: Instant, now: Instant) -> bool {
            assert!(at > now, "set to a time that has passed");
            self.sets += 1;
            // What is left, less the error, but at least one tick, as a
            // counter does it.
            let ticks = (at.as_nanos() - now.as_nanos() - self.early).clamp(1, self.reach);
            self.rings = Some(now.as_nanos() + ticks);
            true
        }

        fn clear(&mut self) {
            self.rings = None;
        }
    }

    struct Bench<const N: usize> {
        clock: StepClock,
        alarm: FakeAlarm,
        deadlines: Deadlines<N>,
        /// Every signal: the client and the time.
        signals: Vec<(usize, i64)>,
    }

    impl<const N: usize> Bench<N> {
        fn new(early: i64, reach: i64) -> Self {
            Bench {
                clock: StepClock {
                    ns: Cell::new(0),
                    step: 0,
                },
                alarm: FakeAlarm {
                    early,
                    reach,
                    rings: None,
                    sets: 0,
                },
                deadlines: Deadlines::new(),
                signals: Vec::new(),
            }
        }

        fn time(&self) -> i64 {
            self.clock.ns.get()
        }

        fn set(&mut self, client: usize, at: i64) -> bool {
            let (clock, signals) = (&self.clock, &mut self.signals);
            self.deadlines.set(
                client,
                Instant::from_nanos(at),
                clock,
                &mut self.alarm,
                |c| signals.push((c, clock.ns.get())),
            )
        }

        fn cancel(&mut self, client: usize) {
            let (clock, signals) = (&self.clock, &mut self.signals);
            self.deadlines.cancel(client, clock, &mut self.alarm, |c| {
                signals.push((c, clock.ns.get()))
            });
        }

        fn catch_up(&mut self) {
            let (clock, signals) = (&self.clock, &mut self.signals);
            self.deadlines.catch_up(clock, &mut self.alarm, |c| {
                signals.push((c, clock.ns.get()))
            });
        }

        /// Lets the time pass until `end`, taking every alarm on the way.
        fn pass(&mut self, end: i64) {
            while let Some(t) = self.alarm.rings.filter(|t| *t <= end) {
                self.alarm.rings = None;
                self.clock.ns.set(self.time().max(t));
                let (clock, signals) = (&self.clock, &mut self.signals);
                self.deadlines.alarmed(clock, &mut self.alarm, |c| {
                    signals.push((c, clock.ns.get()))
                });
            }
            self.clock.ns.set(self.time().max(end));
        }
    }

    const FAR: i64 = i64::MAX;

    #[test]
    fn each_client_is_signalled_once_at_its_own_deadline() {
        let mut b = Bench::<3>::new(0, FAR);
        assert!(b.set(0, 300) && b.set(1, 100) && b.set(2, 200));
        b.pass(1000);
        assert_eq!(b.signals, [(1, 100), (2, 200), (0, 300)]);
        assert_eq!(b.alarm.rings, None);
    }

    #[test]
    fn a_deadline_that_has_passed_is_refused_and_drops_the_one_before() {
        let mut b = Bench::<2>::new(0, FAR);
        b.pass(50);
        assert!(!b.set(0, 49));
        assert!(!b.set(0, 50), "one that is now has passed too");
        assert!(b.set(0, 80));
        assert!(!b.set(0, 10));
        b.pass(1000);
        assert_eq!(b.signals, []);
    }

    #[test]
    fn a_new_deadline_replaces_the_old_one_either_way() {
        for (first, second) in [(100, 200), (200, 100)] {
            let mut b = Bench::<1>::new(0, FAR);
            assert!(b.set(0, first) && b.set(0, second));
            b.pass(1000);
            assert_eq!(b.signals, [(0, second)]);
        }
    }

    #[test]
    fn a_deadline_for_ever_away_is_kept_and_disturbs_no_one() {
        let mut b = Bench::<2>::new(0, FAR);
        assert!(b.set(0, i64::MAX) && b.set(1, 100));
        b.pass(1000);
        assert_eq!(b.signals, [(1, 100)]);
    }

    #[test]
    fn an_early_alarm_is_set_again_and_no_client_sees_it() {
        let mut b = Bench::<2>::new(3, FAR);
        assert!(b.set(0, 100) && b.set(1, 102));
        b.pass(1000);
        assert_eq!(b.signals, [(0, 100), (1, 102)]);
        assert!(b.alarm.sets > 2);
    }

    #[test]
    fn a_deadline_beyond_the_alarms_reach_takes_several_alarms() {
        let mut b = Bench::<1>::new(0, 40);
        assert!(b.set(0, 100));
        b.pass(1000);
        assert_eq!((&b.signals[..], b.alarm.sets), (&[(0, 100)][..], 3));
    }

    /// Setting the alarm costs the caller register writes, and a client that
    /// calls without end should not make the server write more than it must.
    #[test]
    fn the_alarm_is_left_alone_while_the_earliest_deadline_stands() {
        let mut b = Bench::<2>::new(0, FAR);
        assert!(b.set(0, 100));
        for at in 200..300 {
            assert!(b.set(1, at));
        }
        b.cancel(1);
        assert_eq!(b.alarm.sets, 1);
        b.pass(100);
        assert_eq!(b.signals, [(0, 100)]);
    }

    #[test]
    fn the_alarm_is_cleared_when_the_last_deadline_is_cancelled() {
        let mut b = Bench::<2>::new(0, FAR);
        assert!(b.set(0, 10));
        assert!(b.set(1, 20));
        b.cancel(0);
        assert_eq!(b.alarm.rings, Some(20));
        b.cancel(1);
        assert_eq!(b.alarm.rings, None);
    }

    #[test]
    fn a_deadline_whose_alarm_never_rang_is_signalled_at_the_next_look() {
        let mut b = Bench::<2>::new(0, FAR);
        assert!(b.set(0, 100) && b.set(1, 200));
        b.alarm.rings = None;
        b.pass(150);
        assert_eq!(b.signals, []);
        b.catch_up();
        assert_eq!(b.signals, [(0, 150)]);
        // The alarm is set again, for the other client.
        b.pass(1000);
        assert_eq!(b.signals, [(0, 150), (1, 200)]);
    }

    #[test]
    fn a_look_before_any_deadline_changes_nothing() {
        let mut b = Bench::<2>::new(0, FAR);
        b.catch_up();
        assert!(b.set(0, 100));
        b.pass(99);
        b.catch_up();
        assert_eq!((&b.signals[..], b.alarm.sets), (&[][..], 1));
        b.pass(1000);
        b.catch_up();
        assert_eq!(b.signals, [(0, 100)]);
    }

    /// The time can pass a deadline between the first look at the clock and
    /// the alarm being set. The caller was told that a signal comes.
    #[test]
    fn a_deadline_that_passes_while_it_is_set_is_signalled() {
        let mut b = Bench::<2>::new(0, FAR);
        assert!(b.set(1, 7));
        b.clock.step = 5;
        assert!(b.set(0, 8));
        assert_eq!(b.signals, [(0, 10), (1, 10)]);
        assert_eq!(b.alarm.rings, None);
    }

    /// An alarm whose counter runs a little ahead of the clock, so it finds a
    /// time passed that the clock does not.
    #[test]
    fn a_deadline_the_alarm_finds_passed_is_waited_for_and_signalled() {
        struct Ahead(u32);
        impl Alarm for Ahead {
            fn set(&mut self, _: Instant, _: Instant) -> bool {
                self.0 += 1;
                false
            }
            fn clear(&mut self) {}
        }
        let clock = StepClock {
            ns: Cell::new(0),
            step: 1,
        };
        let (mut alarm, mut signals) = (Ahead(0), Vec::new());
        let mut deadlines = Deadlines::<1>::new();
        let at = Instant::from_nanos(5);
        assert!(deadlines.set(0, at, &clock, &mut alarm, |c| {
            signals.push((c, clock.ns.get()))
        }));
        assert_eq!(signals, [(0, 5)]);
        assert_eq!(alarm.0, 3);
    }

    /// Every order of 5 steps out of: each of 3 clients sets a near or a far
    /// deadline or drops its own, or time passes. Compared with a list of what
    /// each client is owed, worked out without an alarm.
    #[test]
    fn every_order_of_steps_signals_what_is_owed_and_nothing_else() {
        const STEPS: u32 = 5;
        const CHOICES: u32 = 3 * 3 + 1;
        for early in [0, 2] {
            for order in 0..CHOICES.pow(STEPS) {
                let mut b = Bench::<3>::new(early, FAR);
                let mut owed: [Option<i64>; 3] = [None; 3];
                let mut expected = Vec::new();
                let mut due = |owed: &mut [Option<i64>; 3], end: i64| {
                    let mut now: Vec<(usize, i64)> = (0..3)
                        .filter_map(|c| owed[c].filter(|t| *t <= end).map(|t| (c, t)))
                        .collect();
                    now.sort_by_key(|(c, t)| (*t, *c));
                    for (c, t) in now {
                        owed[c] = None;
                        expected.push((c, t));
                    }
                };
                let mut rest = order;
                for _ in 0..STEPS {
                    let (choice, client) = (rest % CHOICES, (rest % CHOICES / 3) as usize);
                    rest /= CHOICES;
                    let now = b.time();
                    match (client, choice % 3) {
                        (3, _) => {
                            b.pass(now + 10);
                            due(&mut owed, now + 10);
                        }
                        (c, 2) => {
                            b.cancel(c);
                            owed[c] = None;
                        }
                        (c, near) => {
                            let at = now + if near == 0 { 7 } else { 15 };
                            assert!(b.set(c, at));
                            owed[c] = Some(at);
                        }
                    }
                }
                b.pass(1000);
                due(&mut owed, 1000);
                assert_eq!(b.signals, expected, "order {order}, alarm {early} early");
                assert_eq!(b.alarm.rings, None);
            }
        }
    }
}
