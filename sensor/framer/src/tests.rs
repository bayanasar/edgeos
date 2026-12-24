// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const MS: i64 = 1_000_000;
const P: i64 = PERIOD.as_nanos() as i64;

const EXPECTED: [Expected; 3] = [
    Expected {
        sensor_id: 1,
        kind: Kind::Pressure,
        units: &[Unit::Pascal, Unit::DegC],
    },
    Expected {
        sensor_id: 2,
        kind: Kind::Analog,
        units: &[Unit::Volt; 4],
    },
    Expected {
        sensor_id: 3,
        kind: Kind::Temperature,
        units: &[Unit::DegC],
    },
];

fn at(ns: i64) -> Instant {
    Instant::from_nanos(ns)
}

/// A good sample for the slot.
fn sample(slot: usize, timestamp: i64, seq: u32) -> Sample {
    let mut ch = [Channel::default(); MAX_CHANNELS];
    for (i, (c, unit)) in ch.iter_mut().zip(EXPECTED[slot].units).enumerate() {
        *c = Channel {
            raw: 100 * slot as i32 + i as i32,
            value: -5 - i as i32,
            unit: *unit as u16,
            exp: -(i as i8),
            reserved: 0,
        };
    }
    Sample {
        timestamp,
        sensor_id: EXPECTED[slot].sensor_id,
        seq,
        epoch: 1,
        kind: EXPECTED[slot].kind as u16,
        flags: 0,
        ts_source: TsSource::DriverRead as u8,
        nchannels: EXPECTED[slot].units.len() as u8,
        ch,
        ..Sample::default()
    }
}

/// A framer whose first frame is number 1.
fn framer() -> Framer<3> {
    Framer::new(EXPECTED, at(0))
}

fn push(m: &mut Framer<3>, slot: usize, s: &Sample, now: i64) -> Result<(), Refusal> {
    let mut reply = [7; MESSAGE_WORDS];
    let words = sample_to_words(s);
    let r = m.serve(
        Caller::Driver(slot),
        FRAMER_PUSH,
        &words,
        at(now),
        &mut reply,
    );
    assert_eq!(
        (r.words, reply),
        (0, [7; MESSAGE_WORDS]),
        "no words in reply"
    );
    match r.label {
        0 => Ok(()),
        refusal => Err(Refusal::from_u64(refusal).expect("a refusal")),
    }
}

/// The frame a consumer gets at `now`, through its words.
fn fetch(m: &mut Framer<3>, now: i64) -> Option<Frame<3>> {
    let mut reply = [0; MESSAGE_WORDS];
    let r = m.serve(Caller::Consumer, FRAMER_FETCH, &[], at(now), &mut reply);
    match r.label {
        0 => Some(Frame::from_words(&reply[..r.words]).expect("a frame")),
        FRAMER_NONE => None,
        label => panic!("label {label:#x}"),
    }
}

/// Slot 0 of the frame at `now`.
fn slot0(m: &mut Framer<3>, now: i64) -> Slot {
    fetch(m, now).expect("a frame").slots[0]
}

// The rule at its edges.

#[test]
fn a_sample_pushed_just_before_the_frame_time_is_in_that_frame() {
    let mut m = framer();
    let s = sample(0, P - 1, 0);
    assert_eq!(push(&mut m, 0, &s, P - 1), Ok(()));
    assert_eq!(fetch(&mut m, P - 1), None, "the frame has not closed");
    let f = fetch(&mut m, P).unwrap();
    assert_eq!((f.time, f.number), (at(P), 1));
    assert_eq!(f.slots[0], Slot::Fresh(s));
    assert_eq!(f.age(0), Some(Duration::from_nanos(1)));
}

/// Taken and pushed at T itself: the frame for T closes first, so the sample
/// lands in the next one, and is fresh there though a whole period old. With
/// fresh meaning less than a period it would be fresh in no frame at all.
#[test]
fn a_sample_taken_and_pushed_at_the_frame_time_is_fresh_in_the_next_frame() {
    let mut m = framer();
    let s = sample(0, P, 0);
    assert_eq!(push(&mut m, 0, &s, P), Ok(()));
    let first = fetch(&mut m, P).unwrap();
    assert_eq!((first.number, first.slots[0]), (1, Slot::Missing));
    let second = fetch(&mut m, 2 * P).unwrap();
    assert_eq!((second.number, second.slots[0]), (2, Slot::Fresh(s)));
    assert_eq!(second.age(0), Some(PERIOD));
}

#[test]
fn a_sample_taken_just_after_the_frame_time_is_in_the_next_frame() {
    let mut m = framer();
    let s = sample(0, P + 1, 0);
    assert_eq!(push(&mut m, 0, &s, P + 1), Ok(()));
    assert_eq!(fetch(&mut m, P + 1).unwrap().slots[0], Slot::Missing);
    assert_eq!(slot0(&mut m, 2 * P), Slot::Fresh(s));
}

/// Taken before T but pushed at T: too late for that frame, and stale in the
/// next.
#[test]
fn a_sample_that_arrives_at_the_frame_time_is_too_late_for_it() {
    let mut m = framer();
    let s = sample(0, P - 1, 0);
    assert_eq!(push(&mut m, 0, &s, P), Ok(()));
    assert_eq!(fetch(&mut m, P).unwrap().slots[0], Slot::Missing);
    assert_eq!(slot0(&mut m, 2 * P), Slot::Stale(s));
}

/// Whichever call comes at T first, the frame has closed before the call is
/// served, from what was there before it.
#[test]
fn the_frame_closes_before_the_call_that_arrives_at_its_time_is_served() {
    let (old, new) = (sample(0, P - 1, 0), sample(0, P, 1));

    // A push.
    let mut m = framer();
    push(&mut m, 0, &old, P - 1).unwrap();
    assert!(!m.take_closed());
    push(&mut m, 0, &new, P).unwrap();
    assert!(m.take_closed() && !m.take_closed());
    assert_eq!(m.frame().unwrap().slots[0], Slot::Fresh(old));
    assert_eq!(m.next_time(), at(2 * P));

    // A push that is refused: the refusal is the next frame's.
    let mut m = framer();
    push(&mut m, 0, &old, P - 1).unwrap();
    push(&mut m, 0, &old, P).unwrap_err();
    assert_eq!(m.frame().unwrap().slots[0], Slot::Fresh(old));
    assert!(matches!(slot0(&mut m, 2 * P), Slot::Refused { .. }));

    // A fetch.
    let mut m = framer();
    push(&mut m, 0, &old, P - 1).unwrap();
    assert_eq!(slot0(&mut m, P), Slot::Fresh(old));
    assert!(m.take_closed());

    // The server's own wake, and one that comes too early.
    let mut m = framer();
    m.tick(at(P - 1));
    assert!(!m.take_closed());
    m.tick(at(P));
    assert!(m.take_closed());
    assert_eq!(m.frame().unwrap().number, 1);
}

#[test]
fn several_frame_times_missed_in_a_row_close_one_frame_for_the_last() {
    let mut m = framer();
    let s = sample(0, P - 1, 0);
    push(&mut m, 0, &s, P - 1).unwrap();
    // Nothing until half way from the time of frame 4 to that of frame 5.
    let f = fetch(&mut m, 4 * P + P / 2).unwrap();
    assert_eq!((f.time, f.number), (at(4 * P), 4));
    assert_eq!(f.slots[0], Slot::Stale(s));
    assert!(m.take_closed() && !m.take_closed(), "one frame, not four");
    assert_eq!(m.next_time(), at(5 * P));
    assert_eq!(fetch(&mut m, 5 * P).unwrap().number, 5);

    // A push that ends the silence is served after the frame has closed.
    let late = sample(0, 9 * P, 1);
    push(&mut m, 0, &late, 9 * P + 1).unwrap();
    let f = *m.frame().unwrap();
    assert_eq!((f.number, f.slots[0]), (9, Slot::Missing));
    assert_eq!(slot0(&mut m, 10 * P), Slot::Fresh(late));
}

#[test]
fn a_sample_turns_stale_after_one_period_and_missing_after_five() {
    // Taken 1 ns into the first period, so it is 1 ns short of n periods old
    // at frame n; and exactly at the frame time, so it is a whole number old.
    for (taken, ages) in [(1, 1..=5), (P, 2..=6)] {
        let mut m = framer();
        let s = sample(0, taken, 0);
        push(&mut m, 0, &s, taken).unwrap();
        for n in ages.clone() {
            let expected = if n == *ages.start() {
                Slot::Fresh(s)
            } else {
                Slot::Stale(s)
            };
            assert_eq!(
                slot0(&mut m, n * P),
                expected,
                "taken at {taken}, frame {n}"
            );
        }
        assert_eq!(slot0(&mut m, (ages.end() + 1) * P), Slot::Missing);
    }
    // One nanosecond older than each bound.
    let old = |age: i64| Slot::at(at(10 * P), Some(sample(0, 10 * P - age, 0)));
    assert!(matches!(old(P), Slot::Fresh(_)) && matches!(old(P + 1), Slot::Stale(_)));
    assert!(matches!(old(5 * P), Slot::Stale(_)) && old(5 * P + 1) == Slot::Missing);
}

#[test]
fn a_newer_sample_replaces_an_older_one_in_the_same_period() {
    let mut m = framer();
    let (a, b) = (sample(0, 10, 0), sample(0, 20, 5));
    push(&mut m, 0, &a, 15).unwrap();
    push(&mut m, 0, &b, 25).unwrap();
    assert_eq!(slot0(&mut m, P), Slot::Fresh(b));
}

// What is refused.

/// The label of a push of `words` to slot 0 after the good sample 5 of epoch 1,
/// taken at 1000 and pushed at 2000.
fn refusal(words: &[u64]) -> Option<Refusal> {
    let mut m = framer();
    push(&mut m, 0, &sample(0, 1000, 5), 1500).unwrap();
    let r = m.serve(
        Caller::Driver(0),
        FRAMER_PUSH,
        words,
        at(2000),
        &mut [0; MESSAGE_WORDS],
    );
    let refused = Refusal::from_u64(r.label);
    assert_eq!(refused.is_none(), r.label == 0);
    // The frame says the same, with no sample, and the one after shows the
    // good sample again: the refusal changed nothing else.
    let slot = slot0(&mut m, P);
    match refused {
        Some(last) => {
            assert_eq!(slot, Slot::Refused { count: 1, last });
            assert_eq!(slot0(&mut m, 2 * P), Slot::Stale(sample(0, 1000, 5)));
        }
        None => assert!(matches!(slot, Slot::Fresh(s) if s.timestamp > 1000)),
    }
    refused
}

fn changed(change: impl FnOnce(&mut Sample)) -> Option<Refusal> {
    let mut s = sample(0, 1800, 6);
    change(&mut s);
    refusal(&sample_to_words(&s))
}

#[test]
fn a_good_sample_is_accepted() {
    assert_eq!(changed(|_| {}), None);
    assert_eq!(changed(|s| s.timestamp = 1001), None, "just after the last");
    assert_eq!(changed(|s| s.timestamp = 2000), None, "taken as it arrives");
    assert_eq!(changed(|s| s.seq = 90), None, "after a gap");
    assert_eq!(changed(|s| (s.epoch, s.seq) = (2, 0)), None, "a restart");
    assert_eq!(changed(|s| s.flags = 0x3f), None, "every flag there is");
    assert_eq!(changed(|s| s.ts_source = 2), None);
    assert_eq!(changed(|s| s.ch[0].exp = -9), None);
    // No value is judged.
    assert_eq!(changed(|s| s.ch[0].value = i32::MIN), None);
}

#[test]
fn a_push_of_another_length_is_refused() {
    let mut words = [0; 17];
    words[..16].copy_from_slice(&sample_to_words(&sample(0, 1800, 6)));
    assert_eq!(refusal(&words[..16]), None);
    for n in [0, 1, 15, 17] {
        assert_eq!(refusal(&words[..n]), Some(Refusal::Length), "{n} words");
    }
}

#[test]
fn a_sample_of_another_sensor_is_refused() {
    assert_eq!(changed(|s| s.sensor_id = 2), Some(Refusal::Sensor));
    assert_eq!(changed(|s| s.kind = 1), Some(Refusal::Sensor));
    assert_eq!(changed(|s| s.kind = 99), Some(Refusal::Sensor));
    // A good one of the other driver, whole.
    let other = sample_to_words(&sample(1, 1800, 6));
    assert_eq!(refusal(&other), Some(Refusal::Sensor));
}

#[test]
fn a_field_that_means_nothing_is_refused() {
    let refused = Some(Refusal::Shape);
    for n in [0, 1, 3, 8, 9, 255] {
        assert_eq!(changed(|s| s.nchannels = n), refused, "{n} channels");
    }
    assert_eq!(changed(|s| s.ch[1].unit = Unit::Pascal as u16), refused);
    assert_eq!(changed(|s| s.ch[0].exp = 1), refused);
    assert_eq!(changed(|s| s.ch[1].exp = -10), refused);
    assert_eq!(changed(|s| s.ch[1].reserved = 1), refused);
    assert_eq!(changed(|s| s.ch[2].raw = 1), refused, "an unused channel");
    assert_eq!(changed(|s| s.ch[7].reserved = 1), refused);
    assert_eq!(changed(|s| s.flags = 1 << 6), refused);
    assert_eq!(changed(|s| s.flags = 1 << 15), refused);
    assert_eq!(changed(|s| s.ts_source = 3), refused);
    assert_eq!(changed(|s| s.reserved0 = 1), refused);
    assert_eq!(changed(|s| s.reserved1 = 1), refused);
}

#[test]
fn a_timestamp_in_the_future_is_refused() {
    assert_eq!(changed(|s| s.timestamp = 2001), Some(Refusal::Future));
    assert_eq!(changed(|s| s.timestamp = i64::MAX), Some(Refusal::Future));
}

#[test]
fn a_sample_not_after_the_last_is_refused() {
    let refused = Some(Refusal::Order);
    assert_eq!(changed(|s| s.timestamp = 1000), refused, "the same time");
    assert_eq!(changed(|s| s.timestamp = 999), refused);
    assert_eq!(changed(|s| s.timestamp = i64::MIN), refused);
    assert_eq!(changed(|s| s.seq = 5), refused, "the same number");
    assert_eq!(changed(|s| s.seq = 4), refused);
    assert_eq!(changed(|s| s.epoch = 0), refused, "an earlier epoch");
    assert_eq!(changed(|s| (s.epoch, s.timestamp) = (2, 1000)), refused);
    // The last one again, whole.
    let again = sample_to_words(&sample(0, 1000, 5));
    assert_eq!(refusal(&again), refused);
}

/// The first sample has no last one to come after, but its age still counts.
#[test]
fn a_first_sample_from_long_ago_is_kept_and_not_shown() {
    let mut m = framer();
    push(&mut m, 0, &sample(0, i64::MIN, 0), 10).unwrap();
    assert_eq!(slot0(&mut m, P), Slot::Missing);
    push(&mut m, 0, &sample(0, P + 5, 1), P + 10).unwrap();
    assert!(matches!(slot0(&mut m, 2 * P), Slot::Fresh(_)));
}

#[test]
fn a_refusal_hides_a_good_sample_for_one_frame() {
    let mut m = framer();
    let good = sample(0, 1000, 0);
    let bad = sample(0, 5 * P, 1);
    // Either order in the period.
    push(&mut m, 0, &bad, 900).unwrap_err();
    push(&mut m, 0, &good, 1000).unwrap();
    push(&mut m, 0, &sample(0, 1100, 0), 1200).unwrap_err();
    let last = Refusal::Order;
    assert_eq!(slot0(&mut m, P), Slot::Refused { count: 2, last });
    let good = sample(0, P + 1, 1);
    push(&mut m, 0, &good, P + 2).unwrap();
    assert_eq!(slot0(&mut m, 2 * P), Slot::Fresh(good));
}

#[test]
fn refusals_are_counted_up_to_what_the_word_holds() {
    let mut m = framer();
    for _ in 0..70_000 {
        push(&mut m, 0, &sample(0, P, 0), 5).unwrap_err();
    }
    let last = Refusal::Future;
    assert_eq!(
        slot0(&mut m, P),
        Slot::Refused {
            count: u16::MAX,
            last
        }
    );
}

/// Whatever one driver sends, the other slots stay as they were.
#[test]
fn a_driver_reaches_no_slot_but_its_own() {
    let mut m = framer();
    let kept = [sample(0, 10, 0), sample(1, 20, 0), sample(2, 30, 0)];
    for (slot, s) in kept.iter().enumerate() {
        push(&mut m, slot, s, 50).unwrap();
    }
    for (slot, _) in kept.iter().enumerate() {
        push(&mut m, 1, &sample(slot, 60, 1), 70).ok();
    }
    let f = fetch(&mut m, P).unwrap();
    let last = Refusal::Sensor;
    assert_eq!(f.slots[0], Slot::Fresh(kept[0]));
    assert_eq!(f.slots[1], Slot::Refused { count: 2, last });
    assert_eq!(f.slots[2], Slot::Fresh(kept[2]));
}

#[test]
fn each_caller_has_its_one_request_and_no_other() {
    let mut m = framer();
    let good = sample_to_words(&sample(0, 10, 0));
    let mut serve = |caller, label, words: &[u64]| {
        let mut reply = [7; MESSAGE_WORDS];
        let r = m.serve(caller, label, words, at(20), &mut reply);
        assert_eq!((r.words, reply), (0, [7; MESSAGE_WORDS]));
        r.label
    };
    assert_eq!(serve(Caller::Driver(0), FRAMER_FETCH, &[]), FRAMER_UNKNOWN);
    assert_eq!(serve(Caller::Driver(0), 0, &good), FRAMER_UNKNOWN);
    assert_eq!(serve(Caller::Consumer, FRAMER_PUSH, &good), FRAMER_UNKNOWN);
    assert_eq!(serve(Caller::Consumer, FRAMER_FETCH, &[0]), FRAMER_UNKNOWN);
    assert_eq!(serve(Caller::Consumer, 3, &[]), FRAMER_UNKNOWN);
    assert_eq!(serve(Caller::Consumer, FRAMER_FETCH, &[]), FRAMER_NONE);
    // None of them counts as a refused push.
    assert_eq!(slot0(&mut m, P), Slot::Missing);
}

// The frame as words.

#[test]
fn a_frames_words_are_where_the_layout_says() {
    let f = Frame {
        time: at(7 * P),
        number: 7,
        slots: [
            Slot::Fresh(sample(0, 7 * P - 5, 3)),
            Slot::Refused {
                count: 0x1234,
                last: Refusal::Future,
            },
            Slot::Stale(sample(2, 5 * P, 3)),
        ],
    };
    let mut w = [9; MESSAGE_WORDS];
    assert_eq!(f.to_words(&mut w), 53);
    assert_eq!(w[0], 700_000_000);
    assert_eq!(w[1], 7 | 3 << 32);
    assert_eq!(w[2], 1);
    assert_eq!(w[3..19], sample_to_words(&sample(0, 7 * P - 5, 3)));
    assert_eq!(w[19], 0x1234_0403);
    assert_eq!(w[20..36], [0; 16]);
    assert_eq!(w[36], 2);
    assert_eq!(w[37..53], sample_to_words(&sample(2, 5 * P, 3)));
    assert_eq!(w[53..], [9; 11], "no word past the frame is touched");
    assert_eq!(Frame::from_words(&w[..53]), Some(f));
    assert_eq!(f.age(0), Some(Duration::from_nanos(5)));
    assert_eq!((f.age(1), f.age(3)), (None, None));
}

#[test]
fn words_that_no_frame_has_are_refused() {
    let f = Frame {
        time: at(7 * P),
        number: 7,
        slots: [
            Slot::Fresh(sample(0, 7 * P - 5, 3)),
            Slot::Missing,
            Slot::Stale(sample(2, 5 * P, 3)),
        ],
    };
    let mut good = [0; MESSAGE_WORDS];
    f.to_words(&mut good);
    let changed = |word: usize, value: u64| {
        let mut w = good;
        w[word] = value;
        Frame::<3>::from_words(&w[..53])
    };
    assert_eq!(changed(0, good[0]), Some(f));
    assert_eq!(changed(0, good[0] + 1), None, "not a frame time");
    assert_eq!(changed(1, 8 | 3 << 32), None, "another number");
    assert_eq!(changed(1, 7 | 2 << 32), None, "another number of slots");
    assert_eq!(changed(1, 7 | 3 << 32 | 1 << 40), None);
    assert_eq!(changed(2, 2), None, "stale, but it is fresh");
    assert_eq!(changed(2, 0), None, "missing, with a sample");
    assert_eq!(changed(2, 4), None, "no such state");
    assert_eq!(changed(2, 1 | 1 << 8), None, "fresh, with a refusal");
    assert_eq!(
        changed(3, 7 * P as u64 + 1),
        None,
        "a sample after the time"
    );
    assert_eq!(changed(19, 1), None, "fresh, without a sample");
    assert_eq!(changed(19, 3), None, "refused, for no reason");
    assert_eq!(changed(19, 3 | 6 << 8), None, "for no reason there is");
    assert_eq!(changed(19, 3 | 1 << 8 | 1 << 32), None);
    assert_eq!(changed(20, 1), None, "missing, with a word of a sample");
    assert_eq!(changed(36, 1), None, "fresh, but it is stale");
    for n in [0, 1, 2, 52, 54] {
        assert_eq!(Frame::<3>::from_words(&good[..n]), None, "{n} words");
    }
}

// The drivers' schedule.

#[test]
fn a_sample_starts_the_lead_before_the_next_frame_it_can_make() {
    let lead = LEAD.as_nanos() as i64;
    assert_eq!(next_start(at(0)), at(P - lead));
    assert_eq!(next_start(at(P - lead - 1)), at(P - lead));
    assert_eq!(next_start(at(P - lead)), at(2 * P - lead), "it has started");
    assert_eq!(next_start(at(P)), at(2 * P - lead));
    assert_eq!(next_start(at(P - lead + 3 * P + 1)), at(5 * P - lead));
    assert_eq!((P, lead), (100 * MS, 60 * MS));
}

/// The end of time is not reached, and does not panic.
#[test]
fn the_ends_of_the_clock_do_not_panic() {
    for t in [i64::MIN, -1, i64::MAX] {
        next_start(at(t));
        let mut m = Framer::new(EXPECTED, at(t));
        m.tick(at(i64::MAX));
        push(&mut m, 0, &sample(0, i64::MIN, 0), i64::MAX).unwrap();
        m.tick(at(i64::MAX));
    }
}

/// Every order of 6 steps out of: two drivers push a sample just taken, or one
/// taken 40 ms ago; driver 0 pushes something wrong; 35 ms or 135 ms pass. The
/// frames are compared with what a list of every push says, worked out from the
/// rule: the newest sample accepted before the frame's time.
#[test]
fn every_order_of_steps_gives_the_frames_the_rule_gives() {
    const STEPS: u32 = 6;
    const CHOICES: u32 = 7;
    let mut frames = 0;
    for order in 0..CHOICES.pow(STEPS) {
        let mut m = framer();
        let mut now = 0;
        // Every push: when, which slot, and the sample if it was accepted.
        let mut log: Vec<(i64, usize, Option<Sample>)> = Vec::new();
        let mut newest = [i64::MIN; 2];
        let mut before = 0;
        let mut rest = order;
        let mut check = |m: &mut Framer<3>, log: &[(i64, usize, Option<Sample>)], now: i64| {
            let time = now / P * P;
            assert_eq!(m.take_closed(), time > before, "order {order} at {now}");
            if time == before {
                return;
            }
            let f = *m.frame().unwrap();
            assert_eq!((f.time, f.number), (at(time), (time / P) as u32));
            for slot in 0..3 {
                let pushes = || log.iter().filter(|(t, s, _)| *s == slot && *t < time);
                let refused = pushes().any(|(t, _, s)| *t >= before && s.is_none());
                let sample = pushes()
                    .filter_map(|(_, _, s)| *s)
                    .max_by_key(|s| s.timestamp);
                let age = sample.map(|s| time - s.timestamp);
                match f.slots[slot] {
                    Slot::Refused { .. } => assert!(refused),
                    _ if refused => panic!("order {order}: a refusal not shown"),
                    Slot::Fresh(s) => {
                        assert_eq!(Some(s), sample);
                        assert!(age.unwrap() <= P);
                    }
                    Slot::Stale(s) => {
                        assert_eq!(Some(s), sample);
                        assert!(age.unwrap() > P && age.unwrap() <= 5 * P);
                    }
                    Slot::Missing => assert!(age.is_none_or(|a| a > 5 * P)),
                }
            }
            before = time;
            frames += 1;
        };
        for step in 0..STEPS {
            let choice = rest % CHOICES;
            rest /= CHOICES;
            // Time moves a little with each step, so no two are at once.
            now += MS;
            match choice {
                0..=3 => {
                    let (slot, old) = ((choice % 2) as usize, choice >= 2);
                    let taken = if old { now - 40 * MS } else { now };
                    let s = sample(slot, taken, step);
                    let accepted = push(&mut m, slot, &s, now).is_ok();
                    assert_eq!(accepted, taken > newest[slot], "order {order}");
                    if accepted {
                        newest[slot] = taken;
                    }
                    log.push((now, slot, accepted.then_some(s)));
                }
                4 => {
                    push(&mut m, 0, &sample(1, now, step), now).unwrap_err();
                    log.push((now, 0, None));
                }
                _ => {
                    now += if choice == 5 { 35 } else { 135 } * MS;
                    m.tick(at(now));
                }
            }
            check(&mut m, &log, now);
        }
        now += P;
        m.tick(at(now));
        check(&mut m, &log, now);
    }
    assert!(frames > 100_000, "{frames} frames");
}
