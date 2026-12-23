// SPDX-License-Identifier: BSD-3-Clause
//! One line per check, for a script to count: `ZBUF|case|construction|role|verdict|what|detail`.

use std::fmt::Display;
use std::sync::Mutex;

/// The case and construction that run, for a line about a panic.
pub static CURRENT: Mutex<(&str, &str)> = Mutex::new(("start", ""));

/// What a check is there for.
#[derive(Clone, Copy, Debug)]
enum Role {
    /// The manager must hold.
    Expect,
    /// A manager without the rule in question must fail, or the check of the rule proves nothing.
    Control,
}

#[derive(Default)]
pub struct Report {
    case: &'static str,
    construction: &'static str,
    passed: u32,
    failed: u32,
    shown: u32,
    not_shown: u32,
    differs: u32,
}

impl Report {
    pub fn start(&mut self, case: &'static str, construction: &'static str) {
        (self.case, self.construction) = (case, construction);
        if let Ok(mut current) = CURRENT.lock() {
            *current = (case, construction);
        }
    }

    fn line(&self, role: Role, verdict: &str, what: &str, detail: impl Display) {
        let Self { case, construction, .. } = self;
        let role = match role {
            Role::Expect => "expect",
            Role::Control => "control",
        };
        crate::say(format_args!("ZBUF|{case}|{construction}|{role}|{verdict}|{what}|{detail}"));
    }

    pub fn expect(&mut self, what: &str, holds: bool, detail: impl Display) {
        if holds {
            self.passed += 1
        } else {
            self.failed += 1
        }
        self.line(Role::Expect, if holds { "PASS" } else { "FAIL" }, what, detail);
    }

    pub fn control(&mut self, what: &str, shown: bool, detail: impl Display) {
        if shown {
            self.shown += 1
        } else {
            self.not_shown += 1
        }
        self.line(Role::Control, if shown { "SHOWN" } else { "NOT-SHOWN" }, what, detail);
    }

    /// The kernel does not do what the design says, and the guarantee does not rest on it.
    pub fn differs(&mut self, what: &str, detail: impl Display) {
        self.differs += 1;
        self.line(Role::Expect, "DIFFERS", what, detail);
    }

    /// Prints the totals. True if nothing failed and every control showed its fault.
    pub fn finish(&self) -> bool {
        let Self { passed, failed, shown, not_shown, differs, .. } = self;
        let good = *failed == 0 && *not_shown == 0 && *passed > 0 && *shown > 0;
        let verdict = if good { "PASS" } else { "FAIL" };
        crate::say(format_args!(
            "ZBUF-SUMMARY|{verdict}|passed={passed}|failed={failed}|shown={shown}|\
             not-shown={not_shown}|differs={differs}"
        ));
        good
    }
}
