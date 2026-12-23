// SPDX-License-Identifier: BSD-3-Clause
//! Attacks on the buffer manager, from client processes, on a running kernel.
//!
//! The kernel's first user process starts this one with the root job, so that the clients are plain
//! processes in jobs of their own, and nothing else runs. With the argument `timing` it times the
//! steps instead.

mod cases;
mod clients;
#[cfg(target_arch = "x86_64")]
mod dma;
mod failed_map;
mod report;
mod rig;
mod timing;

use std::fmt::{Arguments, Write as _};
use zx::sys::ZX_HANDLE_INVALID;
use zx_libc::sanitizer::Log;

unsafe extern "C" {
    fn dl_set_loader_service(service: zx::sys::zx_handle_t) -> zx::sys::zx_handle_t;
}

/// Writes a line to the kernel's log.
fn say(line: Arguments<'_>) {
    let _ = writeln!(Log::new(), "{line}");
}

fn main() {
    std::panic::set_hook(Box::new(|info| {
        let (case, construction) = report::CURRENT.try_lock().map_or(("?", "?"), |now| *now);
        let info = info.to_string().replace('\n', " ");
        say(format_args!("ZBUF-PANIC|{case}|{construction}|{info}"));
        std::process::abort();
    }));
    // The one that started this process serves its libraries until this handle is closed.
    // SAFETY: the call swaps the loader's handle for none and gives the old one, which is ours now.
    drop(unsafe { zx::NullableHandle::from_raw(dl_set_loader_service(ZX_HANDLE_INVALID)) });

    let cpus = zx::system_get_num_cpus();
    say(format_args!("ZBUF-START|cpus={cpus}|page={}", rig::page()));
    assert!(cpus >= 2, "the races need at least 2 CPUs");
    let env = clients::Env::take().expect("the startup handles");
    if std::env::args().any(|arg| arg == "timing") {
        timing::run(&env, cpus as usize).expect("every step works");
        return;
    }
    let mut report = report::Report::default();
    let outcome = cases::run(&env, &mut report);
    let good = report.finish();
    if let Err(error) = outcome {
        panic!("a case could not run: {error:?}");
    }
    std::process::exit(if good { 0 } else { 1 });
}
