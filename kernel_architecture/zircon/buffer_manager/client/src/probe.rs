// SPDX-License-Identifier: BSD-3-Clause
//! Loads and stores that survive a page fault, so that a client can report one and go on.
//!
//! The accesses are two functions of a few instructions each. A thread of the client's own takes the
//! process's exceptions. If one comes from the first instruction of either function, it resumes the
//! faulting thread at `probe_fault`, which returns 1 in the second word. All other exceptions are
//! left alone and end the process.

use std::sync::atomic::AtomicU64;
use std::sync::atomic::Ordering::SeqCst;
use zx::{Exception, ExceptionType, MonotonicInstant, Signals, Task as _};

#[repr(C)]
struct Outcome {
    value: u64,
    faulted: u64,
}

unsafe extern "C" {
    fn probe_load(address: usize) -> Outcome;
    fn probe_store(address: usize, value: u64) -> Outcome;
    fn probe_fault();
}

#[cfg(target_arch = "x86_64")]
core::arch::global_asm!(
    ".pushsection .text.probe,\"ax\",@progbits",
    ".globl probe_load",
    "probe_load: mov rax, [rdi]",
    "xor edx, edx",
    "ret",
    ".globl probe_store",
    "probe_store: mov [rdi], rsi",
    "xor edx, edx",
    "ret",
    ".globl probe_fault",
    "probe_fault: mov edx, 1",
    "ret",
    ".popsection",
);

#[cfg(target_arch = "aarch64")]
core::arch::global_asm!(
    ".pushsection .text.probe,\"ax\",@progbits",
    ".globl probe_load",
    "probe_load: ldr x0, [x0]",
    "mov x1, #0",
    "ret",
    ".globl probe_store",
    "probe_store: str x1, [x0]",
    "mov x1, #0",
    "ret",
    ".globl probe_fault",
    "probe_fault: mov x1, #1",
    "ret",
    ".popsection",
);

/// Faults taken so far.
static FAULTS: AtomicU64 = AtomicU64::new(0);

/// Reads a word, or gives `None` if that faults.
pub fn load(address: usize) -> Option<u64> {
    // SAFETY: if the address is not mapped, `serve` ends the call.
    let outcome = unsafe { probe_load(address) };
    (outcome.faulted == 0).then_some(outcome.value)
}

/// Writes a word. Gives whether that worked, and not whether anybody will see it.
pub fn store(address: usize, value: u64) -> bool {
    // SAFETY: as in `load`. The addresses are in the client's grant region, which nothing else here
    // uses.
    let outcome = unsafe { probe_store(address, value) };
    outcome.faulted == 0
}

pub fn faults() -> u64 {
    FAULTS.load(SeqCst)
}

/// Starts to take the process's exceptions.
pub fn start() -> Result<(), zx::Status> {
    let channel = fuchsia_runtime::process_self().create_exception_channel()?;
    std::thread::spawn(move || {
        let mut message = zx::MessageBuf::new();
        loop {
            let signals = Signals::CHANNEL_READABLE | Signals::CHANNEL_PEER_CLOSED;
            let _ = channel.wait_one(signals, MonotonicInstant::INFINITE);
            if channel.read(&mut message).is_err() {
                return;
            }
            if let Some(handle) = message.take_handle(0) {
                // If this fails, the handle closes and the exception ends the process.
                let _ = resume(&Exception::from(handle));
            }
        }
    });
    Ok(())
}

fn resume(exception: &Exception) -> Result<(), zx::Status> {
    let thread = exception.get_thread()?;
    if !matches!(thread.exception_report()?.ty, ExceptionType::FatalPageFault { .. }) {
        return Ok(());
    }
    let mut registers = thread.read_state_general_regs()?;
    #[cfg(target_arch = "x86_64")]
    let pc = &mut registers.rip;
    #[cfg(target_arch = "aarch64")]
    let pc = &mut registers.pc;
    let probes = [probe_load as *const () as u64, probe_store as *const () as u64];
    if !probes.contains(pc) {
        return Ok(());
    }
    *pc = probe_fault as *const () as u64;
    thread.write_state_general_regs(registers)?;
    FAULTS.fetch_add(1, SeqCst);
    exception.set_exception_state(&zx::sys::ZX_EXCEPTION_STATE_HANDLED)
}
