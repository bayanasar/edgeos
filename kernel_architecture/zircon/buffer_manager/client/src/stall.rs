// SPDX-License-Identifier: BSD-3-Clause
//! A system call on a client's own memory that is stopped half-way for as long as the client likes.
//!
//! `zx_process_read_memory` looks up the VMO behind an address and copies from it to a buffer that
//! the caller chose. If that buffer is a page which the caller's own pager withholds, the call sleeps
//! with no lock held, and goes on with the VMO when the page comes. `zx_process_write_memory` does
//! the same the other way round.

use fuchsia_runtime::vmar_root_self;
use std::thread::JoinHandle;
use wire::word;
use zx::sys::{zx_process_read_memory, zx_process_write_memory};
use zx::{
    MonotonicDuration, MonotonicInstant, PacketContents, Pager, PagerOptions, Port, Rights, Status,
    ThreadBlockType, ThreadState, VmarFlags, Vmo, VmoOptions,
};

pub struct Stall {
    pager: Pager,
    vmo: Vmo,
    address: usize,
    len: usize,
    /// What the withheld page of a write will hold.
    seed: Option<u64>,
    thread: JoinHandle<(Result<(), Status>, usize)>,
}

/// What a stalled call did in the end.
pub struct Ended {
    pub status: Result<(), Status>,
    pub bytes: usize,
    /// The caller's buffer.
    pub words: Vec<u64>,
}

impl Stall {
    /// Starts the call on `len` bytes at `target` in `process`. With a seed it is a write of that
    /// pattern. Gives it when the thread is blocked on the pager, inside the call, or the call's error
    /// if it ended without asking for the page.
    pub fn start(
        process: zx::Process,
        target: usize,
        len: usize,
        seed: Option<u64>,
    ) -> Result<Self, Status> {
        let pager = Pager::create(PagerOptions::empty())?;
        let port = Port::create();
        let vmo = pager.create_vmo(VmoOptions::empty(), &port, 0, len as u64)?;
        let flags = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
        let address = vmar_root_self().map(0, &vmo, 0, len, flags)?;

        let (sender, receiver) = std::sync::mpsc::channel();
        let thread = std::thread::spawn(move || {
            let own = fuchsia_runtime::with_thread_self(|thread| {
                thread.duplicate_handle(Rights::SAME_RIGHTS)
            });
            let _ = sender.send(own);
            let mut actual = 0;
            let process = process.raw_handle();
            // SAFETY: the buffer is a mapping of `len` bytes that nothing else uses until this
            // thread has ended.
            let status = unsafe {
                if seed.is_some() {
                    let buffer = address as *const u8;
                    zx_process_write_memory(process, target, buffer, len, &mut actual)
                } else {
                    zx_process_read_memory(process, target, address as *mut u8, len, &mut actual)
                }
            };
            (Status::ok(status), actual)
        });

        let started = Self { pager, vmo, address, len, seed, thread };
        let own = receiver.recv().map_err(|_| Status::INTERNAL)??;
        let deadline = MonotonicInstant::after(MonotonicDuration::from_seconds(5));
        // The kernel asks for the page.
        let packet = loop {
            match port.wait(MonotonicInstant::after(MonotonicDuration::from_millis(1))) {
                Ok(packet) => break packet,
                Err(_) if started.thread.is_finished() => {
                    let (status, _) = started.thread.join().map_err(|_| Status::INTERNAL)?;
                    return Err(status.err().unwrap_or(Status::BAD_STATE));
                }
                Err(status) if MonotonicInstant::get() > deadline => return Err(status),
                Err(_) => {}
            }
        };
        let PacketContents::Pager(request) = packet.contents() else {
            return Err(Status::INTERNAL);
        };
        if request.range().start != 0 {
            return Err(Status::OUT_OF_RANGE);
        }
        // And the thread sleeps for it.
        while own.info()?.state != ThreadState::Blocked(ThreadBlockType::Pager) {
            if MonotonicInstant::get() > deadline {
                return Err(Status::TIMED_OUT);
            }
            MonotonicDuration::from_micros(100).sleep();
        }
        Ok(started)
    }

    /// Supplies the page and waits for the call to end.
    pub fn release(self) -> Result<Ended, Status> {
        let page = Vmo::create(self.len as u64)?;
        let bytes: Vec<u8> = (0..self.len as u64 / 8)
            .flat_map(|index| self.seed.map_or(0, |seed| word(seed, index)).to_le_bytes())
            .collect();
        page.write(&bytes, 0)?;
        self.pager.supply_pages(&self.vmo, 0..self.len as u64, &page, 0)?;
        let (status, bytes) = self.thread.join().map_err(|_| Status::INTERNAL)?;
        let words = (0..self.len / 8)
            .map(|index| crate::probe::load(self.address + 8 * index).unwrap_or(u64::MAX))
            .collect();
        // SAFETY: the thread that used the mapping has ended, and `words` is a copy.
        unsafe { vmar_root_self().unmap(self.address, self.len)? };
        Ok(Ended { status, bytes, words })
    }
}
