// SPDX-License-Identifier: BSD-3-Clause
//! A client of the buffer manager, in a process of its own. It does what it is told, and a part of
//! what it can be told to do is hostile. The manager never gives it a handle that reaches a buffer,
//! except where a case is about what happens then.

mod probe;
mod race;
mod stall;

use fuchsia_runtime::{HandleInfo, HandleType, process_self, take_startup_handle, vmar_root_self};
use stall::Stall;
use std::sync::Arc;
use std::sync::atomic::Ordering::SeqCst;
use std::sync::atomic::{AtomicBool, AtomicU64};
use std::thread::JoinHandle;
use wire::{ARGS, Args, Op, word};
use zx::sys::{ZX_HANDLE_INVALID, zx_handle_t};
use zx::{
    Bti, BtiOptions, CachePolicy, Channel, MonotonicInstant, NullableHandle, Pager, PagerOptions,
    Pmt, Process, Rights, Signals, Status, Vmar, VmarFlags, VmarOp, Vmo,
};

unsafe extern "C" {
    fn dl_set_loader_service(service: zx_handle_t) -> zx_handle_t;
}

/// Words of somebody else's that `Op::StartUsing` read.
static FOREIGN_WORDS: AtomicU64 = AtomicU64::new(0);

/// Threads that go on until they are stopped, and give how often they succeeded and failed.
struct Background {
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<(u64, u64)>>,
}

impl Background {
    fn new() -> Self {
        Self { stop: Arc::new(AtomicBool::new(false)), threads: Vec::new() }
    }

    fn spawn(&mut self, mut step: impl FnMut() -> bool + Send + 'static) {
        let stop = self.stop.clone();
        self.threads.push(std::thread::spawn(move || {
            let (mut done, mut failed) = (0, 0);
            while !stop.load(SeqCst) {
                if step() { done += 1 } else { failed += 1 }
            }
            (done, failed)
        }));
    }

    fn stop(&mut self) -> (u64, u64) {
        self.stop.store(true, SeqCst);
        let sums = std::mem::take(&mut self.threads)
            .into_iter()
            .map(|thread| thread.join().unwrap_or((0, 0)))
            .fold((0, 0), |(done, failed), (d, f)| (done + d, failed + f));
        *self = Self::new();
        sums
    }
}

struct Client {
    /// A duplicate of the region that went to the manager.
    offered: Option<Vmar>,
    stall: Option<Stall>,
    background: Background,
    pinned: Option<Pmt>,
}

fn main() {
    // The one that started this process serves its libraries until this handle is closed.
    // SAFETY: the call swaps the loader's handle for none and gives the old one, which is ours now.
    drop(unsafe { NullableHandle::from_raw(dl_set_loader_service(ZX_HANDLE_INVALID)) });
    probe::start().expect("exceptions");
    let manager = take_startup_handle(HandleInfo::new(HandleType::User0, 0)).expect("a channel");
    serve(&Channel::from(manager));
}

fn serve(manager: &Channel) {
    let mut client =
        Client { offered: None, stall: None, background: Background::new(), pinned: None };
    let mut message = zx::MessageBuf::new();
    loop {
        let signals = Signals::CHANNEL_READABLE | Signals::CHANNEL_PEER_CLOSED;
        let _ = manager.wait_one(signals, MonotonicInstant::INFINITE);
        if manager.read(&mut message).is_err() {
            return;
        }
        // The first 8 bytes are the transaction id.
        let (id, body) = message.bytes().split_at(8);
        let id: [u8; 8] = id.try_into().expect("8 bytes");
        let (op, args) = wire::decode(body).expect("a command");
        let handles = (0..message.n_handles()).filter_map(|i| message.take_handle(i)).collect();
        let (answer, mut handles) = client.obey(op, args, handles);
        let mut bytes = id.to_vec();
        bytes.extend(wire::encode(op, &answer));
        if manager.write(&bytes, &mut handles).is_err() {
            return;
        }
    }
}

fn raw(result: Result<(), Status>) -> u64 {
    i64::from(Status::result_into_raw(result)) as u64
}

fn answer<const N: usize>(values: [u64; N]) -> (Args, Vec<NullableHandle>) {
    let mut args = [0; ARGS];
    args[..N].copy_from_slice(&values);
    (args, Vec::new())
}

fn fill(address: usize, len: usize, seed: u64) -> (u64, bool) {
    for index in 0..len / 8 {
        if !probe::store(address + 8 * index, word(seed, index as u64)) {
            return (index as u64, true);
        }
    }
    (len as u64 / 8, false)
}

/// Words that differ from the pattern, the first of them and its value, and whether a load faulted.
fn check(address: usize, len: usize, seed: u64) -> [u64; 4] {
    let (mut bad, mut first, mut value) = (0, 0, 0);
    for index in 0..len / 8 {
        let Some(found) = probe::load(address + 8 * index) else {
            return [bad, first, value, 1];
        };
        if found != word(seed, index as u64) {
            if bad == 0 {
                (first, value) = (8 * index as u64, found);
            }
            bad += 1;
        }
    }
    [bad, first, value, 0]
}

impl Client {
    fn obey(
        &mut self,
        op: Op,
        args: Args,
        mut handles: Vec<NullableHandle>,
    ) -> (Args, Vec<NullableHandle>) {
        let (address, len) = (args[0] as usize, args[1] as usize);
        let root = vmar_root_self();
        match op {
            Op::Offer => {
                let flags = VmarFlags::CAN_MAP_READ
                    | VmarFlags::CAN_MAP_WRITE
                    | VmarFlags::CAN_MAP_SPECIFIC;
                let (region, _) = root.allocate(0, address, flags).expect("address space");
                self.offered = region.duplicate_handle(Rights::SAME_RIGHTS).ok();
                ([0; ARGS], vec![region.into()])
            }
            Op::Fill => {
                let (words, faulted) = fill(address, len, args[2]);
                answer([words, faulted.into()])
            }
            Op::Check => answer(check(address, len, args[2])),
            Op::FillAndCheck => {
                let (_, faulted) = fill(address, len, args[2]);
                if faulted {
                    return answer([0, 0, 0, 1]);
                }
                for _ in 1..args[3] {
                    let result = check(address, len, args[2]);
                    if result[0] != 0 || result[3] != 0 {
                        return answer(result);
                    }
                }
                answer(check(address, len, args[2]))
            }
            Op::Load => {
                let value = probe::load(address);
                answer([value.unwrap_or(0), value.is_none().into()])
            }
            Op::Store => answer([(!probe::store(address, args[1])).into()]),
            Op::Touch => {
                let start = zx::MonotonicTicks::get();
                for at in (address..address + len).step_by(zx::system_get_page_size() as usize) {
                    probe::store(at, 1);
                }
                answer([(zx::MonotonicTicks::get() - start).into_raw() as u64])
            }
            Op::Stall => {
                let process = handles.pop().map_or_else(
                    || process_self().duplicate_handle(Rights::SAME_RIGHTS).expect("own process"),
                    Process::from,
                );
                let seed = (args[3] == 1).then_some(args[2]);
                match Stall::start(process, address, len, seed) {
                    Ok(stall) => {
                        self.stall = Some(stall);
                        answer([raw(Ok(())), 1])
                    }
                    Err(status) => answer([raw(Err(status)), 0]),
                }
            }
            Op::Release => {
                let ended = self.stall.take().ok_or(Status::BAD_STATE).and_then(Stall::release);
                let Ok(ended) = ended else { return answer([raw(ended.map(|_| ()))]) };
                let (mut own, mut foreign, mut zero, mut other) = (0, 0, 0, 0);
                for (index, found) in ended.words.iter().enumerate() {
                    match *found {
                        0 => zero += 1,
                        found if found == word(args[0], index as u64) => own += 1,
                        found if found == word(args[1], index as u64) => foreign += 1,
                        _ => other += 1,
                    }
                }
                answer([raw(ended.status), ended.bytes as u64, own, foreign, zero, other])
            }
            Op::StartZeroing => {
                for _ in 0..args[2] {
                    self.background.spawn(move || {
                        vmar_root_self().op_range(VmarOp::ZERO, address, len).is_ok()
                    });
                }
                answer([])
            }
            Op::StartUsing => {
                let (own, foreign) = (args[2], args[3]);
                self.background.spawn(move || {
                    let (_, faulted) = fill(address, len, own);
                    for index in 0..len / 8 {
                        let Some(found) = probe::load(address + 8 * index) else { return false };
                        if found == word(foreign, index as u64) {
                            FOREIGN_WORDS.fetch_add(1, SeqCst);
                        }
                    }
                    !faulted
                });
                answer([])
            }
            Op::Stop => {
                let (done, failed) = self.background.stop();
                answer([done, failed, probe::faults(), FOREIGN_WORDS.swap(0, SeqCst)])
            }
            Op::StartRace => {
                let shared = handles.pop().map(Vmo::from).ok_or(Status::INVALID_ARGS);
                let len = args[0] as usize;
                answer([raw(shared.and_then(|vmo| race::start(&mut self.background, &vmo, len)))])
            }
            Op::MakeWritable => {
                let flags = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
                self.through(args[2], handles.pop(), |region| {
                    // SAFETY: nothing in this process refers to the grant.
                    unsafe { region.protect(address, len, flags) }
                })
            }
            Op::Place => {
                let what = args[2];
                self.through(args[3], handles.pop(), |region| {
                    let offset = address - region.info()?.base;
                    let access = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
                    let own = Vmo::create(len as u64)?;
                    match what {
                        0 => region.map(offset, &own, 0, len, access | VmarFlags::SPECIFIC),
                        1 => {
                            let flags = zx::VmarFlagsExtended::from_bits_truncate(
                                (access | VmarFlags::SPECIFIC).bits(),
                            ) | zx::VmarFlagsExtended::SPECIFIC_OVERWRITE;
                            // SAFETY: nothing in this process refers to the grant.
                            unsafe { region.map_unsafe(offset, &own, 0, len, flags) }
                        }
                        _ => {
                            let flags = VmarFlags::SPECIFIC | VmarFlags::CAN_MAP_READ;
                            let (placed, address) = region.allocate(offset, len, flags)?;
                            // A region stays when its handle is closed.
                            drop(placed);
                            Ok(address)
                        }
                    }
                    .map(|_| ())
                })
            }
            Op::Unmap => self.through(args[2], handles.pop(), |region| {
                // SAFETY: nothing in this process refers to the grant.
                unsafe { region.unmap(address, len) }
            }),
            Op::Pin => {
                let (Some(bti), Some(window)) = (handles.pop(), handles.pop()) else {
                    return answer([raw(Err(Status::INVALID_ARGS))]);
                };
                let page = u64::from(zx::system_get_page_size());
                let mut address = [0];
                let access = BtiOptions::PERM_READ | BtiOptions::PERM_WRITE;
                let pinned = Bti::from(bti).pin(access, &Vmo::from(window), 0, page, &mut address);
                let status = raw(pinned.as_ref().map(|_| ()).map_err(|status| *status));
                self.pinned = pinned.ok();
                answer([status])
            }
            Op::Unpin => {
                let pinned = self.pinned.take().ok_or(Status::BAD_STATE);
                // SAFETY: no device was told the address.
                answer([raw(pinned.and_then(|pinned| unsafe { pinned.unpin() }))])
            }
            Op::MakeUncached => {
                let window = handles.pop().map(Vmo::from).ok_or(Status::INVALID_ARGS);
                answer([raw(window.and_then(|vmo| vmo.set_cache_policy(CachePolicy::UnCached)))])
            }
            Op::OwnProcess => {
                let own =
                    process_self().duplicate_handle(Rights::SAME_RIGHTS).expect("own process");
                ([0; ARGS], vec![own.into()])
            }
            Op::TryPager => {
                let pager = Pager::create(PagerOptions::empty());
                answer([raw(pager.map(|_| ()))])
            }
        }
    }

    /// Tries something on one of the regions that the client can name.
    fn through(
        &self,
        which: u64,
        came: Option<NullableHandle>,
        attempt: impl FnOnce(&Vmar) -> Result<(), Status>,
    ) -> (Args, Vec<NullableHandle>) {
        let came = came.map(Vmar::from);
        let root = vmar_root_self();
        let region = match which {
            0 => Some(&*root),
            1 => self.offered.as_ref(),
            _ => came.as_ref(),
        };
        answer([raw(region.map_or(Err(Status::BAD_HANDLE), attempt))])
    }
}
