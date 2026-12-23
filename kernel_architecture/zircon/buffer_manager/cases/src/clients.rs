// SPDX-License-Identifier: BSD-3-Clause
//! Starts client processes and talks to them.

use fuchsia_runtime::{HandleInfo, HandleType, job_default, take_startup_handle};
use process_builder::StartupHandle;
use program::{SystemHandles, SystemLog, launch_program};
use wire::{ARGS, Args, Op};
use zx::sys::{ZX_RSRC_SYSTEM_IOMMU_BASE, ZX_RSRC_SYSTEM_VMEX_BASE};
use zx::{
    Bti, Channel, DebugLog, Iommu, IommuDescStub, Job, MonotonicDuration, MonotonicInstant,
    NullableHandle, Process, Resource, ResourceKind, Rights, Signals, Status, Task as _, Vmar, Vmo,
};
use zx_libc::sanitizer::Log;

const CLIENT: &str = "zbi-test/bin/zircon_buffers_client";
const PATIENCE: MonotonicDuration = MonotonicDuration::from_seconds(60);

/// What this process was given to work with. None of it goes to a client, but for the log.
pub struct Env {
    job: Job,
    bootfs: Vmo,
    vdso: Vmo,
    vmex: Resource,
    log: DebugLog,
    iommu: Iommu,
    /// For the check with a device that does DMA.
    #[cfg(target_arch = "x86_64")]
    pub mmio: Resource,
    #[cfg(target_arch = "x86_64")]
    pub ioports: Resource,
}

impl Env {
    pub fn take() -> Result<Self, Status> {
        let take = |kind, arg| {
            take_startup_handle(HandleInfo::new(kind, arg)).ok_or_else(|| {
                crate::say(format_args!("no startup handle {kind:?} {arg}"));
                Status::NOT_FOUND
            })
        };
        let system = Resource::from(take(HandleType::SystemResource, 0)?);
        let part =
            |base, name: &[u8]| system.create_child(ResourceKind::SYSTEM, None, base, 1, name);
        let iommu = part(ZX_RSRC_SYSTEM_IOMMU_BASE, b"iommu")?;
        Ok(Self {
            job: job_default().duplicate_handle(Rights::SAME_RIGHTS)?,
            bootfs: take(HandleType::BootfsVmo, 0)?.into(),
            vdso: take(HandleType::VdsoVmo, 0)?.into(),
            vmex: part(ZX_RSRC_SYSTEM_VMEX_BASE, b"vmex")?,
            // The flag says that the log serves as standard output.
            log: take(HandleType::FileDescriptor, 0x8000)?.into(),
            iommu: Iommu::create_stub(&iommu, IommuDescStub::default())?,
            #[cfg(target_arch = "x86_64")]
            mmio: take(HandleType::MmioResource, 0)?.into(),
            #[cfg(target_arch = "x86_64")]
            ioports: take(HandleType::IoportResource, 0)?.into(),
        })
    }

    pub fn bti(&self) -> Result<Bti, Status> {
        Bti::create(&self.iommu, 0)
    }
}

pub struct Client {
    pub name: &'static str,
    pub job: Job,
    pub process: Process,
    channel: Channel,
}

pub struct Answer {
    pub args: Args,
    pub handles: Vec<NullableHandle>,
}

impl Client {
    /// Starts a client in a job of its own. `limit` can set the job's policy first.
    pub fn start(
        env: &Env,
        name: &'static str,
        limit: impl FnOnce(&Job) -> Result<(), Status>,
    ) -> Result<Self, Status> {
        let job = env.job.create_child_job()?;
        limit(&job)?;
        let (channel, theirs) = Channel::create();
        let handles = SystemHandles {
            root_job: job.duplicate_handle(Rights::SAME_RIGHTS)?,
            vmex_resource: env.vmex.duplicate_handle(Rights::SAME_RIGHTS)?,
            power_resource: None,
            vdso_vmo: env.vdso.duplicate_handle(Rights::SAME_RIGHTS)?,
            zbi_vmo: Vmo::create(0)?,
            log: SystemLog::DebugLog(env.log.duplicate_handle(Rights::SAME_RIGHTS)?),
            startup_handles: vec![StartupHandle {
                handle: theirs.into(),
                info: HandleInfo::new(HandleType::User0, 0),
            }],
        };
        let bootfs = env.bootfs.duplicate_handle(Rights::SAME_RIGHTS)?;
        let process = fuchsia_async::LocalExecutor::default()
            .run_singlethreaded(launch_program(
                name,
                CLIENT,
                [name],
                bootfs,
                handles,
                None,
                &mut Log::new(),
            ))
            .map_err(|error| {
                crate::say(format_args!("cannot start {name}: {error:?}"));
                Status::INTERNAL
            })?;
        Ok(Self { name, job, process, channel })
    }

    /// Has the client do something, and waits for its answer.
    pub fn ask_with(
        &self,
        op: Op,
        args: &[u64],
        mut handles: Vec<NullableHandle>,
    ) -> Result<Answer, Status> {
        let mut all = [0; ARGS];
        all[..args.len()].copy_from_slice(args);
        let mut bytes = vec![0; 8];
        bytes.extend(wire::encode(op, &all));
        let mut answer = zx::MessageBuf::new();
        let deadline = MonotonicInstant::after(PATIENCE);
        self.channel.call(deadline, &bytes, &mut handles, &mut answer)?;
        let (_, args) = wire::decode(&answer.bytes()[8..]).ok_or(Status::INTERNAL)?;
        let handles = (0..answer.n_handles()).filter_map(|i| answer.take_handle(i)).collect();
        Ok(Answer { args, handles })
    }

    /// The same without handles. A client that does not answer ends the test.
    pub fn ask(&self, op: Op, args: &[u64]) -> Args {
        match self.ask_with(op, args, Vec::new()) {
            Ok(answer) => answer.args,
            Err(status) => panic!("{} did not answer {op:?}: {status}", self.name),
        }
    }

    /// Asks with handles, for operations that answer with a status.
    pub fn attempt(
        &self,
        op: Op,
        args: &[u64],
        handles: Vec<NullableHandle>,
    ) -> Result<(), Status> {
        let answer = self.ask_with(op, args, handles)?;
        Status::ok(answer.args[0] as i64 as i32)
    }

    /// Has the client offer a free region of its address space.
    pub fn offer(&self, len: usize) -> Result<Vmar, Status> {
        let mut answer = self.ask_with(Op::Offer, &[len as u64], Vec::new())?;
        answer.handles.pop().map(Vmar::from).ok_or(Status::BAD_HANDLE)
    }

    pub fn has_ended(&self, deadline: MonotonicInstant) -> bool {
        self.process.wait_one(Signals::PROCESS_TERMINATED, deadline).to_result().is_ok()
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        let _ = self.job.kill();
    }
}
