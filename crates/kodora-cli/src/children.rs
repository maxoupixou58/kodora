//! Processes started by `kd run` (nodes, window) end with it, even when
//! `kd run` itself is killed (Task Manager, `kill -9`): nodes left running
//! out of sight would keep driving the robot.
//!
//! - Windows: the processes are put in a job object that kills them when it
//!   is closed, and Windows closes it when `kd run` ends, however it ends.
//! - Linux: each process asks the kernel for SIGTERM when `kd run` ends
//!   (`PR_SET_PDEATHSIG`).
//! - Other systems: not yet (macOS is not supported).
//!
//! This is a safety net: when it cannot be set up, processes start anyway.

// Talking to the operating system needs `unsafe` calls; each one says why it
// is sound.
#![allow(unsafe_code)]

use std::io;
use std::process::{Child, Command};

/// Starts `command`; its process ends when this process ends.
pub fn spawn(command: &mut Command) -> io::Result<Child> {
    #[cfg(target_os = "linux")]
    linux::end_with_parent(command);
    let child = command.spawn()?;
    #[cfg(windows)]
    windows::add_to_job(&child);
    Ok(child)
}

#[cfg(target_os = "linux")]
mod linux {
    use std::io;
    use std::os::unix::process::CommandExt;
    use std::process::Command;

    pub fn end_with_parent(command: &mut Command) {
        let parent = std::process::id();
        // SAFETY: the closure runs in the new process, between fork and exec,
        // where only async-signal-safe functions may be called: prctl and
        // getppid are, and the closure allocates nothing.
        unsafe {
            command.pre_exec(move || {
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) == -1 {
                    return Err(io::Error::last_os_error());
                }
                // kd run may have ended before prctl took effect.
                if libc::getppid() as u32 != parent {
                    return Err(io::Error::from(io::ErrorKind::BrokenPipe));
                }
                Ok(())
            });
        }
    }
}

#[cfg(windows)]
mod windows {
    use std::ffi::c_void;
    use std::os::windows::io::AsRawHandle;
    use std::process::Child;
    use std::sync::OnceLock;

    use windows_sys::Win32::Foundation::{CloseHandle, HANDLE};
    use windows_sys::Win32::System::JobObjects::{
        AssignProcessToJobObject, CreateJobObjectW, JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE,
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION, JobObjectExtendedLimitInformation,
        SetInformationJobObject,
    };

    /// The job of the processes started by `kd run`. Its handle is never
    /// closed by hand: Windows closes it when `kd run` ends.
    struct Job(HANDLE);

    // SAFETY: a job handle is a plain kernel handle; Windows allows using it
    // from any thread.
    unsafe impl Send for Job {}
    unsafe impl Sync for Job {}

    /// Created on first use; `None` if Windows refused.
    fn job() -> Option<&'static Job> {
        static JOB: OnceLock<Option<Job>> = OnceLock::new();
        JOB.get_or_init(create_job).as_ref()
    }

    fn create_job() -> Option<Job> {
        // SAFETY: null pointers ask for default security and no name; the
        // handle is checked before use.
        let handle = unsafe { CreateJobObjectW(std::ptr::null(), std::ptr::null()) };
        if handle.is_null() {
            return None;
        }
        // SAFETY: an all-zero JOBOBJECT_EXTENDED_LIMIT_INFORMATION is valid
        // (no limits); only the kill-on-close flag is set.
        let mut info: JOBOBJECT_EXTENDED_LIMIT_INFORMATION = unsafe { std::mem::zeroed() };
        info.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        // SAFETY: `info` lives during the call, and its size is given.
        let done = unsafe {
            SetInformationJobObject(
                handle,
                JobObjectExtendedLimitInformation,
                std::ptr::from_ref(&info).cast::<c_void>(),
                size_of::<JOBOBJECT_EXTENDED_LIMIT_INFORMATION>() as u32,
            )
        };
        if done == 0 {
            // SAFETY: the handle is ours and used nowhere else.
            unsafe { CloseHandle(handle) };
            return None;
        }
        Some(Job(handle))
    }

    pub fn add_to_job(child: &Child) {
        if let Some(job) = job() {
            // SAFETY: both handles are valid while `child` and the job live.
            // If Windows refuses, the process simply runs outside the job.
            unsafe { AssignProcessToJobObject(job.0, child.as_raw_handle()) };
        }
    }
}
