//! Bind a single confirmation to the observed device state. A ticket never owns
//! an open file, a Params lock, or a snapshot of user data between requests.
use crate::settings::defaults;
use carrot_platform::{
    Params, WriteError,
    dashcam::cleanup,
    power::{self, Kind},
};
use carrot_protocol::{
    ErrorCode::{self, Conflict, Unavailable},
    power::{PowerAction as Action, PowerConfirmation, PowerPreview, PowerReceipt},
};
use std::{
    path::PathBuf,
    sync::Mutex,
    time::{Duration, Instant},
};

pub struct Power {
    data: PathBuf,
    videos: PathBuf,
    logs: PathBuf,
    pending: Mutex<Option<Pending>>,
}

struct Pending {
    ticket: String,
    action: Action,
    created: Instant,
    targets: Targets,
}

#[derive(PartialEq, Eq)]
struct Targets {
    revision: String,
    count: u32,
    skipped: u32,
}

enum Plan<'a> {
    Cleanup(cleanup::Plan),
    Defaults(defaults::Plan),
    Device(power::Plan<'a>),
}

fn power_error(error: WriteError) -> ErrorCode {
    match error {
        WriteError::Conflict | WriteError::Forbidden => Conflict,
        WriteError::Unavailable => Unavailable,
    }
}

impl Plan<'_> {
    fn targets(&self) -> Targets {
        match self {
            Self::Cleanup(p) => Targets {
                revision: p.revision(),
                count: p.count(),
                skipped: p.skipped(),
            },
            Self::Defaults(p) => Targets {
                revision: p.revision(),
                count: p.count(),
                skipped: p.skipped(),
            },
            Self::Device(p) => Targets {
                revision: p.revision(),
                count: p.count(),
                skipped: 0,
            },
        }
    }
}

impl Power {
    /// The host supplies the launcher directory and the two separate media roots.
    /// None can be set by the web client.
    pub fn new(data: PathBuf, videos: PathBuf, logs: PathBuf) -> Self {
        Self {
            data,
            videos,
            logs,
            pending: Mutex::default(),
        }
    }

    /// Automatic install already holds the checkout and policy locks.
    pub(crate) fn request_automatic(&self, params: &Params) -> Result<(), ErrorCode> {
        let _slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let plan = power::preview(params, &self.data, Kind::IdleReboot).map_err(power_error)?;
        plan.apply()
            .map(|_| ())
            .map_err(|failure| power_error(failure.error))
    }

    fn plan<'a>(&self, action: Action, params: &'a Params) -> Result<Plan<'a>, ErrorCode> {
        let kind = match action {
            Action::ResetSettings => return defaults::preview(params).map(Plan::Defaults),
            Action::DeleteVideos | Action::DeleteLogs => {
                let (root, media) = if action == Action::DeleteVideos {
                    (&self.videos, cleanup::Kind::Videos)
                } else {
                    (&self.logs, cleanup::Kind::Logs)
                };
                return cleanup::preview(root, media)
                    .map(Plan::Cleanup)
                    .map_err(|_| Unavailable);
            }
            Action::Reboot => Kind::Reboot,
            Action::Shutdown => Kind::Shutdown,
            Action::RebuildAll => Kind::Rebuild,
            Action::ResetCalibration => Kind::Calibration,
            Action::ResetCameraCalibration => Kind::CameraCalibration,
            Action::Uninstall => Kind::Uninstall,
        };
        // The user may restart the device at any time, also when this state cannot be read.
        if kind != Kind::Reboot {
            match params.setting_int("IsEngaged") {
                Ok(0) => (),
                Ok(1) => return Err(Conflict),
                _ => return Err(Unavailable),
            }
        }
        power::preview(params, &self.data, kind)
            .map(Plan::Device)
            .map_err(power_error)
    }

    pub(crate) fn preview(
        &self,
        action: Action,
        params: &Params,
    ) -> Result<PowerPreview, ErrorCode> {
        let mut slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let targets = self.plan(action, params)?.targets();
        let ticket = crate::confirmation_ticket()?;
        let preview = PowerPreview {
            action,
            ticket: ticket.clone(),
            count: targets.count,
            skipped: targets.skipped,
        };
        *slot = Some(Pending {
            ticket,
            action,
            created: Instant::now(),
            targets,
        });
        Ok(preview)
    }

    pub(crate) fn apply(
        &self,
        input: PowerConfirmation,
        params: &Params,
        reset: impl FnOnce(defaults::Plan) -> Result<u32, ErrorCode>,
    ) -> Result<PowerReceipt, ErrorCode> {
        let mut slot = self.pending.try_lock().map_err(|_| Conflict)?;
        let action = input.action;
        let pending = slot
            .take_if(|p| p.ticket == input.ticket && p.action == action)
            .ok_or(Conflict)?;
        let targets = pending.targets;
        if targets.count == 0 || pending.created.elapsed() >= Duration::from_secs(300) {
            return Err(Conflict);
        }
        let plan = self.plan(action, params)?;
        if plan.targets() != targets {
            return Err(Conflict);
        }
        let (applied, requested) = match plan {
            Plan::Cleanup(p) => (p.apply(), false),
            Plan::Defaults(p) => (reset(p)?, false),
            Plan::Device(p) => match p.apply() {
                Ok(result) => (result.applied, result.requested),
                // A failed final sync/readback leaves the handoff uncertain.
                Err(failure) if failure.requested || failure.applied == 0 => {
                    return Err(power_error(failure.error));
                }
                Err(failure) => (failure.applied, false),
            },
        };
        Ok(PowerReceipt {
            action,
            count: targets.count,
            skipped: targets.skipped,
            applied,
            requested,
        })
    }
}
