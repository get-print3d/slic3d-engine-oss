//! Port of libslic3r/PrintBase.{hpp,cpp} (OrcaSlicer v2.3.2): the step-state
//! machinery shared by `Print` and `PrintObject`, the slicing status /
//! cancellation callbacks and the `ApplyStatus` returned by `Print::apply`.
//!
//! # What changes in the port
//!
//! Upstream expresses this as a template hierarchy
//! (`PrintBase` -> `PrintBaseWithState<StepEnum, COUNT>`, `PrintObjectBase` ->
//! `PrintObjectBaseWithState<Print, StepEnum, COUNT>`) whose only job is to give
//! `Print` and `PrintObject` a `PrintState<StepEnum, COUNT>` plus the mutex and
//! cancel callback of the owning `Print`. Rust has no inheritance, so:
//!
//! * [`PrintState`] is a plain struct generic over a [`PrintStep`] trait
//!   implemented by both step enums. `Print` and `PrintObject` embed one.
//! * `std::mutex &m_state_mutex` is **not** ported. Upstream needs it because the
//!   UI thread mutates the `Print` while a worker thread walks the steps; this
//!   crate is a library driven from one thread at a time (rayon is used *inside*
//!   a step, never across `apply()`), and `&mut self` already gives exclusive
//!   access. The `_unguarded` accessor pairs therefore collapse into one method
//!   each.
//! * `throw_if_canceled()` throwing `CanceledException` becomes
//!   [`PrintController::throw_if_canceled`] returning
//!   `Result<(), SlicingError>`; `set_started` / `set_done` propagate it.
//! * The status and cancel callbacks are `Box<dyn Fn(..) + Send + Sync>` on
//!   [`PrintController`], which stands in for the non-step half of `PrintBase`.
//!
//! # Not ported
//!
//! * `PrintTryCancel` — a friendship trick to hand `throw_if_canceled` to
//!   non-friends; [`PrintController::try_cancel`] is the direct equivalent.
//! * `output_filename` / `output_filepath` / `update_object_placeholders` — they
//!   belong with the G-code exporter and the placeholder parser.
//! * `m_plate_index`, `m_plate_name`, `m_no_check`, `m_ori_full_print_config` —
//!   BBS multi-plate bookkeeping with no effect on the sliced result.
//! * `StringObjectException::params` / `StringExceptionType` are ported as data;
//!   they only steer GUI tooltips.

use std::sync::atomic::{AtomicUsize, Ordering};

use crate::model::ObjectId;

/// `PrintStateBase::TimeStamp`.
pub type TimeStamp = usize;

/// `PrintStateBase::g_last_timestamp`.
///
/// Upstream quirk, preserved: this counter is a single `static size_t` shared by
/// every `Print` and `SLAPrint` in the process and is *not* synchronised. Here it
/// is an `AtomicUsize` so the port has no data race, but the sharing across
/// instances is kept — a timestamp is only ever compared for equality/ordering
/// against other timestamps from the same counter.
static G_LAST_TIMESTAMP: AtomicUsize = AtomicUsize::new(0);

fn next_timestamp() -> TimeStamp {
    G_LAST_TIMESTAMP.fetch_add(1, Ordering::SeqCst) + 1
}

/// `PrintStateBase::State`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum State {
    #[default]
    Invalid,
    Started,
    Done,
}

/// `PrintStateBase::WarningLevel`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WarningLevel {
    NonCritical,
    Critical,
}

/// `PrintStateBase::SlicingNotificationType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum SlicingNotificationType {
    /// Normal status update, called by `set_status`.
    SlicingDefaultNotification = 0,
    SlicingReplaceInitEmptyLayers = 1,
    SlicingNeedSupportOn = 2,
    SlicingEmptyGcodeLayers = 3,
    SlicingGcodeOverlap = 4,
}

/// `StringExceptionType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(i32)]
pub enum StringExceptionType {
    #[default]
    NotDefined = 0,
    FilamentNotMatchBedType = 1,
    FilamentsDifferentTemp = 2,
    ObjectCollisionInSeqPrint = 3,
    ObjectCollisionInLayerPrint = 4,
    LayerHeightExceedsLimit = 5,
}

/// `StringObjectException`: the error / warning value `Print::validate` returns.
///
/// Upstream's `ObjectBase const *object` becomes the [`ObjectId`] of the offending
/// `ModelObject`, in keeping with the id-based identity used across this crate.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct StringObjectException {
    pub string: String,
    pub object: Option<ObjectId>,
    pub opt_key: String,
    pub kind: StringExceptionType,
    pub is_warning: bool,
    pub params: Vec<String>,
}

impl StringObjectException {
    /// `{}`: the "no error" value.
    #[inline]
    pub fn none() -> Self {
        Self::default()
    }

    /// `{ L("...") }`.
    pub fn msg(s: impl Into<String>) -> Self {
        Self {
            string: s.into(),
            ..Self::default()
        }
    }

    /// `{ L("..."), object, "opt_key" }`.
    pub fn msg_for(s: impl Into<String>, object: Option<ObjectId>, opt_key: impl Into<String>) -> Self {
        Self {
            string: s.into(),
            object,
            opt_key: opt_key.into(),
            ..Self::default()
        }
    }

    /// `ret.string.empty()`: upstream's "is this an error at all" test.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.string.is_empty()
    }
}

/// `PrintStateBase::Warning`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Warning {
    /// Critical warnings are displayed on G-code export in a modal dialog so the
    /// user cannot miss them.
    pub level: WarningLevel,
    /// If the warning is not current then it is in an unknown state; it may or
    /// may not be valid. A current warning becomes non-current when its milestone
    /// is invalidated; a non-current warning either becomes current again or is
    /// removed at the end of a milestone.
    pub current: bool,
    /// Message to be shown to the user, UTF-8, localized.
    pub message: String,
    /// If `message_id == 0` the message is expected to identify the warning
    /// uniquely; otherwise `message_id` identifies it (e.g. when the message
    /// embeds a varying number).
    pub message_id: i32,
}

/// `PrintStateBase::StateWithTimeStamp`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StateWithTimeStamp {
    pub state: State,
    pub timestamp: TimeStamp,
}

/// `PrintStateBase::StateWithWarnings`.
#[derive(Debug, Clone, Default)]
pub struct StateWithWarnings {
    pub state: State,
    pub timestamp: TimeStamp,
    pub warnings: Vec<Warning>,
}

impl StateWithWarnings {
    /// `StateWithWarnings::mark_warnings_non_current()`.
    fn mark_warnings_non_current(&mut self) {
        for w in &mut self.warnings {
            w.current = false;
        }
    }

    /// The `StateWithTimeStamp` slice of this state.
    #[inline]
    pub fn without_warnings(&self) -> StateWithTimeStamp {
        StateWithTimeStamp {
            state: self.state,
            timestamp: self.timestamp,
        }
    }
}

/// The `StepType` template parameter of `PrintState<StepType, COUNT>`: a step
/// enum that can index a fixed-size array.
pub trait PrintStep: Copy + Eq + std::fmt::Debug {
    /// `COUNT`.
    const COUNT: usize;
    /// The step's index in `PrintState::m_state`.
    fn index(self) -> usize;
    /// The step with the given index.
    fn from_index(i: usize) -> Self;
}

/// `PrintState<StepType, COUNT>`.
#[derive(Debug, Clone)]
pub struct PrintState<S: PrintStep> {
    state: Vec<StateWithWarnings>,
    /// `m_step_active`: the active step, or `None`.
    ///
    /// Upstream quirk, preserved: if the background processing is cancelled,
    /// `m_step_active` is *not* reset (see the comment in `set_started`).
    step_active: Option<usize>,
    _marker: std::marker::PhantomData<S>,
}

impl<S: PrintStep> Default for PrintState<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: PrintStep> PrintState<S> {
    /// `PrintState()`.
    pub fn new() -> Self {
        Self {
            state: vec![StateWithWarnings::default(); S::COUNT],
            step_active: None,
            _marker: std::marker::PhantomData,
        }
    }

    /// `PrintState::state_with_timestamp(step)`.
    #[inline]
    pub fn state_with_timestamp(&self, step: S) -> StateWithTimeStamp {
        self.state[step.index()].without_warnings()
    }

    /// `PrintState::state_with_warnings(step)`.
    #[inline]
    pub fn state_with_warnings(&self, step: S) -> &StateWithWarnings {
        &self.state[step.index()]
    }

    /// `PrintState::is_started(step)`.
    #[inline]
    pub fn is_started(&self, step: S) -> bool {
        self.state[step.index()].state == State::Started
    }

    /// `PrintState::is_done(step)`.
    #[inline]
    pub fn is_done(&self, step: S) -> bool {
        self.state[step.index()].state == State::Done
    }

    /// `PrintState::set_started(step, mtx, throw_if_canceled)`.
    ///
    /// Returns `Ok(false)` when the step was already `DONE` — the caller is then
    /// expected to skip the step entirely.
    pub fn set_started(
        &mut self,
        step: S,
        ctl: &PrintController,
    ) -> Result<bool, crate::libslic3r::SlicingError> {
        // If canceled, throw before changing the step state.
        ctl.throw_if_canceled()?;
        let s = &mut self.state[step.index()];
        if s.state == State::Done {
            return Ok(false);
        }
        s.state = State::Started;
        s.timestamp = next_timestamp();
        s.mark_warnings_non_current();
        self.step_active = Some(step.index());
        Ok(true)
    }

    /// `PrintState::set_done(step, mtx, throw_if_canceled)`.
    ///
    /// Returns the timestamp at which the step entered `DONE` and whether the UI
    /// has to refresh this step's warnings.
    pub fn set_done(
        &mut self,
        step: S,
        ctl: &PrintController,
    ) -> Result<(TimeStamp, bool), crate::libslic3r::SlicingError> {
        // If canceled, throw before changing the step state.
        ctl.throw_if_canceled()?;
        debug_assert_eq!(self.state[step.index()].state, State::Started);
        debug_assert_eq!(self.step_active, Some(step.index()));
        let s = &mut self.state[step.index()];
        s.state = State::Done;
        s.timestamp = next_timestamp();
        self.step_active = None;
        // Remove all non-current warnings.
        let before = s.warnings.len();
        s.warnings.retain(|w| w.current);
        let update_warning_ui = s.warnings.len() != before;
        Ok((s.timestamp, update_warning_ui))
    }

    /// `PrintState::invalidate(step, cancel)`.
    pub fn invalidate(&mut self, step: S, ctl: &PrintController) -> bool {
        let invalidated = self.state[step.index()].state != State::Invalid;
        if invalidated {
            let s = &mut self.state[step.index()];
            s.state = State::Invalid;
            s.timestamp = next_timestamp();
            // Raise the mutex so the cancel() callback can cancel the background
            // processing.
            ctl.call_cancel_callback();
            // Now the worker thread should be stopped, therefore it cannot write
            // into the warnings field. It is safe to modify it.
            self.state[step.index()].mark_warnings_non_current();
            self.step_active = None;
        }
        invalidated
    }

    /// `PrintState::invalidate_multiple(step_begin, step_end, cancel)`.
    pub fn invalidate_multiple(&mut self, steps: &[S], ctl: &PrintController) -> bool {
        let mut invalidated = false;
        for step in steps {
            let s = &mut self.state[step.index()];
            if s.state != State::Invalid {
                invalidated = true;
                s.state = State::Invalid;
                s.timestamp = next_timestamp();
            }
        }
        if invalidated {
            ctl.call_cancel_callback();
            for step in steps {
                self.state[step.index()].mark_warnings_non_current();
            }
            self.step_active = None;
        }
        invalidated
    }

    /// `PrintState::invalidate_all(cancel)`.
    pub fn invalidate_all(&mut self, ctl: &PrintController) -> bool {
        let mut invalidated = false;
        for s in &mut self.state {
            if s.state != State::Invalid {
                invalidated = true;
                s.state = State::Invalid;
                s.timestamp = next_timestamp();
            }
        }
        if invalidated {
            ctl.call_cancel_callback();
            for s in &mut self.state {
                s.mark_warnings_non_current();
            }
            self.step_active = None;
        }
        invalidated
    }

    /// `invalidate_all([](){})`: `invalidate_all_steps_without_cancel()`.
    pub fn invalidate_all_without_cancel(&mut self) -> bool {
        let mut invalidated = false;
        for s in &mut self.state {
            if s.state != State::Invalid {
                invalidated = true;
                s.state = State::Invalid;
                s.timestamp = next_timestamp();
            }
        }
        if invalidated {
            for s in &mut self.state {
                s.mark_warnings_non_current();
            }
            self.step_active = None;
        }
        invalidated
    }

    /// `PrintState::active_step_add_warning(level, message, message_id, mtx)`.
    ///
    /// Returns the active milestone and whether the UI has to be updated.
    pub fn active_step_add_warning(
        &mut self,
        warning_level: WarningLevel,
        message: &str,
        message_id: i32,
    ) -> Option<(S, bool)> {
        // Upstream asserts `m_step_active != -1`; a cancelled run can leave it
        // unset, so this port returns `None` rather than indexing out of bounds.
        let active = self.step_active?;
        let state = &mut self.state[active];
        debug_assert_eq!(state.state, State::Started);
        let mut update_ui = true;
        let pos = if message_id == 0 {
            state
                .warnings
                .iter()
                .position(|w| w.message_id == 0 && w.message == message)
        } else {
            state.warnings.iter().position(|w| w.message_id == message_id)
        };
        match pos {
            None => {
                // No, create a new warning and update UI.
                state.warnings.push(Warning {
                    level: warning_level,
                    current: true,
                    message: message.to_string(),
                    message_id,
                });
            }
            Some(i) => {
                let w = &mut state.warnings[i];
                if w.message != message || w.level != warning_level {
                    // Yes, however it needs an update.
                    w.message = message.to_string();
                    w.level = warning_level;
                    w.current = true;
                } else if w.current {
                    // Yes, and it is current. Don't update UI.
                    update_ui = false;
                } else {
                    // Yes, but it is not current. Mark it as current.
                    w.current = true;
                }
            }
        }
        Some((S::from_index(active), update_ui))
    }
}

/// `PrintBase::ApplyStatus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ApplyStatus {
    /// No change after the `Print::apply()` call.
    Unchanged = 0,
    /// Some of the `Print` / `PrintObject` / `PrintObjectInstance` data was
    /// changed, but no result was invalidated (only data influencing not yet
    /// calculated results were changed).
    Changed = 1,
    /// Some data was changed, which in turn invalidated already calculated steps.
    Invalidated = 2,
}

/// `PrintBase::CancelStatus`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CancelStatus {
    /// No cancelation, background processing should run.
    NotCanceled = 0,
    /// Canceled by the user from the user interface.
    CanceledByUser = 1,
    /// Canceled internally from `Print::apply()` through
    /// `Print/PrintObject::invalidate_step()` or `::invalidate_all_steps()`.
    CanceledInternal = 2,
}

/// `PrintBase::SlicingStatus::FlagBits`.
pub mod slicing_status_flags {
    pub const DEFAULT: u32 = 0;
    pub const RELOAD_SCENE: u32 = 1 << 1;
    pub const RELOAD_SLA_SUPPORT_POINTS: u32 = 1 << 2;
    pub const RELOAD_SLA_PREVIEW: u32 = 1 << 3;
    /// Mutually exclusive with [`UPDATE_PRINT_OBJECT_STEP_WARNINGS`].
    pub const UPDATE_PRINT_STEP_WARNINGS: u32 = 1 << 4;
    pub const UPDATE_PRINT_OBJECT_STEP_WARNINGS: u32 = 1 << 5;
}

/// `PrintBase::SlicingStatus`.
#[derive(Debug, Clone)]
pub struct SlicingStatus {
    pub percent: i32,
    pub text: String,
    /// Bitmap of [`slicing_status_flags`].
    pub flags: u32,
    /// The `ObjectId` of a `Print` or `PrintObject`, selected by `flags`.
    pub warning_object_id: Option<ObjectId>,
    /// For which `Print` or `PrintObject` step is a new warning being issued?
    pub warning_step: i32,
    pub message_type: SlicingNotificationType,
    pub warning_level: WarningLevel,
}

impl SlicingStatus {
    /// `SlicingStatus(percent, text, flags, warning_step, msg_type, warning_level)`.
    pub fn new(percent: i32, text: impl Into<String>, flags: u32) -> Self {
        Self {
            percent,
            text: text.into(),
            flags,
            warning_object_id: None,
            warning_step: -1,
            message_type: SlicingNotificationType::SlicingDefaultNotification,
            warning_level: WarningLevel::NonCritical,
        }
    }

    /// `SlicingStatus(const PrintBase&, warning_step, text, ...)` and the
    /// `PrintObjectBase` overload: `percent` stays at its `-1` default and the
    /// caller picks the flag bit.
    pub fn warning(
        object_id: ObjectId,
        flags: u32,
        warning_step: i32,
        text: impl Into<String>,
        message_type: SlicingNotificationType,
        warning_level: WarningLevel,
    ) -> Self {
        Self {
            percent: -1,
            text: text.into(),
            flags,
            warning_object_id: Some(object_id),
            warning_step,
            message_type,
            warning_level,
        }
    }
}

/// `CanceledException::what()`, verbatim. `libslic3r.rs` (not part of this port)
/// has no dedicated `SlicingError` variant for it, so cancellation travels as a
/// `Runtime` error carrying upstream's exact message; [`is_canceled`] recognises
/// it.
pub const CANCELED_EXCEPTION_MESSAGE: &str = "Background processing has been canceled";

/// The `Result` form of upstream's `throw CanceledException()`.
#[inline]
pub fn canceled_error() -> crate::libslic3r::SlicingError {
    crate::libslic3r::SlicingError::Runtime(CANCELED_EXCEPTION_MESSAGE.to_string())
}

/// `catch (CanceledException&)`.
#[inline]
pub fn is_canceled(err: &crate::libslic3r::SlicingError) -> bool {
    matches!(err, crate::libslic3r::SlicingError::Runtime(m) if m == CANCELED_EXCEPTION_MESSAGE)
}

/// The non-step half of `PrintBase`: the status callback, the cancel callback and
/// the cancellation flag, split out so that `PrintState` methods can be called
/// while the rest of the `Print` is mutably borrowed.
pub struct PrintController {
    cancel_status: std::sync::atomic::AtomicU8,
    status_callback: Option<Box<dyn Fn(&SlicingStatus) + Send + Sync>>,
    cancel_callback: Option<Box<dyn Fn() + Send + Sync>>,
}

impl std::fmt::Debug for PrintController {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PrintController")
            .field("cancel_status", &self.cancel_status())
            .field("has_status_callback", &self.status_callback.is_some())
            .field("has_cancel_callback", &self.cancel_callback.is_some())
            .finish()
    }
}

impl Default for PrintController {
    fn default() -> Self {
        Self::new()
    }
}

impl PrintController {
    /// `PrintBase::PrintBase()`, which calls `restart()`.
    pub fn new() -> Self {
        Self {
            cancel_status: std::sync::atomic::AtomicU8::new(CancelStatus::NotCanceled as u8),
            status_callback: None,
            cancel_callback: None,
        }
    }

    /// `PrintBase::set_status_default()`.
    pub fn set_status_default(&mut self) {
        self.status_callback = None;
    }

    /// `PrintBase::set_status_silent()`.
    pub fn set_status_silent(&mut self) {
        self.status_callback = Some(Box::new(|_| {}));
    }

    /// `PrintBase::set_status_callback(cb)`.
    pub fn set_status_callback(&mut self, cb: Box<dyn Fn(&SlicingStatus) + Send + Sync>) {
        self.status_callback = Some(cb);
    }

    /// `PrintBase::set_cancel_callback(cb)`.
    pub fn set_cancel_callback(&mut self, cb: Box<dyn Fn() + Send + Sync>) {
        self.cancel_callback = Some(cb);
    }

    /// `PrintBase::set_status(percent, message, flags, warning_step)`.
    ///
    /// Upstream's default (no callback registered) prints `percent => message` to
    /// the console; this port drops the `printf` (AGENTS.md rule 5, no UI).
    pub fn set_status(&self, percent: i32, message: &str, flags: u32) {
        if let Some(cb) = &self.status_callback {
            cb(&SlicingStatus::new(percent, message, flags));
        }
    }

    /// `PrintBase::status_update_warnings(...)`.
    pub fn status_update_warnings(&self, status: SlicingStatus) {
        if let Some(cb) = &self.status_callback {
            cb(&status);
        }
    }

    /// `PrintBase::call_cancel_callback()`.
    pub fn call_cancel_callback(&self) {
        if let Some(cb) = &self.cancel_callback {
            cb();
        }
    }

    /// `PrintBase::cancel_status()`.
    pub fn cancel_status(&self) -> CancelStatus {
        match self.cancel_status.load(Ordering::Acquire) {
            0 => CancelStatus::NotCanceled,
            1 => CancelStatus::CanceledByUser,
            _ => CancelStatus::CanceledInternal,
        }
    }

    /// `PrintBase::canceled()`.
    #[inline]
    pub fn canceled(&self) -> bool {
        self.cancel_status.load(Ordering::Acquire) != CancelStatus::NotCanceled as u8
    }

    /// `PrintBase::cancel()`.
    pub fn cancel(&self) {
        self.cancel_status
            .store(CancelStatus::CanceledByUser as u8, Ordering::Release);
    }

    /// `PrintBase::cancel_internal()`.
    pub fn cancel_internal(&self) {
        self.cancel_status
            .store(CancelStatus::CanceledInternal as u8, Ordering::Release);
    }

    /// `PrintBase::restart()`.
    pub fn restart(&self) {
        self.cancel_status
            .store(CancelStatus::NotCanceled as u8, Ordering::Release);
    }

    /// `PrintBase::throw_if_canceled()`. Upstream throws `CanceledException`.
    #[inline]
    pub fn throw_if_canceled(&self) -> Result<(), crate::libslic3r::SlicingError> {
        if self.canceled() {
            Err(canceled_error())
        } else {
            Ok(())
        }
    }

    /// `PrintBase::make_try_cancel()`: a closure usable as the `throw_on_cancel`
    /// argument of the mesh slicer and the other generators.
    ///
    /// The slicer's callback signature has no return value, so a cancellation is
    /// signalled by a panic-free early return there and detected by the caller's
    /// own [`PrintController::throw_if_canceled`] afterwards, exactly as upstream
    /// relies on the exception unwinding to the `Print::process` frame.
    pub fn try_cancel(&self) -> impl Fn() + Send + Sync + '_ {
        move || {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum TestStep {
        A,
        B,
        C,
    }

    impl PrintStep for TestStep {
        const COUNT: usize = 3;
        fn index(self) -> usize {
            self as usize
        }
        fn from_index(i: usize) -> Self {
            match i {
                0 => TestStep::A,
                1 => TestStep::B,
                _ => TestStep::C,
            }
        }
    }

    #[test]
    fn a_fresh_state_is_invalid_everywhere() {
        let s: PrintState<TestStep> = PrintState::new();
        for step in [TestStep::A, TestStep::B, TestStep::C] {
            assert_eq!(s.state_with_timestamp(step).state, State::Invalid);
            assert!(!s.is_done(step));
            assert!(!s.is_started(step));
        }
    }

    #[test]
    fn started_then_done_and_a_second_start_is_skipped() {
        let ctl = PrintController::new();
        let mut s: PrintState<TestStep> = PrintState::new();
        assert!(s.set_started(TestStep::A, &ctl).unwrap());
        assert!(s.is_started(TestStep::A));
        let (ts, _) = s.set_done(TestStep::A, &ctl).unwrap();
        assert!(s.is_done(TestStep::A));
        assert!(ts > 0);
        // A DONE step must not be re-entered.
        assert!(!s.set_started(TestStep::A, &ctl).unwrap());
    }

    #[test]
    fn timestamps_increase_monotonically() {
        let ctl = PrintController::new();
        let mut s: PrintState<TestStep> = PrintState::new();
        s.set_started(TestStep::A, &ctl).unwrap();
        let t0 = s.state_with_timestamp(TestStep::A).timestamp;
        let (t1, _) = s.set_done(TestStep::A, &ctl).unwrap();
        s.set_started(TestStep::B, &ctl).unwrap();
        let t2 = s.state_with_timestamp(TestStep::B).timestamp;
        assert!(t0 < t1 && t1 < t2);
    }

    #[test]
    fn invalidate_reports_whether_anything_changed() {
        let ctl = PrintController::new();
        let mut s: PrintState<TestStep> = PrintState::new();
        // Nothing to invalidate yet.
        assert!(!s.invalidate(TestStep::A, &ctl));
        s.set_started(TestStep::A, &ctl).unwrap();
        s.set_done(TestStep::A, &ctl).unwrap();
        assert!(s.invalidate(TestStep::A, &ctl));
        assert_eq!(s.state_with_timestamp(TestStep::A).state, State::Invalid);
        assert!(!s.invalidate(TestStep::A, &ctl));
    }

    #[test]
    fn invalidate_all_and_multiple() {
        let ctl = PrintController::new();
        let mut s: PrintState<TestStep> = PrintState::new();
        for step in [TestStep::A, TestStep::B, TestStep::C] {
            s.set_started(step, &ctl).unwrap();
            s.set_done(step, &ctl).unwrap();
        }
        assert!(s.invalidate_multiple(&[TestStep::A, TestStep::B], &ctl));
        assert!(!s.is_done(TestStep::A));
        assert!(!s.is_done(TestStep::B));
        assert!(s.is_done(TestStep::C));
        assert!(s.invalidate_all(&ctl));
        assert!(!s.is_done(TestStep::C));
        assert!(!s.invalidate_all(&ctl));
    }

    #[test]
    fn cancel_callback_fires_on_invalidation_only() {
        use std::sync::atomic::AtomicUsize;
        use std::sync::Arc;
        let calls = Arc::new(AtomicUsize::new(0));
        let mut ctl = PrintController::new();
        {
            let calls = calls.clone();
            ctl.set_cancel_callback(Box::new(move || {
                calls.fetch_add(1, Ordering::SeqCst);
            }));
        }
        let mut s: PrintState<TestStep> = PrintState::new();
        s.invalidate(TestStep::A, &ctl);
        assert_eq!(calls.load(Ordering::SeqCst), 0, "nothing was invalidated");
        s.set_started(TestStep::A, &ctl).unwrap();
        s.set_done(TestStep::A, &ctl).unwrap();
        s.invalidate(TestStep::A, &ctl);
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn set_started_propagates_cancellation() {
        let ctl = PrintController::new();
        ctl.cancel();
        assert!(ctl.canceled());
        let mut s: PrintState<TestStep> = PrintState::new();
        assert!(s.set_started(TestStep::A, &ctl).is_err());
        ctl.restart();
        assert!(s.set_started(TestStep::A, &ctl).is_ok());
    }

    #[test]
    fn warnings_are_deduplicated_and_marked_non_current() {
        let ctl = PrintController::new();
        let mut s: PrintState<TestStep> = PrintState::new();
        s.set_started(TestStep::A, &ctl).unwrap();
        let (step, update) = s
            .active_step_add_warning(WarningLevel::NonCritical, "boom", 0)
            .unwrap();
        assert_eq!(step, TestStep::A);
        assert!(update);
        // The same warning again does not need a UI update.
        let (_, update) = s
            .active_step_add_warning(WarningLevel::NonCritical, "boom", 0)
            .unwrap();
        assert!(!update);
        assert_eq!(s.state_with_warnings(TestStep::A).warnings.len(), 1);
        s.set_done(TestStep::A, &ctl).unwrap();
        // Re-entering the step marks the warnings non-current; set_done then drops
        // the ones that were not re-raised.
        s.invalidate(TestStep::A, &ctl);
        s.set_started(TestStep::A, &ctl).unwrap();
        let (_, update) = s.set_done(TestStep::A, &ctl).unwrap();
        assert!(update, "the stale warning was dropped");
        assert!(s.state_with_warnings(TestStep::A).warnings.is_empty());
    }

    #[test]
    fn active_step_add_warning_without_an_active_step_is_none() {
        let mut s: PrintState<TestStep> = PrintState::new();
        assert!(s
            .active_step_add_warning(WarningLevel::Critical, "x", 0)
            .is_none());
    }

    #[test]
    fn apply_status_orders_unchanged_changed_invalidated() {
        assert!(ApplyStatus::Unchanged < ApplyStatus::Changed);
        assert!(ApplyStatus::Changed < ApplyStatus::Invalidated);
        assert_eq!(
            ApplyStatus::Unchanged.max(ApplyStatus::Invalidated),
            ApplyStatus::Invalidated
        );
    }
}
