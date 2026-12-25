// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! Pure-Rust boot shim watchdog and iterative defragmentation policy for Gunyah.
//!
//! Kept architecture-independent so all edge cases (threshold skip, iterative
//! improvement, no-progress early stop, strict 10s time budget, non-blocking
//! threshold overshoot, `GH-SHIM: gave up`, and 10s shim timeout) can be unit-tested
//! directly on any Linux host without needing a Gunyah kernel.

use std::time::Duration;

/// `need_small` (count of 2 MiB chunks not backed by 2 MiB THPs) target threshold.
///
/// Empirically across 170+ boots on fragmented Android hosts, `need_small <= 288`
/// consistently passes Gunyah `MEM_ACCEPT`, while `>= 334` consistently fails with
/// `RM_ERROR_MAP_FAILED` (`0x9`). This threshold ONLY governs whether extra
/// defragmentation rounds run; exceeding it NEVER refuses VM startup directly.
pub const DEFRAG_NEED_SMALL_THRESHOLD: usize = 288;

/// Maximum number of extra drop_caches + compact_memory + retry rounds.
pub const DEFRAG_MAX_ROUNDS: usize = 5;

/// Strict upper bound on total extra defragmentation wall-clock time.
pub const DEFRAG_MAX_DURATION: Duration = Duration::from_secs(10);

/// Default settle delay after `drop_caches` + `compact_memory` inside an extra round.
pub const DEFRAG_COMPACT_SETTLE: Duration = Duration::from_millis(300);

/// Poll interval for the Gunyah boot shim handoff page watcher.
pub const SHIM_WATCH_POLL_INTERVAL: Duration = Duration::from_millis(10);

/// Maximum time the host waits for the boot shim to reach `SHIM_STATUS_JUMPING`.
pub const SHIM_WATCH_TIMEOUT: Duration = Duration::from_secs(10);

/// Gunyah Resource Manager `RM_ERROR_MAP_FAILED` (`0x9`).
pub const RM_ERROR_MAP_FAILED: u64 = 0x9;

/// Mirror of `shim_abi::SHIM_STATUS_JUMPING` for host-side testing on all architectures.
pub const WATCH_STATUS_JUMPING: u64 = 4;

/// Mirror of `shim_abi::SHIM_STATUS_ERROR` for host-side testing on all architectures.
pub const WATCH_STATUS_ERROR: u64 = 0xe000;

/// Fixed English single-line error prefix emitted when Gunyah rejects `MEM_ACCEPT`
/// due to fragmented host memory (matched by App/WebUI error translators).
pub const SHIM_MEM_ACCEPT_FRAGMENTED_ERROR: &str =
    "Gunyah rejected VM memory because host memory is too fragmented (MEM_ACCEPT failed)";

/// Fixed English single-line error prefix emitted when the boot shim does not hand
/// over to the guest within 10 seconds (matched by App/WebUI error translators).
pub const SHIM_TIMEOUT_ERROR: &str = "Gunyah boot shim timed out after 10s";

/// Why [`run_iterative_defrag`] stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DefragStopReason {
    /// Initial `need_small` was already `<= threshold`; skipped extra defrag.
    AlreadyBelowThreshold,
    /// Extra defrag brought `need_small <= threshold`.
    ReachedThreshold,
    /// A round made no progress (`new_need_small >= prev_need_small`), or no
    /// eligible chunks could be retried.
    NoProgress,
    /// Hit `max_rounds` while still making progress.
    MaxRounds,
    /// Reached or hit `max_duration` time budget.
    TimeBudgetExhausted,
}

/// Summary of [`run_iterative_defrag`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DefragOutcome {
    pub initial_need_small: usize,
    pub final_need_small: usize,
    pub rounds: usize,
    pub stop_reason: DefragStopReason,
}

/// Iteratively release fragmented 2 MiB chunks, trigger host compaction, and retry
/// 2 MiB collapse until one of the stop conditions holds:
///   1. `need_small <= threshold` (`288`),
///   2. a round makes no progress (`new_need_small >= prev_need_small`),
///   3. `rounds == max_rounds`, or
///   4. `elapsed() >= max_duration` (strictly `<= 10s`).
///
/// Callers MUST NOT reject VM startup when `final_need_small > threshold`; this
/// function only attempts best-effort defragmentation before continuing boot.
pub fn run_iterative_defrag<FRelease, FCompact, FRetry, FElapsed>(
    need_small: &mut [bool],
    eligible_chunks: usize,
    threshold: usize,
    max_rounds: usize,
    max_duration: Duration,
    mut release_chunk: FRelease,
    mut compact: FCompact,
    mut retry_chunk: FRetry,
    mut elapsed: FElapsed,
) -> DefragOutcome
where
    FRelease: FnMut(usize),
    FCompact: FnMut(Duration),
    FRetry: FnMut(usize) -> bool,
    FElapsed: FnMut() -> Duration,
{
    let initial_need_small = need_small.iter().filter(|&&s| s).count();
    if initial_need_small <= threshold {
        return DefragOutcome {
            initial_need_small,
            final_need_small: initial_need_small,
            rounds: 0,
            stop_reason: DefragStopReason::AlreadyBelowThreshold,
        };
    }

    let limit = eligible_chunks.min(need_small.len());
    let mut prev_need_small = initial_need_small;
    let mut rounds = 0usize;

    loop {
        if elapsed() >= max_duration {
            return DefragOutcome {
                initial_need_small,
                final_need_small: prev_need_small,
                rounds,
                stop_reason: DefragStopReason::TimeBudgetExhausted,
            };
        }
        if rounds >= max_rounds {
            return DefragOutcome {
                initial_need_small,
                final_need_small: prev_need_small,
                rounds,
                stop_reason: DefragStopReason::MaxRounds,
            };
        }

        let failed_indices: Vec<usize> = (0..limit).filter(|&ci| need_small[ci]).collect();
        if failed_indices.is_empty() {
            return DefragOutcome {
                initial_need_small,
                final_need_small: prev_need_small,
                rounds,
                stop_reason: DefragStopReason::NoProgress,
            };
        }

        // Release all currently fragmented 2 MiB chunks back to the kernel buddy
        // allocator before compacting so compaction has free order-0 pages to coalesce.
        for &ci in &failed_indices {
            release_chunk(ci);
        }

        let remaining = max_duration.saturating_sub(elapsed());
        compact(remaining);

        let mut timed_out = false;
        for &ci in &failed_indices {
            if elapsed() >= max_duration {
                timed_out = true;
                break;
            }
            if retry_chunk(ci) {
                need_small[ci] = false;
            }
        }

        rounds += 1;
        let new_need_small = need_small.iter().filter(|&&s| s).count();

        if new_need_small <= threshold {
            return DefragOutcome {
                initial_need_small,
                final_need_small: new_need_small,
                rounds,
                stop_reason: DefragStopReason::ReachedThreshold,
            };
        }
        if timed_out || elapsed() >= max_duration {
            return DefragOutcome {
                initial_need_small,
                final_need_small: new_need_small,
                rounds,
                stop_reason: DefragStopReason::TimeBudgetExhausted,
            };
        }
        if new_need_small >= prev_need_small {
            return DefragOutcome {
                initial_need_small,
                final_need_small: new_need_small,
                rounds,
                stop_reason: DefragStopReason::NoProgress,
            };
        }
        prev_need_small = new_need_small;
    }
}

/// Terminal outcome of polling the Gunyah boot shim handoff page.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ShimOutcome {
    /// Shim reached `SHIM_STATUS_JUMPING` and handed over to the guest payload.
    HandedOver,
    /// Shim reported `SHIM_STATUS_ERROR` (`GH-SHIM: gave up`).
    GaveUp { error: u64, msg: String },
    /// Shim did not reach `SHIM_STATUS_JUMPING` before `timeout` elapsed.
    TimedOut { last_status: u64 },
}

/// Poll the shim handoff page until hand-over, fatal error, or timeout.
pub fn poll_shim_handoff<FStatus, FErr, FMsg, FOnStatus, FElapsed, FSleep>(
    timeout: Duration,
    poll_interval: Duration,
    mut read_status: FStatus,
    mut read_error: FErr,
    mut read_msg: FMsg,
    mut on_status: FOnStatus,
    mut elapsed: FElapsed,
    mut sleep: FSleep,
) -> ShimOutcome
where
    FStatus: FnMut() -> u64,
    FErr: FnMut() -> u64,
    FMsg: FnMut() -> String,
    FOnStatus: FnMut(u64),
    FElapsed: FnMut() -> Duration,
    FSleep: FnMut(Duration),
{
    let mut last = 0u64;
    loop {
        let status = read_status();
        if status != last {
            last = status;
            if status == WATCH_STATUS_JUMPING {
                on_status(status);
                return ShimOutcome::HandedOver;
            }
            if status & WATCH_STATUS_ERROR != 0 {
                let error = read_error();
                let msg = read_msg();
                return ShimOutcome::GaveUp { error, msg };
            }
            on_status(status);
        }

        let now = elapsed();
        if now >= timeout {
            return ShimOutcome::TimedOut { last_status: last };
        }
        let step = poll_interval.min(timeout.saturating_sub(now));
        sleep(step);
    }
}

/// Format the single-line English fatal error emitted to stderr before exiting non-zero.
/// Returns `None` when the shim handed over normally.
pub fn format_shim_failure(outcome: &ShimOutcome) -> Option<String> {
    match outcome {
        ShimOutcome::HandedOver => None,
        ShimOutcome::GaveUp { error, msg } => {
            if *error == RM_ERROR_MAP_FAILED || msg.contains("MEM_ACCEPT") {
                Some(format!(
                    "{SHIM_MEM_ACCEPT_FRAGMENTED_ERROR}: {msg} (error {error:#x})"
                ))
            } else {
                Some(format!("GH-SHIM: gave up: {msg} (error {error:#x})"))
            }
        }
        ShimOutcome::TimedOut { last_status } => Some(format!(
            "{SHIM_TIMEOUT_ERROR} (last status {last_status:#x})"
        )),
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::cell::RefCell;

    use super::*;

    #[test]
    fn defrag_skips_when_need_small_at_or_below_threshold() {
        let mut need_small = vec![false; 512];
        for slot in need_small.iter_mut().take(DEFRAG_NEED_SMALL_THRESHOLD) {
            *slot = true;
        }
        let released = Cell::new(0usize);
        let compacted = Cell::new(0usize);
        let retried = Cell::new(0usize);

        let out = run_iterative_defrag(
            &mut need_small,
            512,
            DEFRAG_NEED_SMALL_THRESHOLD,
            DEFRAG_MAX_ROUNDS,
            DEFRAG_MAX_DURATION,
            |_| released.set(released.get() + 1),
            |_| compacted.set(compacted.get() + 1),
            |_| {
                retried.set(retried.get() + 1);
                true
            },
            || Duration::ZERO,
        );

        assert_eq!(out.initial_need_small, DEFRAG_NEED_SMALL_THRESHOLD);
        assert_eq!(out.final_need_small, DEFRAG_NEED_SMALL_THRESHOLD);
        assert_eq!(out.rounds, 0);
        assert_eq!(out.stop_reason, DefragStopReason::AlreadyBelowThreshold);
        assert_eq!(released.get(), 0);
        assert_eq!(compacted.get(), 0);
        assert_eq!(retried.get(), 0);
    }

    #[test]
    fn defrag_iterates_until_threshold_reached() {
        // Simulates piano's real case: 452 fragmented chunks dropping to 350 -> 280 in 2 rounds.
        let mut need_small = vec![false; 600];
        for slot in need_small.iter_mut().take(452) {
            *slot = true;
        }

        let now = Cell::new(Duration::ZERO);
        let round_idx = Cell::new(0usize);
        let round_succeeded = Cell::new(0usize);
        let released_per_round = RefCell::new(Vec::new());
        let released_this_round = Cell::new(0usize);

        let out = run_iterative_defrag(
            &mut need_small,
            600,
            DEFRAG_NEED_SMALL_THRESHOLD,
            DEFRAG_MAX_ROUNDS,
            DEFRAG_MAX_DURATION,
            |_| released_this_round.set(released_this_round.get() + 1),
            |budget| {
                assert!(budget <= DEFRAG_MAX_DURATION);
                released_per_round.borrow_mut().push(released_this_round.get());
                released_this_round.set(0);
                round_idx.set(round_idx.get() + 1);
                round_succeeded.set(0);
                now.set(now.get() + Duration::from_millis(400));
            },
            |_| {
                let target_fixes = if round_idx.get() == 1 { 102 } else { 70 };
                if round_succeeded.get() < target_fixes {
                    round_succeeded.set(round_succeeded.get() + 1);
                    true
                } else {
                    false
                }
            },
            || now.get(),
        );

        assert_eq!(out.initial_need_small, 452);
        assert_eq!(out.final_need_small, 280);
        assert_eq!(out.rounds, 2);
        assert_eq!(out.stop_reason, DefragStopReason::ReachedThreshold);
        assert_eq!(*released_per_round.borrow(), vec![452, 350]);
    }

    #[test]
    fn defrag_stops_early_when_round_makes_no_progress() {
        let mut need_small = vec![false; 400];
        for slot in need_small.iter_mut().take(350) {
            *slot = true;
        }

        let round_idx = Cell::new(0usize);
        let fixes = Cell::new(0usize);
        let out = run_iterative_defrag(
            &mut need_small,
            400,
            DEFRAG_NEED_SMALL_THRESHOLD,
            DEFRAG_MAX_ROUNDS,
            DEFRAG_MAX_DURATION,
            |_| {},
            |_| {
                round_idx.set(round_idx.get() + 1);
                fixes.set(0);
            },
            |_| {
                // Round 1 improves 350 -> 310; Round 2 fixes 0 chunks (no progress).
                if round_idx.get() == 1 && fixes.get() < 40 {
                    fixes.set(fixes.get() + 1);
                    true
                } else {
                    false
                }
            },
            || Duration::from_millis((round_idx.get() as u64) * 500),
        );

        assert_eq!(out.initial_need_small, 350);
        assert_eq!(out.final_need_small, 310);
        assert_eq!(out.rounds, 2);
        assert_eq!(out.stop_reason, DefragStopReason::NoProgress);
        // Threshold overshoot (310 > 288) returns cleanly without error so boot proceeds.
    }

    #[test]
    fn defrag_stops_at_time_budget_strictly_within_10s() {
        let mut need_small = vec![false; 500];
        for slot in need_small.iter_mut().take(420) {
            *slot = true;
        }

        let now = Cell::new(Duration::ZERO);
        let round_fixes = Cell::new(0usize);
        let observed_budgets = RefCell::new(Vec::new());

        let out = run_iterative_defrag(
            &mut need_small,
            500,
            DEFRAG_NEED_SMALL_THRESHOLD,
            10,
            DEFRAG_MAX_DURATION,
            |_| {},
            |budget| {
                observed_budgets.borrow_mut().push(budget);
                round_fixes.set(0);
                // Each compaction round takes 4s -> stops after round 3 hits 10s budget.
                now.set(now.get() + Duration::from_secs(4).min(budget));
            },
            |_| {
                if round_fixes.get() < 10 {
                    round_fixes.set(round_fixes.get() + 1);
                    true
                } else {
                    false
                }
            },
            || now.get(),
        );

        assert_eq!(out.stop_reason, DefragStopReason::TimeBudgetExhausted);
        assert!(now.get() <= DEFRAG_MAX_DURATION);
        assert!(out.final_need_small > DEFRAG_NEED_SMALL_THRESHOLD);
        assert_eq!(observed_budgets.borrow().len(), 3);
        assert_eq!(observed_budgets.borrow()[2], Duration::from_secs(2));
    }

    #[test]
    fn defrag_stops_at_max_rounds_and_allows_boot_to_continue() {
        let mut need_small = vec![false; 400];
        for slot in need_small.iter_mut().take(320) {
            *slot = true;
        }

        let round_fixes = Cell::new(0usize);
        let out = run_iterative_defrag(
            &mut need_small,
            400,
            DEFRAG_NEED_SMALL_THRESHOLD,
            3,
            DEFRAG_MAX_DURATION,
            |_| {},
            |_| round_fixes.set(0),
            |_| {
                // Improves by 5 each round: 320 -> 315 -> 310 -> 305 (still > 288).
                if round_fixes.get() < 5 {
                    round_fixes.set(round_fixes.get() + 1);
                    true
                } else {
                    false
                }
            },
            || Duration::from_millis(100),
        );

        assert_eq!(out.rounds, 3);
        assert_eq!(out.final_need_small, 305);
        assert_eq!(out.stop_reason, DefragStopReason::MaxRounds);
        assert_eq!(need_small.iter().filter(|&&s| s).count(), 305);
    }

    #[test]
    fn shim_watch_returns_handed_over_on_jumping() {
        let statuses = [1u64, 2, 3, WATCH_STATUS_JUMPING];
        let idx = Cell::new(0usize);
        let now = Cell::new(Duration::ZERO);
        let seen = RefCell::new(Vec::new());

        let outcome = poll_shim_handoff(
            SHIM_WATCH_TIMEOUT,
            SHIM_WATCH_POLL_INTERVAL,
            || {
                let i = idx.get();
                let s = statuses[i.min(statuses.len() - 1)];
                idx.set(i + 1);
                s
            },
            || 0,
            String::new,
            |s| seen.borrow_mut().push(s),
            || now.get(),
            |d| now.set(now.get() + d),
        );

        assert_eq!(outcome, ShimOutcome::HandedOver);
        assert_eq!(format_shim_failure(&outcome), None);
        assert_eq!(*seen.borrow(), vec![1, 2, 3, WATCH_STATUS_JUMPING]);
    }

    #[test]
    fn shim_watch_fast_fails_on_gave_up_mem_accept_0x9() {
        let statuses = [1u64, WATCH_STATUS_ERROR];
        let idx = Cell::new(0usize);
        let now = Cell::new(Duration::ZERO);

        let outcome = poll_shim_handoff(
            SHIM_WATCH_TIMEOUT,
            SHIM_WATCH_POLL_INTERVAL,
            || {
                let i = idx.get();
                let s = statuses[i.min(statuses.len() - 1)];
                idx.set(i + 1);
                s
            },
            || RM_ERROR_MAP_FAILED,
            || "the resource manager refused MEM_ACCEPT".to_string(),
            |_| {},
            || now.get(),
            |d| now.set(now.get() + d),
        );

        assert_eq!(
            outcome,
            ShimOutcome::GaveUp {
                error: RM_ERROR_MAP_FAILED,
                msg: "the resource manager refused MEM_ACCEPT".to_string(),
            }
        );
        assert!(now.get() < Duration::from_millis(100));
        let line = format_shim_failure(&outcome).expect("fatal error line expected");
        assert!(line.starts_with(SHIM_MEM_ACCEPT_FRAGMENTED_ERROR));
        assert!(line.contains("0x9"));
        assert!(!line.contains('\n'));
    }

    #[test]
    fn shim_watch_fast_fails_on_10s_timeout_silent_and_stalled() {
        // Case 1: shim never wrote anything (status stays 0).
        let now = Cell::new(Duration::ZERO);
        let silent = poll_shim_handoff(
            SHIM_WATCH_TIMEOUT,
            SHIM_WATCH_POLL_INTERVAL,
            || 0,
            || 0,
            String::new,
            |_| {},
            || now.get(),
            |d| now.set(now.get() + d),
        );
        assert_eq!(silent, ShimOutcome::TimedOut { last_status: 0 });
        assert_eq!(now.get(), SHIM_WATCH_TIMEOUT);
        let line = format_shim_failure(&silent).expect("timeout error line expected");
        assert!(line.starts_with(SHIM_TIMEOUT_ERROR));
        assert!(line.contains("0x0"));
        assert!(!line.contains('\n'));

        // Case 2: shim wrote SHIM_STATUS_RUNNING (1) then hung before JUMPING.
        let now2 = Cell::new(Duration::ZERO);
        let stalled = poll_shim_handoff(
            SHIM_WATCH_TIMEOUT,
            SHIM_WATCH_POLL_INTERVAL,
            || 1,
            || 0,
            String::new,
            |_| {},
            || now2.get(),
            |d| now2.set(now2.get() + d),
        );
        assert_eq!(stalled, ShimOutcome::TimedOut { last_status: 1 });
        assert_eq!(now2.get(), SHIM_WATCH_TIMEOUT);
        let line2 = format_shim_failure(&stalled).expect("stalled timeout error line expected");
        assert!(line2.starts_with(SHIM_TIMEOUT_ERROR));
        assert!(line2.contains("0x1"));
    }

    #[test]
    fn defrag_respects_eligible_chunks_cap() {
        // Reserve pool capped 2 MiB collapse to first 200 chunks; tail 320 chunks stay 4 KiB.
        let mut need_small = vec![false; 520];
        for slot in need_small.iter_mut().skip(200) {
            *slot = true;
        }
        let touched = RefCell::new(Vec::new());

        let out = run_iterative_defrag(
            &mut need_small,
            200,
            DEFRAG_NEED_SMALL_THRESHOLD,
            DEFRAG_MAX_ROUNDS,
            DEFRAG_MAX_DURATION,
            |ci| touched.borrow_mut().push(ci),
            |_| panic!("compact should not run when no eligible chunks are fragmented"),
            |ci| {
                touched.borrow_mut().push(ci);
                true
            },
            || Duration::ZERO,
        );

        assert_eq!(out.initial_need_small, 320);
        assert_eq!(out.final_need_small, 320);
        assert_eq!(out.rounds, 0);
        assert_eq!(out.stop_reason, DefragStopReason::NoProgress);
        assert!(touched.borrow().is_empty());
    }

    #[test]
    fn shim_failure_messages_cover_generic_and_avoid_pin_retry_trigger() {
        let cases = [
            ShimOutcome::GaveUp {
                error: RM_ERROR_MAP_FAILED,
                msg: "the resource manager refused MEM_ACCEPT".to_string(),
            },
            ShimOutcome::GaveUp {
                error: 0,
                msg: "MEM_ACCEPT never got a reply".to_string(),
            },
            ShimOutcome::GaveUp {
                error: 0x3,
                msg: "could not point /memory at the window".to_string(),
            },
            ShimOutcome::TimedOut { last_status: 0 },
            ShimOutcome::TimedOut { last_status: 2 },
        ];

        for outcome in &cases {
            let line = format_shim_failure(outcome).expect("fatal line expected");
            assert!(!line.contains('\n'), "error must be single-line: {line}");
            assert!(
                !(line.contains("GH-PIN[") && line.contains("cannot be long-term pinned")),
                "error must not trigger daemon's silent GH-PIN retry: {line}"
            );
        }

        let generic = format_shim_failure(&cases[2]).unwrap();
        assert_eq!(
            generic,
            "GH-SHIM: gave up: could not point /memory at the window (error 0x3)"
        );
    }
}
