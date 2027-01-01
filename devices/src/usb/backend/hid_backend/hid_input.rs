// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright DroidVM contributors
// Additional permissions apply; see ADDITIONAL-PERMISSIONS in the repository root.

//! The mux: evdev events of any number of sources in, the reports of one keyboard, one absolute
//! pointer and one relative mouse out.

use std::collections::VecDeque;

use linux_input_sys::constants::*;
use linux_input_sys::virtio_input_event;

use super::descriptors::KEYBOARD_INTERFACE;
use super::descriptors::MOUSE_INTERFACE;
use super::descriptors::NUM_INTERFACES;
use super::descriptors::REPORT_CONSUMER;
use super::descriptors::REPORT_MOUSE;
use super::descriptors::TABLET_INTERFACE;
use super::descriptors::TABLET_MAX;
use super::keymap::hid_key;
use super::keymap::HidKey;
use super::keymap::FIRST_MODIFIER;
use super::HidSourceKind;

/// Keys a boot keyboard's report has room for besides the modifiers.
const MAX_KEYS: usize = 6;
/// What every key slot says when more than that are down.
const ERROR_ROLL_OVER: u8 = 0x01;
/// Reports kept for a guest that is not reading them. Past it the oldest go: each one is the whole
/// state of its device, so the guest still ends up with what is really held.
const MAX_QUEUED: usize = 256;

type KeyboardReport = [u8; 2 + MAX_KEYS];

/// What one source holds down, kept apart so that one source letting go of a key or a button does
/// not let go of another's.
#[derive(Default)]
struct SourceState {
    /// Keyboard page usages, in the order they went down.
    keys: Vec<u8>,
    /// Consumer page usages, in the order they went down.
    media: Vec<u16>,
    buttons: u8,
    /// Motion of the frame that is still open.
    moved: bool,
    dx: i32,
    dy: i32,
    wheel: i32,
    pan: i32,
}

/// One frame of a pointer. `x` and `y` are a position on the tablet, a distance on the mouse.
#[derive(Copy, Clone, Debug, Default)]
struct PointerFrame {
    buttons: u8,
    x: i32,
    y: i32,
    wheel: i32,
    pan: i32,
    /// Nothing but motion since the frame before it, so what comes next may be merged into it. A
    /// frame that changes a button is not: the button changed where the pointer was then.
    motion_only: bool,
}

/// Takes what fits in -max..=max out of `value`, leaving the rest for the next report.
fn take(value: &mut i32, max: i32) -> i32 {
    let taken = (*value).clamp(-max, max);
    *value -= taken;
    taken
}

pub struct HidInput {
    kinds: Vec<HidSourceKind>,
    sources: Vec<SourceState>,
    /// Whether the guest has configured the device; nothing is queued for one that has not.
    configured: bool,
    /// The absolute pointer's position, whichever source it last came from.
    position: (i32, i32),

    keyboard: VecDeque<KeyboardReport>,
    media: VecDeque<u16>,
    tablet: VecDeque<PointerFrame>,
    mouse: VecDeque<PointerFrame>,
    /// The last of each that was queued, or what the guest assumes before the first.
    last_keyboard: KeyboardReport,
    last_media: u16,
    last_tablet_buttons: u8,
    last_mouse_buttons: u8,
}

impl HidInput {
    pub fn new(kinds: Vec<HidSourceKind>) -> Self {
        HidInput {
            sources: kinds.iter().map(|_| SourceState::default()).collect(),
            kinds,
            configured: false,
            position: (0, 0),
            keyboard: VecDeque::new(),
            media: VecDeque::new(),
            tablet: VecDeque::new(),
            mouse: VecDeque::new(),
            last_keyboard: Default::default(),
            last_media: 0,
            last_tablet_buttons: 0,
            last_mouse_buttons: 0,
        }
    }

    /// The guest configured the device, or it was reset: nothing said before counts any more. A
    /// key already held is reported again, since its release will be.
    pub fn set_configured(&mut self, configured: bool) {
        self.keyboard.clear();
        self.media.clear();
        self.tablet.clear();
        self.mouse.clear();
        self.last_keyboard = Default::default();
        self.last_media = 0;
        self.last_tablet_buttons = 0;
        self.last_mouse_buttons = 0;
        self.configured = configured;
        self.queue_keyboard();
    }

    /// One event of `source`. Reports are made when its frame ends, at the SYN_REPORT.
    pub fn handle_event(&mut self, source: usize, event: &virtio_input_event) {
        let kind = self.kinds[source];
        let state = &mut self.sources[source];
        let code = event.code.to_native();
        let value = event.value.to_native();
        match (event.type_.to_native(), code) {
            (EV_SYN, SYN_REPORT) => self.end_frame(source),
            // The guest repeats keys for itself.
            (EV_KEY, _) if value == 2 => {}
            (EV_KEY, _) => match hid_key(code) {
                Some(HidKey::Keyboard(usage)) => set_held(&mut state.keys, usage, value != 0),
                Some(HidKey::Consumer(usage)) => set_held(&mut state.media, usage, value != 0),
                Some(HidKey::Button(bit)) if value != 0 => state.buttons |= bit,
                Some(HidKey::Button(bit)) => state.buttons &= !bit,
                None => {}
            },
            (EV_REL, REL_X) => {
                state.dx = state.dx.saturating_add(value);
                state.moved = true;
            }
            (EV_REL, REL_Y) => {
                state.dy = state.dy.saturating_add(value);
                state.moved = true;
            }
            (EV_REL, REL_WHEEL) => {
                state.wheel = state.wheel.saturating_add(value);
                state.moved = true;
            }
            (EV_REL, REL_HWHEEL) => {
                state.pan = state.pan.saturating_add(value);
                state.moved = true;
            }
            (EV_ABS, ABS_X) => {
                if let HidSourceKind::AbsoluteMouse { width, .. } = kind {
                    self.position.0 = scale(value, width);
                    state.moved = true;
                }
            }
            (EV_ABS, ABS_Y) => {
                if let HidSourceKind::AbsoluteMouse { height, .. } = kind {
                    self.position.1 = scale(value, height);
                    state.moved = true;
                }
            }
            _ => {}
        }
    }

    /// `source` is gone, and lets go of all it held.
    pub fn release(&mut self, source: usize) {
        self.sources[source] = SourceState::default();
        self.end_frame(source);
    }

    fn end_frame(&mut self, source: usize) {
        self.queue_keyboard();
        let state = &mut self.sources[source];
        let moved = std::mem::take(&mut state.moved);
        let motion = PointerFrame {
            x: std::mem::take(&mut state.dx),
            y: std::mem::take(&mut state.dy),
            wheel: std::mem::take(&mut state.wheel),
            pan: std::mem::take(&mut state.pan),
            ..Default::default()
        };
        match self.kinds[source] {
            HidSourceKind::AbsoluteMouse { .. } => {
                let buttons = self.buttons(|kind| !matches!(kind, HidSourceKind::RelativeMouse));
                let frame = PointerFrame {
                    buttons,
                    x: self.position.0,
                    y: self.position.1,
                    motion_only: buttons == self.last_tablet_buttons,
                    ..motion
                };
                if !self.configured || (frame.motion_only && !moved) {
                    return;
                }
                self.last_tablet_buttons = buttons;
                if let Some(last) = mergeable(&mut self.tablet, &frame) {
                    last.x = frame.x;
                    last.y = frame.y;
                    last.wheel = last.wheel.saturating_add(frame.wheel);
                    last.pan = last.pan.saturating_add(frame.pan);
                } else {
                    push(&mut self.tablet, frame);
                }
            }
            HidSourceKind::RelativeMouse => {
                let buttons = self.buttons(|kind| matches!(kind, HidSourceKind::RelativeMouse));
                let frame = PointerFrame {
                    buttons,
                    motion_only: buttons == self.last_mouse_buttons,
                    ..motion
                };
                if !self.configured || (frame.motion_only && !moved) {
                    return;
                }
                self.last_mouse_buttons = buttons;
                if let Some(last) = mergeable(&mut self.mouse, &frame) {
                    last.x = last.x.saturating_add(frame.x);
                    last.y = last.y.saturating_add(frame.y);
                    last.wheel = last.wheel.saturating_add(frame.wheel);
                    last.pan = last.pan.saturating_add(frame.pan);
                } else {
                    push(&mut self.mouse, frame);
                }
            }
            HidSourceKind::Keyboard => {}
        }
    }

    /// The buttons held on the sources `of` picks.
    fn buttons(&self, of: impl Fn(&HidSourceKind) -> bool) -> u8 {
        self.kinds
            .iter()
            .zip(&self.sources)
            .filter(|(kind, _)| of(kind))
            .fold(0, |buttons, (_, state)| buttons | state.buttons)
    }

    fn keyboard_state(&self) -> KeyboardReport {
        let mut report = KeyboardReport::default();
        let mut keys = Vec::new();
        for &usage in self.sources.iter().flat_map(|s| &s.keys) {
            if usage >= FIRST_MODIFIER {
                report[0] |= 1 << (usage - FIRST_MODIFIER);
            } else if !keys.contains(&usage) {
                keys.push(usage);
            }
        }
        if keys.len() > MAX_KEYS {
            report[2..].fill(ERROR_ROLL_OVER);
        } else {
            report[2..2 + keys.len()].copy_from_slice(&keys);
        }
        report
    }

    /// Queues the keyboard's and the media keys' state, if they are not what the guest has.
    fn queue_keyboard(&mut self) {
        if !self.configured {
            return;
        }
        let keyboard = self.keyboard_state();
        if keyboard != self.last_keyboard {
            self.last_keyboard = keyboard;
            push(&mut self.keyboard, keyboard);
        }
        let media = self
            .sources
            .iter()
            .find_map(|s| s.media.last().copied())
            .unwrap_or(0);
        if media != self.last_media {
            self.last_media = media;
            push(&mut self.media, media);
        }
    }

    pub fn has_report(&self, interface: usize) -> bool {
        match interface {
            KEYBOARD_INTERFACE => !self.keyboard.is_empty(),
            TABLET_INTERFACE => !self.tablet.is_empty(),
            _ => !self.media.is_empty() || !self.mouse.is_empty(),
        }
    }

    /// The next report for `interface`'s endpoint.
    pub fn next_report(&mut self, interface: usize) -> Option<Vec<u8>> {
        match interface {
            KEYBOARD_INTERFACE => self.keyboard.pop_front().map(|r| r.to_vec()),
            TABLET_INTERFACE => {
                let frame = self.tablet.front_mut()?;
                let report = tablet_report(frame);
                if (frame.wheel, frame.pan) == (0, 0) {
                    self.tablet.pop_front();
                }
                Some(report)
            }
            _ => {
                if let Some(media) = self.media.pop_front() {
                    return Some(media_report(media));
                }
                let frame = self.mouse.front_mut()?;
                let report = mouse_report(frame);
                if (frame.x, frame.y, frame.wheel, frame.pan) == (0, 0, 0, 0) {
                    self.mouse.pop_front();
                }
                Some(report)
            }
        }
    }

    /// What `interface` would report if asked now (GET_REPORT), or None for a report it lacks.
    pub fn current_report(&self, interface: usize, report_id: u8) -> Option<Vec<u8>> {
        let mut frame = PointerFrame {
            x: self.position.0,
            y: self.position.1,
            buttons: self.last_tablet_buttons,
            ..Default::default()
        };
        match (interface, report_id) {
            (KEYBOARD_INTERFACE, 0) => Some(self.keyboard_state().to_vec()),
            (TABLET_INTERFACE, 0) => Some(tablet_report(&mut frame)),
            (MOUSE_INTERFACE, REPORT_MOUSE) => Some(mouse_report(&mut PointerFrame {
                buttons: self.last_mouse_buttons,
                ..Default::default()
            })),
            (MOUSE_INTERFACE, REPORT_CONSUMER) => Some(media_report(self.last_media)),
            _ => None,
        }
    }
}

const _: () = assert!(NUM_INTERFACES == 3);

fn set_held<T: PartialEq>(held: &mut Vec<T>, usage: T, down: bool) {
    held.retain(|h| *h != usage);
    if down {
        held.push(usage);
    }
}

/// `value` of 0..=max on the tablet's own axis.
fn scale(value: i32, max: u32) -> i32 {
    let max = i64::from(max.max(1));
    (i64::from(value).clamp(0, max) * i64::from(TABLET_MAX) / max) as i32
}

fn push<T>(queue: &mut VecDeque<T>, report: T) {
    if queue.len() == MAX_QUEUED {
        queue.pop_front();
    }
    queue.push_back(report);
}

/// The queued frame that `frame` can be added to: the last one, when both are motion alone.
fn mergeable<'a>(
    queue: &'a mut VecDeque<PointerFrame>,
    frame: &PointerFrame,
) -> Option<&'a mut PointerFrame> {
    queue
        .back_mut()
        .filter(|last| last.motion_only && frame.motion_only)
}

fn tablet_report(frame: &mut PointerFrame) -> Vec<u8> {
    let mut report = vec![frame.buttons];
    report.extend((frame.x as u16).to_le_bytes());
    report.extend((frame.y as u16).to_le_bytes());
    report.push(take(&mut frame.wheel, 127) as i8 as u8);
    report.push(take(&mut frame.pan, 127) as i8 as u8);
    report
}

fn mouse_report(frame: &mut PointerFrame) -> Vec<u8> {
    let mut report = vec![REPORT_MOUSE, frame.buttons];
    report.extend((take(&mut frame.x, 32767) as i16).to_le_bytes());
    report.extend((take(&mut frame.y, 32767) as i16).to_le_bytes());
    report.push(take(&mut frame.wheel, 127) as i8 as u8);
    report.push(take(&mut frame.pan, 127) as i8 as u8);
    report
}

fn media_report(usage: u16) -> Vec<u8> {
    let [low, high] = usage.to_le_bytes();
    vec![REPORT_CONSUMER, low, high]
}

#[cfg(test)]
mod tests {
    use super::*;

    const KEYBOARD_A: usize = 0;
    const KEYBOARD_B: usize = 1;
    const TABLET_A: usize = 2;
    const TABLET_B: usize = 3;
    const MOUSE: usize = 4;

    /// Two screens' keyboards and tablets and the VM's mouse, on a configured device.
    fn input() -> HidInput {
        let mut input = HidInput::new(vec![
            HidSourceKind::Keyboard,
            HidSourceKind::Keyboard,
            HidSourceKind::AbsoluteMouse {
                width: 0x7fff,
                height: 0x7fff,
            },
            HidSourceKind::AbsoluteMouse {
                width: 100,
                height: 200,
            },
            HidSourceKind::RelativeMouse,
        ]);
        input.set_configured(true);
        input
    }

    fn frame(input: &mut HidInput, source: usize, events: &[virtio_input_event]) {
        for event in events {
            input.handle_event(source, event);
        }
        input.handle_event(source, &virtio_input_event::syn());
    }

    fn key(input: &mut HidInput, source: usize, code: u16, down: bool) {
        frame(input, source, &[virtio_input_event::key(code, down, false)]);
    }

    fn drain(input: &mut HidInput, interface: usize) -> Vec<Vec<u8>> {
        std::iter::from_fn(|| input.next_report(interface)).collect()
    }

    #[test]
    fn a_key_press_and_release_are_two_reports() {
        let mut input = input();
        key(&mut input, KEYBOARD_A, KEY_A, true);
        frame(
            &mut input,
            KEYBOARD_A,
            &[virtio_input_event::key(KEY_A, true, true)],
        );
        key(&mut input, KEYBOARD_A, KEY_A, false);
        assert_eq!(
            drain(&mut input, KEYBOARD_INTERFACE),
            [[0, 0, 4, 0, 0, 0, 0, 0], [0; 8]]
        );
    }

    #[test]
    fn keyboards_are_one_keyboard() {
        let mut input = input();
        key(&mut input, KEYBOARD_A, KEY_LEFTSHIFT, true);
        key(&mut input, KEYBOARD_B, KEY_Z, true);
        // Held on both: it is up when both have let go.
        key(&mut input, KEYBOARD_A, KEY_Z, true);
        key(&mut input, KEYBOARD_B, KEY_Z, false);
        key(&mut input, KEYBOARD_A, KEY_Z, false);
        assert_eq!(
            drain(&mut input, KEYBOARD_INTERFACE),
            [
                [2, 0, 0, 0, 0, 0, 0, 0],
                [2, 0, 0x1d, 0, 0, 0, 0, 0],
                [2, 0, 0, 0, 0, 0, 0, 0]
            ]
        );
    }

    #[test]
    fn more_than_six_keys_roll_over() {
        let mut input = input();
        for code in KEY_1..=KEY_7 {
            key(&mut input, KEYBOARD_A, code, true);
        }
        key(&mut input, KEYBOARD_A, KEY_1, false);
        let reports = drain(&mut input, KEYBOARD_INTERFACE);
        assert_eq!(reports[5], [0, 0, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23]);
        assert_eq!(reports[6], [0, 0, 1, 1, 1, 1, 1, 1]);
        assert_eq!(reports[7], [0, 0, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24]);
    }

    #[test]
    fn media_keys_go_to_the_consumer_report() {
        let mut input = input();
        key(&mut input, KEYBOARD_A, KEY_VOLUMEUP, true);
        key(&mut input, KEYBOARD_A, KEY_VOLUMEUP, false);
        assert!(!input.has_report(KEYBOARD_INTERFACE));
        assert_eq!(
            drain(&mut input, MOUSE_INTERFACE),
            [[REPORT_CONSUMER, 0xe9, 0], [REPORT_CONSUMER, 0, 0]]
        );
    }

    #[test]
    fn motion_merges_but_not_across_a_button() {
        let mut input = input();
        let to = |x, y| {
            [
                virtio_input_event::absolute_x(x),
                virtio_input_event::absolute_y(y),
            ]
        };
        frame(&mut input, TABLET_A, &to(1, 1));
        frame(&mut input, TABLET_A, &to(2, 2));
        key(&mut input, TABLET_A, BTN_LEFT, true);
        frame(&mut input, TABLET_A, &to(3, 3));
        frame(&mut input, TABLET_A, &to(0x1234, 4));
        key(&mut input, TABLET_A, BTN_LEFT, false);
        assert_eq!(
            drain(&mut input, TABLET_INTERFACE),
            [
                [0, 2, 0, 2, 0, 0, 0],
                [1, 2, 0, 2, 0, 0, 0],
                [1, 0x34, 0x12, 4, 0, 0, 0],
                [0, 0x34, 0x12, 4, 0, 0, 0]
            ]
        );
    }

    #[test]
    fn a_tablet_is_scaled_to_the_axis_and_clamped() {
        let mut input = input();
        frame(
            &mut input,
            TABLET_B,
            &[
                virtio_input_event::absolute_x(50),
                virtio_input_event::absolute_y(1000),
            ],
        );
        assert_eq!(
            drain(&mut input, TABLET_INTERFACE),
            [[0, 0xff, 0x3f, 0xff, 0x7f, 0, 0]]
        );
    }

    #[test]
    fn buttons_of_two_tablets_are_held_apart() {
        let mut input = input();
        key(&mut input, TABLET_A, BTN_LEFT, true);
        key(&mut input, TABLET_B, BTN_RIGHT, true);
        input.release(TABLET_B);
        key(&mut input, TABLET_A, BTN_LEFT, false);
        let buttons: Vec<u8> = drain(&mut input, TABLET_INTERFACE)
            .iter()
            .map(|r| r[0])
            .collect();
        assert_eq!(buttons, [1, 3, 1, 0]);
        // The relative mouse is a device of its own.
        assert!(!input.has_report(MOUSE_INTERFACE));
    }

    #[test]
    fn relative_motion_adds_up_and_splits_what_does_not_fit() {
        let mut input = input();
        for _ in 0..2 {
            frame(
                &mut input,
                MOUSE,
                &[
                    virtio_input_event::relative_x(20000),
                    virtio_input_event::relative_y(-1),
                    virtio_input_event::wheel(-100),
                ],
            );
        }
        assert_eq!(
            drain(&mut input, MOUSE_INTERFACE),
            [
                [REPORT_MOUSE, 0, 0xff, 0x7f, 0xfe, 0xff, 0x81, 0],
                [REPORT_MOUSE, 0, 0x41, 0x1c, 0, 0, 0xb7, 0]
            ]
        );
    }

    #[test]
    fn nothing_is_queued_until_configured_and_held_keys_are_reported_then() {
        let mut input = input();
        input.set_configured(false);
        key(&mut input, KEYBOARD_A, KEY_ENTER, true);
        frame(&mut input, TABLET_A, &[virtio_input_event::absolute_x(5)]);
        assert!((0..NUM_INTERFACES).all(|i| !input.has_report(i)));
        input.set_configured(true);
        assert_eq!(
            drain(&mut input, KEYBOARD_INTERFACE),
            [[0, 0, 0x28, 0, 0, 0, 0, 0]]
        );
    }

    #[test]
    fn an_unread_queue_ends_in_the_latest_state() {
        let mut input = input();
        for _ in 0..MAX_QUEUED {
            key(&mut input, KEYBOARD_A, KEY_A, true);
            key(&mut input, KEYBOARD_A, KEY_A, false);
        }
        let reports = drain(&mut input, KEYBOARD_INTERFACE);
        assert_eq!(reports.len(), MAX_QUEUED);
        assert_eq!(reports.last().unwrap(), &[0; 8]);
    }

    #[test]
    fn a_source_that_goes_away_lets_go() {
        let mut input = input();
        key(&mut input, KEYBOARD_A, KEY_LEFTCTRL, true);
        input.release(KEYBOARD_A);
        assert_eq!(
            drain(&mut input, KEYBOARD_INTERFACE),
            [[1, 0, 0, 0, 0, 0, 0, 0], [0; 8]]
        );
    }
}
