// Copyright 2024 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

pub mod device_table;

#[cfg(feature = "libaaudio_stub")]
mod libaaudio_stub;

use std::os::raw::c_void;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::sync::Condvar;
use std::sync::Mutex;
use std::time::Duration;
use std::time::Instant;

use async_trait::async_trait;
use audio_streams::capture::AsyncCaptureBuffer;
use audio_streams::capture::AsyncCaptureBufferStream;
use audio_streams::capture::CaptureBuffer;
use audio_streams::capture::CaptureBufferStream;
use audio_streams::AsyncBufferCommit;
use audio_streams::AsyncPlaybackBuffer;
use audio_streams::AsyncPlaybackBufferStream;
use audio_streams::AudioStreamsExecutor;
use audio_streams::BoxError;
use audio_streams::BufferCommit;
use audio_streams::NoopStreamControl;
use audio_streams::PlaybackBuffer;
use audio_streams::PlaybackBufferStream;
use audio_streams::SampleFormat;
use audio_streams::StreamControl;
use audio_streams::StreamEffect;
use audio_streams::StreamSource;
use audio_streams::StreamSourceGenerator;
use std::path::Path;

use base::error;
use base::warn;
use thiserror::Error;

#[derive(Clone, Copy)]
enum AndroidAudioStreamDirection {
    Input = 1,
    Output = 0,
}

#[derive(Error, Debug)]
pub enum AAudioError {
    #[error("Failed to create stream builder")]
    StreamBuilderCreation,
    #[error("Failed to open stream")]
    StreamOpen,
    #[error("Failed to start stream")]
    StreamStart,
    #[error("Failed to delete stream builder")]
    StreamBuilderDelete,
}

// Opaque blob
#[repr(C)]
struct AAudioStream {
    _data: [u8; 0],
    _marker: core::marker::PhantomData<(*mut u8, core::marker::PhantomPinned)>,
}

// Opaque blob
#[repr(C)]
struct AAudioStreamBuilder {
    _data: [u8; 0],
    _marker: core::marker::PhantomData<(*mut u8, core::marker::PhantomPinned)>,
}

type AaudioFormatT = i32;
type AaudioResultT = i32;
const AAUDIO_OK: AaudioResultT = 0;

// aaudio_format_t, as the NDK header numbers them. Written out rather than derived from the
// SampleFormat discriminant: those two happen to agree on 16-bit and on nothing else, so casting
// one to the other described S32 as 24-bit-packed and S24 as float -- a frame size the stream
// does not have, which is silence or noise rather than an error.
const AAUDIO_FORMAT_UNSPECIFIED: AaudioFormatT = 0;
/// `AAUDIO_UNSPECIFIED`, which is what the rate and channel-count setters take to mean "you
/// choose". Distinct from the format constant of the same name only in type.
const AAUDIO_UNSPECIFIED_VALUE: i32 = 0;
const AAUDIO_FORMAT_PCM_I16: AaudioFormatT = 1;
const AAUDIO_FORMAT_PCM_FLOAT: AaudioFormatT = 2;
const AAUDIO_FORMAT_PCM_I32: AaudioFormatT = 4;
/// `AAUDIO_PERFORMANCE_MODE_LOW_LATENCY`. Without it an output stream is a normal AudioFlinger
/// track, mixed by the normal mixer behind a buffer of its own: 68 ms reported on the phone,
/// against the fast mixer's 21. Asking is not enough on its own: a stream fed by blocking writes
/// is refused the fast mixer ("AUDIO_OUTPUT_FLAG_FAST denied by client ... TRANSFER_SYNC") and
/// lands on the deep-buffer output instead, 168 ms. Hence the data callback.
const AAUDIO_PERFORMANCE_MODE_LOW_LATENCY: i32 = 12;
const AAUDIO_CALLBACK_RESULT_CONTINUE: i32 = 0;
/// Guest periods the output ring holds. The ring is what paces an output stream: periods are
/// taken from the guest as fast as it has room, so what the guest queued ahead (40 ms for the
/// macOS driver) moves here, where it covers a stall of this side as well as one of the guest's.
/// More room than that costs nothing, the latency being whatever the guest queued.
const OUTPUT_RING_PERIODS: usize = 8;

/// Where the guest's periods wait for the endpoint's data callback. The callback runs on the
/// platform's real-time thread and takes what it asks for; what is not there yet is silence.
struct OutputRing {
    state: Mutex<RingState>,
    /// Signalled by the callback as it makes room.
    space: Condvar,
    /// Set by the error callback: the endpoint is gone, and the stream may not be closed from
    /// inside the callback, so the next period does it.
    lost: AtomicBool,
}

struct RingState {
    data: std::collections::VecDeque<u8>,
    capacity: usize,
    frame_size: usize,
    /// Bytes of silence the callback played for want of data since the stream was first fed.
    /// The audio they stood in for is still on its way, and playing it would put the sound that
    /// much further behind the picture for good -- so that much is dropped as it arrives.
    debt: usize,
    /// Fed at least once since the stream started: the wait for the first period is not a gap.
    primed: bool,
    /// Frames the endpoint takes at a time ([`OutputRing::fit_burst`]); 0 until it is known.
    burst: usize,
    period_frames: usize,
    buffering: bool,
}

impl OutputRing {
    fn new(capacity: usize, frame_size: usize) -> Self {
        OutputRing {
            state: Mutex::new(RingState {
                data: std::collections::VecDeque::with_capacity(capacity),
                capacity,
                frame_size,
                debt: 0,
                primed: false,
                burst: 0,
                period_frames: capacity / frame_size.max(1) / OUTPUT_RING_PERIODS,
                buffering: true,
            }),
            space: Condvar::new(),
            lost: AtomicBool::new(false),
        }
    }

    /// Empties the ring for a fresh stream.
    fn reset(&self) {
        let mut state = self.state.lock().unwrap();
        state.data.clear();
        state.debt = 0;
        state.primed = false;
        state.buffering = true;
        self.lost.store(false, Ordering::Relaxed);
    }

    /// The endpoint takes `burst_frames` at a time, as it said once opened. On the fast mixer a
    /// burst is a guest period or less and the ring's eight periods are room to spare. Anywhere
    /// else -- a stream refused the fast mixer, or one opened for power saving on the deep-buffer
    /// output, 1922 frames on the phone -- one burst is the whole ring or more: the callback then
    /// empties it and plays silence for the rest, and the guest's periods find no room for a
    /// burst's time, longer than they wait, and are dropped. So the ring holds three bursts at
    /// least, and a period waits as long as two bursts take ([`Self::burst_frames`]).
    fn fit_burst(&self, burst_frames: usize) -> usize {
        let mut state = self.state.lock().unwrap();
        state.burst = burst_frames;
        let frame_size = state.frame_size.max(1);
        state.capacity = state.capacity.max(burst_frames * 3 * frame_size);
        state.capacity / frame_size
    }

    /// Frames the endpoint takes at a time; 0 until the stream has said.
    fn burst_frames(&self) -> usize {
        self.state.lock().unwrap().burst
    }

    /// How long until the endpoint has played enough to make room for `frames` more.
    fn wait_for_room(&self, frames: usize, frame_rate: u32) -> Duration {
        let state = self.state.lock().unwrap();
        let free = state.capacity.saturating_sub(state.data.len()) / state.frame_size.max(1);
        if free >= frames || frame_rate == 0 {
            return Duration::ZERO;
        }
        Duration::from_nanos((frames - free) as u64 * NANOS_PER_SEC as u64 / u64::from(frame_rate))
    }

    /// Queues `data`, waiting up to `timeout` for room. Returns how many bytes were taken,
    /// dropped ones (repaying the callback's debt) included.
    fn push(&self, data: &[u8], timeout: Duration) -> usize {
        let deadline = Instant::now() + timeout;
        let mut state = self.state.lock().unwrap();
        state.primed = true;
        let frame_size = state.frame_size.max(1);
        let repay = state.debt.min(data.len()) / frame_size * frame_size;
        state.debt -= repay;
        let mut taken = repay;
        while taken < data.len() {
            let room = state.capacity.saturating_sub(state.data.len());
            if room > 0 {
                let n = room.min(data.len() - taken);
                state.data.extend(&data[taken..taken + n]);
                taken += n;
                continue;
            }
            let now = Instant::now();
            if now >= deadline || self.lost.load(Ordering::Relaxed) {
                break;
            }
            state = self.space.wait_timeout(state, deadline - now).unwrap().0;
        }
        taken
    }
}

/// The output stream's data callback. `user` is the stream's [`OutputRing`], which outlives the
/// stream: it is held by the [`OpenParams`] the stream was opened with, and the stream is closed
/// (which waits for a running callback) before that is dropped.
extern "C" fn output_data_callback(
    _stream: *mut AAudioStream,
    user: *mut c_void,
    audio: *mut c_void,
    num_frames: i32,
) -> i32 {
    // SAFETY: see above.
    let ring = unsafe { &*(user as *const OutputRing) };
    let mut state = ring.state.lock().unwrap();
    let frame_size = state.frame_size;
    let want = num_frames.max(0) as usize * frame_size;
    // SAFETY: AAudio hands over a buffer of num_frames frames in the stream's format.
    let out = unsafe { std::slice::from_raw_parts_mut(audio as *mut u8, want) };
    let prime_bytes = if state.burst > state.period_frames {
        want.saturating_mul(2)
    } else {
        want.saturating_add(state.period_frames.saturating_mul(frame_size))
    }
    .min(state.capacity);
    // Wait until the ring holds a full callback plus reserve before playing, and
    // re-prime on an underrun instead of charging `debt` against future 1x real-time
    // periods (which locks the ring permanently below one callback burst).
    if state.buffering && state.data.len() < prime_bytes {
        out.fill(0);
        return AAUDIO_CALLBACK_RESULT_CONTINUE;
    }
    state.buffering = state.data.len() < want;
    let n = state.data.len().min(want);
    let (a, b) = state.data.as_slices();
    let from_a = a.len().min(n);
    out[..from_a].copy_from_slice(&a[..from_a]);
    out[from_a..n].copy_from_slice(&b[..n - from_a]);
    state.data.drain(..n);
    drop(state);
    out[n..].fill(0);
    ring.space.notify_one();
    AAUDIO_CALLBACK_RESULT_CONTINUE
}

extern "C" fn output_error_callback(_stream: *mut AAudioStream, user: *mut c_void, _error: i32) {
    // SAFETY: as for output_data_callback.
    let ring = unsafe { &*(user as *const OutputRing) };
    ring.lost.store(true, Ordering::Relaxed);
    ring.space.notify_one();
}

/// The AAudio format that carries this one byte for byte, or `None` when there is none.
///
/// U8 has no AAudio equivalent at all. Neither does virtio's S24, which is 24 significant bits in
/// a four-byte container: AAudio's only 24-bit format packs them into three bytes, so the two
/// describe different frame sizes and cannot be substituted for one another.
fn aaudio_format(format: SampleFormat) -> Option<AaudioFormatT> {
    match format {
        SampleFormat::S16LE => Some(AAUDIO_FORMAT_PCM_I16),
        SampleFormat::S32LE => Some(AAUDIO_FORMAT_PCM_I32),
        SampleFormat::F32LE => Some(AAUDIO_FORMAT_PCM_FLOAT),
        SampleFormat::U8 | SampleFormat::S24LE => None,
    }
}
const NANOS_PER_SEC: i64 = 1_000_000_000;
/// `AAUDIO_UNSPECIFIED`: let the platform pick the device (the AAudio default).
pub const AAUDIO_DEVICE_UNSPECIFIED: i32 = 0;

extern "C" {
    fn AAudio_createStreamBuilder(builder: *mut *mut AAudioStreamBuilder) -> AaudioResultT;
    fn AAudioStreamBuilder_delete(builder: *mut AAudioStreamBuilder) -> AaudioResultT;
    fn AAudioStreamBuilder_setBufferCapacityInFrames(
        builder: *mut AAudioStreamBuilder,
        num_frames: i32,
    );
    fn AAudioStreamBuilder_setDirection(builder: *mut AAudioStreamBuilder, direction: u32);
    fn AAudioStreamBuilder_setPerformanceMode(builder: *mut AAudioStreamBuilder, mode: i32);
    fn AAudioStreamBuilder_setDataCallback(
        builder: *mut AAudioStreamBuilder,
        callback: extern "C" fn(*mut AAudioStream, *mut c_void, *mut c_void, i32) -> i32,
        user: *mut c_void,
    );
    fn AAudioStreamBuilder_setErrorCallback(
        builder: *mut AAudioStreamBuilder,
        callback: extern "C" fn(*mut AAudioStream, *mut c_void, i32),
        user: *mut c_void,
    );
    fn AAudioStreamBuilder_setFormat(builder: *mut AAudioStreamBuilder, format: AaudioFormatT);
    fn AAudioStreamBuilder_setSampleRate(builder: *mut AAudioStreamBuilder, sample_rate: i32);
    fn AAudioStreamBuilder_setChannelCount(builder: *mut AAudioStreamBuilder, channel_count: i32);
    fn AAudioStreamBuilder_setDeviceId(builder: *mut AAudioStreamBuilder, device_id: i32);
    /// What an output stream is for. Decides routing when no device is named, and the volume
    /// stream and ducking rules either way.
    fn AAudioStreamBuilder_setUsage(builder: *mut AAudioStreamBuilder, usage: i32);
    /// What an output stream carries. The companion to usage: one says why, the other what.
    fn AAudioStreamBuilder_setContentType(builder: *mut AAudioStreamBuilder, content_type: i32);
    /// What an input stream is for. Decides which microphone the platform picks when none is
    /// named, and which processing -- echo cancellation, noise suppression -- is applied either
    /// way.
    fn AAudioStreamBuilder_setInputPreset(builder: *mut AAudioStreamBuilder, input_preset: i32);
    /// Which endpoint the platform actually gave us, which need not be the one asked for.
    fn AAudioStream_getDeviceId(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_getFormat(stream: *mut AAudioStream) -> AaudioFormatT;
    fn AAudioStream_getSampleRate(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_getChannelCount(stream: *mut AAudioStream) -> i32;
    fn AAudioStreamBuilder_openStream(
        builder: *mut AAudioStreamBuilder,
        stream: *mut *mut AAudioStream,
    ) -> AaudioResultT;
    fn AAudioStream_getBufferSizeInFrames(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_getPerformanceMode(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_getFramesPerBurst(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_requestStart(stream: *mut AAudioStream) -> AaudioResultT;
    fn AAudioStream_getState(stream: *mut AAudioStream) -> i32;
    fn AAudioStream_waitForStateChange(
        stream: *mut AAudioStream,
        input_state: i32,
        next_state: *mut i32,
        timeout_nanoseconds: i64,
    ) -> AaudioResultT;
    fn AAudioStream_read(
        stream: *mut AAudioStream,
        buffer: *mut c_void,
        num_frames: i32,
        timeout_nanoseconds: i64,
    ) -> AaudioResultT;
    fn AAudioStream_write(
        stream: *mut AAudioStream,
        buffer: *const c_void,
        num_frames: i32,
        timeout_nanoseconds: i64,
    ) -> AaudioResultT;
    fn AAudioStream_close(stream: *mut AAudioStream) -> AaudioResultT;
}

/// How long to wait before trying to open a departed endpoint again.
///
/// Short enough that plugging a headset back in is not a noticeable wait, long enough that an
/// endpoint which is simply gone costs almost nothing to keep asking about.
const RECONNECT_INTERVAL: Duration = Duration::from_millis(500);
const AAUDIO_STREAM_STATE_STARTING: i32 = 3;
const AAUDIO_STREAM_STATE_STARTED: i32 = 4;
const AAUDIO_STREAM_STATE_DISCONNECTED: i32 = 13;
/// Consecutive zero-progress write timeouts before treating the stream as wedged (e.g. an audio
/// route switch that halted the sink without returning an error code) and reopening it.
const MAX_CONSECUTIVE_STALLS: u32 = 3;

/// Everything needed to open the stream, kept so it can be opened again.
#[derive(Clone)]
struct OpenParams {
    num_channels: usize,
    format: SampleFormat,
    frame_rate: u32,
    buffer_size: usize,
    direction: AndroidAudioStreamDirection,
    /// The endpoint by name; see [`device_table`]. Empty means `device_id` is used instead.
    host_key: String,
    table_path: PathBuf,
    device_id: i32,
    /// For output: what the data callback plays from. None for input, which is still read.
    ring: Option<Arc<OutputRing>>,
}

/// The open AAudio stream, and what it takes to open it again.
///
/// A host endpoint can go away underneath a running stream -- a Bluetooth headset drops, a wired
/// one is unplugged -- and AAudio's answer is to fail every subsequent call on it. There is
/// nothing to tell the guest: virtio-snd has no message for "the thing behind this device is
/// gone", and a guest that was told would tear the endpoint down and take the application's
/// stream with it, which is a worse outcome than a gap in the audio.
///
/// So the guest's stream stays up and this side follows the hardware: play into nothing, record
/// silence, and keep trying to open the endpoint again by the name it was configured with. The
/// number that name resolves to changes across a reconnection, which is exactly why the name is
/// what was kept.
struct AAudioStreamPtr {
    // TODO: Use callback function to avoid possible thread preemption and glitches cause by
    // using AAudio APIs in different threads.
    /// Null while the endpoint is not there.
    stream_ptr: *mut AAudioStream,
    open: OpenParams,
    /// When it is next worth asking the platform for the endpoint again.
    retry_at: Instant,
    /// So the log says it once per outage rather than once per period.
    reported_lost: bool,
    /// Set while the guest has a started stream it is not feeding. The endpoint is let go and not
    /// taken again until there is something to put through it -- an idle stream is still a stream
    /// as far as the platform is concerned, and on the capture side that means the recording
    /// indicator stays lit for a guest that has stopped recording.
    idle: bool,
    /// Consecutive write periods that timed out with zero frames accepted.
    consecutive_stalls: u32,
}

impl AAudioStreamPtr {
    fn connected(&self) -> bool {
        !self.stream_ptr.is_null()
    }

    /// Checks whether the live AAudio stream is still active; if Android disconnected or stopped
    /// it (such as on wired/USB-C/Bluetooth headset plug or unplug), closes it and schedules a
    /// clean reconnect on the active route.
    fn check_connected(&mut self) -> bool {
        if self.stream_ptr.is_null() {
            return false;
        }
        // SAFETY: `stream_ptr` is non-null and owned by `self` until closed in `mark_lost`.
        let state = unsafe { AAudioStream_getState(self.stream_ptr) };
        if state != AAUDIO_STREAM_STATE_STARTING && state != AAUDIO_STREAM_STATE_STARTED {
            let reason = if state == AAUDIO_STREAM_STATE_DISCONNECTED {
                "disconnected"
            } else {
                "stream stopped"
            };
            self.mark_lost(reason);
            return false;
        }
        true
    }

    /// Closes the stream the platform has already taken away, so the next attempt starts clean.
    fn mark_lost(&mut self, reason: &str) {
        if !self.reported_lost {
            warn!(
                "host audio endpoint {} lost ({}); continuing in silence",
                if self.open.host_key.is_empty() {
                    "(platform routing)"
                } else {
                    &self.open.host_key
                },
                reason
            );
            self.reported_lost = true;
        }
        if !self.stream_ptr.is_null() {
            // SAFETY: the pointer came from AAudioStreamBuilder_openStream and is closed once.
            unsafe {
                AAudioStream_close(self.stream_ptr);
            }
            self.stream_ptr = std::ptr::null_mut();
        }
        self.consecutive_stalls = 0;
        self.retry_at = Instant::now() + RECONNECT_INTERVAL;
    }

    /// Opens the endpoint again if it is time to try. Cheap to call on every period.
    /// Lets the endpoint go, or allows it to be taken again. Idle is not an outage: it says
    /// nothing to the log and leaves no "lost" state behind, because nothing was lost.
    fn set_idle(&mut self, idle: bool) {
        if idle == self.idle {
            return;
        }
        self.idle = idle;
        if idle && !self.stream_ptr.is_null() {
            // SAFETY: the pointer came from AAudioStreamBuilder_openStream and is closed once.
            unsafe {
                AAudioStream_close(self.stream_ptr);
            }
            self.stream_ptr = std::ptr::null_mut();
        }
        if !idle {
            // Take it again at the next period rather than after the reconnect interval: there
            // is audio waiting, and nothing was wrong with the endpoint.
            self.retry_at = Instant::now();
        }
    }

    fn try_reconnect(&mut self) {
        if self.idle || self.connected() || Instant::now() < self.retry_at {
            return;
        }
        self.retry_at = Instant::now() + RECONNECT_INTERVAL;
        match open_aaudio_stream(&self.open) {
            Ok(ptr) => {
                self.stream_ptr = ptr;
                self.reported_lost = false;
                self.consecutive_stalls = 0;
                warn!(
                    "host audio endpoint {} is back",
                    if self.open.host_key.is_empty() {
                        "(platform routing)"
                    } else {
                        &self.open.host_key
                    }
                );
            }
            Err(_) => {
                // Expected while the endpoint is absent; mark_lost already said so once.
            }
        }
    }
}

/// `aaudio_usage_t`, as named in the configuration. Only the ones an ordinary application may
/// ask for: the rest exist but are refused without system privileges, and offering a choice that
/// cannot be honoured is worse than not offering it.
fn usage_from_name(name: &str) -> Option<i32> {
    Some(match name {
        "media" => 1,
        "voice_communication" => 2,
        "voice_communication_signalling" => 3,
        "alarm" => 4,
        "notification" => 5,
        "notification_ringtone" => 6,
        "notification_event" => 10,
        "assistance_accessibility" => 11,
        "assistance_navigation_guidance" => 12,
        "assistance_sonification" => 13,
        "game" => 14,
        "assistant" => 16,
        _ => return None,
    })
}

/// `aaudio_content_type_t`.
fn content_type_from_name(name: &str) -> Option<i32> {
    Some(match name {
        "speech" => 1,
        "music" => 2,
        "movie" => 3,
        "sonification" => 4,
        _ => return None,
    })
}

/// `aaudio_input_preset_t`. SYSTEM_HOTWORD and SYSTEM_ECHO_REFERENCE are deliberately absent:
/// they need system privileges, so naming them would only produce a stream that fails to open.
fn input_preset_from_name(name: &str) -> Option<i32> {
    Some(match name {
        "generic" => 1,
        "camcorder" => 5,
        "voice_recognition" => 6,
        "voice_communication" => 7,
        "unprocessed" => 9,
        "voice_performance" => 10,
        _ => return None,
    })
}

/// `aaudio_performance_mode_t`. The default when a key names none is POWER_SAVING: a VM's audio
/// is media far more often than it is an instrument, and the platform's own default (NONE) puts
/// an output on the primary mixer, which on a phone wakes every few milliseconds -- a guest
/// playing nothing but silence cost the host audio stack about a core that way. LOW_LATENCY is
/// there for what needs the fast path (games, live monitoring).
fn performance_mode_from_name(name: &str) -> Option<i32> {
    Some(match name {
        "none" => AAUDIO_PERFORMANCE_MODE_NONE,
        "power_saving" => AAUDIO_PERFORMANCE_MODE_POWER_SAVING,
        "low_latency" => AAUDIO_PERFORMANCE_MODE_LOW_LATENCY,
        _ => return None,
    })
}
const AAUDIO_PERFORMANCE_MODE_NONE: i32 = 10;
const AAUDIO_PERFORMANCE_MODE_POWER_SAVING: i32 = 11;

/// Applies one named attribute, saying so when the name is not one we know rather than quietly
/// leaving the platform's default in place: a setting that was typed and ignored is worse than
/// one that was never offered.
fn apply_attr(attrs: &str, name: &str, lookup: fn(&str) -> Option<i32>, set: impl FnOnce(i32)) {
    let Some(text) = device_table::attr(attrs, name) else {
        return;
    };
    match lookup(text) {
        Some(value) => set(value),
        None => warn!("host audio: {}={} is not a value this driver knows", name, text),
    }
}

/// Opens one AAudio stream for `open`, resolving the endpoint by name when it has one.
/// What an endpoint natively runs at, as opposed to what it will accept.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct NativeConfig {
    pub frame_rate: u32,
    pub num_channels: u8,
    pub format: SampleFormat,
}

/// Asks the endpoint what it runs at, by opening a stream that specifies nothing and reading
/// back what the platform chose.
///
/// This is the only authoritative answer available: `AudioDeviceInfo` reports the rates and
/// channel counts an endpoint will *accept*, which on a real device is a list, and a list does
/// not say which entry costs no conversion.
///
/// The stream is opened but never started, which is what keeps this from being a recording: an
/// open input stream raises no event in the platform's recording activity and no track in the
/// mixer, where starting one does both. Measured, because the difference decides whether probing
/// a microphone lights the indicator on the user's phone.
pub fn probe_native(table_path: &Path, host_key: &str, input: bool) -> Option<NativeConfig> {
    let device_id = device_table::resolve(table_path, host_key, input)
        .unwrap_or(AAUDIO_DEVICE_UNSPECIFIED);

    let mut builder: *mut AAudioStreamBuilder = std::ptr::null_mut();
    let mut stream_ptr: *mut AAudioStream = std::ptr::null_mut();
    // SAFETY: interfacing with the AAudio C API; the pointers are ours and checked.
    unsafe {
        if AAudio_createStreamBuilder(&mut builder) != AAUDIO_OK {
            return None;
        }
        AAudioStreamBuilder_setDirection(
            builder,
            if input {
                AndroidAudioStreamDirection::Input as u32
            } else {
                AndroidAudioStreamDirection::Output as u32
            },
        );
        AAudioStreamBuilder_setDeviceId(builder, device_id);
        // Everything else left unspecified on purpose: that is what makes the platform answer
        // with the endpoint's own configuration instead of converting to a request.
        AAudioStreamBuilder_setFormat(builder, AAUDIO_FORMAT_UNSPECIFIED);
        AAudioStreamBuilder_setSampleRate(builder, AAUDIO_UNSPECIFIED_VALUE);
        AAudioStreamBuilder_setChannelCount(builder, AAUDIO_UNSPECIFIED_VALUE);
        let opened = AAudioStreamBuilder_openStream(builder, &mut stream_ptr);
        AAudioStreamBuilder_delete(builder);
        if opened != AAUDIO_OK {
            warn!(
                "host audio endpoint {}: cannot be opened to ask what it runs at",
                host_key
            );
            return None;
        }

        let rate = AAudioStream_getSampleRate(stream_ptr);
        let channels = AAudioStream_getChannelCount(stream_ptr);
        let format = AAudioStream_getFormat(stream_ptr);
        AAudioStream_close(stream_ptr);

        let format = match format {
            AAUDIO_FORMAT_PCM_I16 => SampleFormat::S16LE,
            AAUDIO_FORMAT_PCM_I32 => SampleFormat::S32LE,
            AAUDIO_FORMAT_PCM_FLOAT => SampleFormat::F32LE,
            // A layout with no virtio equivalent. Saying nothing is better than naming a format
            // the guest would then be encouraged to pick.
            _ => return None,
        };
        if rate <= 0 || channels <= 0 || channels > u8::MAX as i32 {
            return None;
        }
        Some(NativeConfig {
            frame_rate: rate as u32,
            num_channels: channels as u8,
            format,
        })
    }
}

fn open_aaudio_stream(open: &OpenParams) -> Result<*mut AAudioStream, BoxError> {
    // Refused here rather than at the builder: a format with no AAudio equivalent would
    // otherwise be sent as whichever one happened to share its number.
    let format = match aaudio_format(open.format) {
        Some(f) => f,
        None => {
            error!(
                "host audio endpoint {}: {} has no AAudio equivalent",
                open.host_key, open.format
            );
            return Err(Box::new(AAudioError::StreamOpen));
        }
    };

    // Resolved per attempt, not once: the number an endpoint has changes every time it is
    // reconnected, and following it is the whole reason the name is carried.
    let device_id = if open.host_key.is_empty() {
        open.device_id
    } else {
        device_table::resolve(&open.table_path, &open.host_key, matches!(open.direction, AndroidAudioStreamDirection::Input))
            .unwrap_or(AAUDIO_DEVICE_UNSPECIFIED)
    };

    let mut stream_ptr: *mut AAudioStream = std::ptr::null_mut();
    let mut builder: *mut AAudioStreamBuilder = std::ptr::null_mut();
    // SAFETY:
    // Interfacing with the AAudio C API. Assumes correct linking
    // and `builder` and `stream_ptr` pointers are valid and properly initialized.
    unsafe {
        if AAudio_createStreamBuilder(&mut builder) != AAUDIO_OK {
            return Err(Box::new(AAudioError::StreamBuilderCreation));
        }
        AAudioStreamBuilder_setDirection(builder, open.direction as u32);
        AAudioStreamBuilder_setBufferCapacityInFrames(builder, open.buffer_size as i32 * 2);
        if let Some(ring) = &open.ring {
            let user = Arc::as_ptr(ring) as *mut c_void;
            AAudioStreamBuilder_setPerformanceMode(builder, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
            AAudioStreamBuilder_setDataCallback(builder, output_data_callback, user);
            AAudioStreamBuilder_setErrorCallback(builder, output_error_callback, user);
            // Before the stream starts, so the callback does not take a gap for a debt.
            ring.reset();
        }
        AAudioStreamBuilder_setFormat(builder, format);
        AAudioStreamBuilder_setSampleRate(builder, open.frame_rate as i32);
        AAudioStreamBuilder_setChannelCount(builder, open.num_channels as i32);
        // AAUDIO_UNSPECIFIED (0) keeps the platform's own routing; anything else pins the
        // stream to one host endpoint (a specific speaker, headset, mic, ...).
        AAudioStreamBuilder_setDeviceId(builder, device_id);
        // What the stream is for, which is a separate question from which endpoint it is on.
        // For input it decides the processing the platform applies -- echo cancellation, noise
        // suppression -- and for output the volume stream it belongs to; for either, it is what
        // chooses the endpoint when none was named.
        let (_, attrs) = device_table::split_key(&open.host_key);
        match open.direction {
            AndroidAudioStreamDirection::Input => {
                apply_attr(attrs, "preset", input_preset_from_name, |v| {
                    AAudioStreamBuilder_setInputPreset(builder, v)
                });
            }
            AndroidAudioStreamDirection::Output => {
                apply_attr(attrs, "usage", usage_from_name, |v| {
                    AAudioStreamBuilder_setUsage(builder, v)
                });
                apply_attr(attrs, "content", content_type_from_name, |v| {
                    AAudioStreamBuilder_setContentType(builder, v)
                });
            }
        }
        let mut mode = AAUDIO_PERFORMANCE_MODE_POWER_SAVING;
        apply_attr(attrs, "performance", performance_mode_from_name, |v| mode = v);
        AAudioStreamBuilder_setPerformanceMode(builder, mode);
        if AAudioStreamBuilder_openStream(builder, &mut stream_ptr) != AAUDIO_OK {
            AAudioStreamBuilder_delete(builder);
            return Err(Box::new(AAudioError::StreamOpen));
        }
        if AAudioStreamBuilder_delete(builder) != AAUDIO_OK {
            AAudioStream_close(stream_ptr);
            return Err(Box::new(AAudioError::StreamBuilderDelete));
        }
        if AAudioStream_requestStart(stream_ptr) != AAUDIO_OK {
            AAudioStream_close(stream_ptr);
            return Err(Box::new(AAudioError::StreamStart));
        }
        if open.ring.is_some() {
            // requestStart is asynchronous. The legacy callback may still be waiting for
            // its priority boost: returning PREPARE now lets the guest fill the ring and
            // drop periods before Android has invoked the first callback.
            let deadline = Instant::now() + Duration::from_secs(2);
            let mut state = AAudioStream_getState(stream_ptr);
            while state != 4 { // AAUDIO_STREAM_STATE_STARTED
                let remaining = deadline.saturating_duration_since(Instant::now());
                if state != 3 // AAUDIO_STREAM_STATE_STARTING
                    || remaining.is_zero()
                    || AAudioStream_waitForStateChange(
                        stream_ptr, state, &mut state, remaining.as_nanos() as i64,
                    ) != AAUDIO_OK
                {
                    AAudioStream_close(stream_ptr);
                    return Err(Box::new(AAudioError::StreamStart));
                }
            }
        }
    }

    if open.ring.is_some() {
        // SAFETY: the stream was opened and started just above.
        let (mode, burst, size) = unsafe {
            (
                AAudioStream_getPerformanceMode(stream_ptr),
                AAudioStream_getFramesPerBurst(stream_ptr),
                AAudioStream_getBufferSizeInFrames(stream_ptr),
            )
        };
        let ring_frames = open
            .ring
            .as_ref()
            .map_or(0, |ring| ring.fit_burst(burst.max(0) as usize));
        base::info!(
            "host audio output: performance mode {} (12 is low latency), burst {} frames, \
             buffer {} frames, ring {} frames",
            mode, burst, size, ring_frames
        );
    }

    // Every frame written from here on is laid out the way the guest declared in SET_PARAMS, so a
    // stream that came back with a different layout would be fed frames of the wrong size --
    // audio at the wrong speed or noise, with nothing anywhere saying why.
    // SAFETY: the stream was opened just above.
    let (got_format, got_rate, got_channels) = unsafe {
        (
            AAudioStream_getFormat(stream_ptr),
            AAudioStream_getSampleRate(stream_ptr),
            AAudioStream_getChannelCount(stream_ptr),
        )
    };
    if got_format != format
        || got_rate != open.frame_rate as i32
        || got_channels != open.num_channels as i32
    {
        error!(
            "host audio endpoint {}: asked for {}Hz/{}ch/format {}, the platform gave \
             {}Hz/{}ch/format {}; refusing rather than writing frames of the wrong size",
            open.host_key, open.frame_rate, open.num_channels, format,
            got_rate, got_channels, got_format
        );
        // SAFETY: the stream was opened just above and is closed once.
        unsafe { AAudioStream_close(stream_ptr) };
        return Err(Box::new(AAudioError::StreamOpen));
    }

    // Asking for an endpoint and getting one are different things: the platform routes by the
    // stream's purpose as well as by the id, and a device id it will not honour is refused
    // silently, by handing back a stream on something else. Nothing downstream can tell -- the
    // audio simply comes from somewhere the user did not choose -- so say it here.
    // SAFETY: the stream was opened and started just above.
    let actual = unsafe { AAudioStream_getDeviceId(stream_ptr) };
    if device_id != AAUDIO_DEVICE_UNSPECIFIED && actual != device_id {
        warn!(
            "host audio endpoint {}: asked for device {}, the platform gave {}",
            if open.host_key.is_empty() { "(by id)" } else { &open.host_key },
            device_id,
            actual
        );
    } else {
        base::info!(
            "host audio endpoint {} opened on device {}",
            if open.host_key.is_empty() { "(by id)" } else { &open.host_key },
            actual
        );
    }
    Ok(stream_ptr)
}

// SAFETY:
// AudioStream.drop.buffer_ptr: *const u8 points to AudioStream.buffer, which would be alive
// whenever AudioStream.drop.buffer_ptr is alive.
unsafe impl Send for AndroidAudioStreamCommit {}

struct AudioStream {
    buffer: Box<[u8]>,
    frame_size: usize,
    frame_rate: u32,
    next_frame: Instant,
    start_time: Option<Instant>,
    /// Frames handed to the guest since the schedule was last anchored. Nothing but the pacing
    /// deadline below reads it, and it only ever counts up.
    ///
    /// `u64` rather than `i32`, because `i32` ran out: at 48 kHz it holds 2^31 / 48000 = 12.43 h
    /// of stream, and this fork builds with `overflow-checks = true`, so reaching the end is a
    /// panic and not a wrap. Measured 2026-09-19 -- a VM whose audio had been idle since 04:16
    /// panicked at 16:42, 12.43 h in, which killed the snd helper and then crosvm. The multiply
    /// in the deadline is what now bounds the counter: `total_frames * 1000` stays inside `u64`
    /// for about 12,000 years at 48 kHz.
    total_frames: u64,
    buffer_drop: AndroidAudioStreamCommit,
    read_count: i32,
    aaudio_buffer_size: usize,
}

struct AndroidAudioStreamCommit {
    buffer_ptr: *const u8,
    stream: AAudioStreamPtr,
    direction: AndroidAudioStreamDirection,
    /// Needed to size the write timeout in terms of the audio the buffer holds.
    frame_size: usize,
    frame_rate: u32,
}

impl BufferCommit for AndroidAudioStreamCommit {
    fn commit(&mut self, _nwritten: usize) {
        // This traits function is never called.
        unimplemented!();
    }
}

#[async_trait(?Send)]
impl AsyncBufferCommit for AndroidAudioStreamCommit {
    async fn commit(&mut self, nwritten: usize) {
        match self.direction {
            AndroidAudioStreamDirection::Input => {}
            AndroidAudioStreamDirection::Output => {
                // The periods go into the ring the data callback plays from. A full ring is
                // waited on, bounded at twice the audio the period holds so a wedged stream
                // cannot stall the virtio-snd worker; past that the rest is dropped, and said so.
                if let Some(ring) = self.stream.open.ring.clone() {
                    if ring.lost.load(Ordering::Relaxed) {
                        self.stream.mark_lost("disconnected");
                    }
                }
                self.stream.try_reconnect();
                if !self.stream.check_connected() {
                    // Nowhere to put it. The guest's stream is still running, so this period is
                    // simply not heard -- which is what a gap in the audio sounds like, and is
                    // the point: the alternative is telling the guest its device vanished and
                    // taking the application's stream down with it.
                    return;
                }
                let Some(ring) = self.stream.open.ring.clone() else {
                    return;
                };
                // Room comes a burst at a time, so the wait covers two of whichever is longer,
                // the period or the endpoint's burst.
                let timeout = if self.frame_rate > 0 {
                    Duration::from_nanos(
                        nwritten.max(ring.burst_frames()) as u64 * 2 * NANOS_PER_SEC as u64
                            / u64::from(self.frame_rate),
                    )
                } else {
                    Duration::ZERO
                };
                // SAFETY: buffer_ptr points at the stream's buffer, which holds at least
                // nwritten frames.
                let data = unsafe {
                    std::slice::from_raw_parts(self.buffer_ptr, nwritten * self.frame_size)
                };
                let taken = ring.push(data, timeout);
                if taken == 0 && !data.is_empty() {
                    // AAudio may stall without reporting AAUDIO_ERROR_DISCONNECTED after an audio
                    // route change (e.g. headset plug/unplug). Check stream state immediately
                    // and force a reconnect if consecutive periods make no progress.
                    if self.stream.check_connected() {
                        self.stream.consecutive_stalls =
                            self.stream.consecutive_stalls.saturating_add(1);
                        if self.stream.consecutive_stalls >= MAX_CONSECUTIVE_STALLS {
                            self.stream.mark_lost("write stalled");
                        } else {
                            base::warn!(
                                "host audio output: the endpoint took nothing for {:?}, {} frames dropped",
                                timeout,
                                data.len() / self.frame_size
                            );
                        }
                    }
                } else {
                    self.stream.consecutive_stalls = 0;
                    if taken < data.len() {
                        base::warn!(
                            "host audio output: the endpoint took nothing for {:?}, {} frames dropped",
                            timeout,
                            (data.len() - taken) / self.frame_size
                        );
                    }
                }
            }
        }
    }
}

impl AudioStream {
    pub fn new(
        num_channels: usize,
        format: SampleFormat,
        frame_rate: u32,
        buffer_size: usize,
        direction: AndroidAudioStreamDirection,
        open: OpenParams,
    ) -> Result<Self, BoxError> {
        let frame_size = format.sample_bytes() * num_channels;

        let stream_ptr = match open_aaudio_stream(&open) {
            Ok(stream_ptr) => stream_ptr,
            // A microphone that is not to be had -- the app was not given the permission, or
            // another app holds it -- is one that is not there yet: record silence and keep
            // asking, as for one that goes away later. Refusing the stream instead would also
            // take the microphone of a remote viewer from the guest, which arrives through it.
            Err(e)
                if matches!(direction, AndroidAudioStreamDirection::Input)
                    && aaudio_format(format).is_some() =>
            {
                warn!("host microphone is not available ({e}); recording silence until it is");
                std::ptr::null_mut()
            }
            Err(e) => return Err(e),
        };
        let connected = !stream_ptr.is_null();
        let aaudio_buffer_size = if connected {
            // SAFETY:
            // Interfacing with the AAudio C API. Assumes correct linking
            // and `stream_ptr` pointers are valid and properly initialized.
            unsafe { AAudioStream_getBufferSizeInFrames(stream_ptr) as usize }
        } else {
            0
        };
        let buffer = vec![0; buffer_size * frame_size].into_boxed_slice();
        let stream = AAudioStreamPtr {
            stream_ptr,
            open,
            retry_at: if connected {
                Instant::now()
            } else {
                Instant::now() + RECONNECT_INTERVAL
            },
            reported_lost: !connected,
            idle: false,
            consecutive_stalls: 0,
        };
        let buffer_drop = AndroidAudioStreamCommit {
            stream,
            buffer_ptr: buffer.as_ptr(),
            direction,
            frame_size,
            frame_rate,
        };
        Ok(AudioStream {
            buffer,
            frame_size,
            frame_rate,
            next_frame: Instant::now(),
            start_time: None,
            total_frames: 0,
            buffer_drop,
            read_count: 0,
            aaudio_buffer_size,
        })
    }
}

impl PlaybackBufferStream for AudioStream {
    fn next_playback_buffer<'b, 's: 'b>(&'s mut self) -> Result<PlaybackBuffer<'b>, BoxError> {
        // This traits function is never called.
        unimplemented!();
    }
}

impl AudioStream {
    /// Waits until this period is due, and returns the anchor the schedule is measured from.
    ///
    /// The schedule is absolute -- period `n` is due `n` periods after the anchor -- so that the
    /// stream neither drifts nor accumulates rounding. The part that matters is what happens when
    /// a period comes late, which on a phone it eventually will: the naive reading is that the
    /// stream owes the difference and should deliver the backlog as fast as it can. It must not.
    /// Delivering faster than real time hands the guest completions for audio that has not been
    /// heard yet, and a guest writing into a cyclic buffer against those completions overruns the
    /// part the audio engine is still filling. What that sounds like is a tear at a period
    /// boundary -- measured, at eight per second, exactly on the boundaries.
    ///
    /// So a period that is merely a little late is absorbed by the schedule, and one that is late
    /// by more than a whole period re-anchors it: the backlog is abandoned rather than chased.
    async fn pace(
        &mut self,
        ex: &dyn AudioStreamsExecutor,
        buffer_size: usize,
    ) -> Result<Instant, BoxError> {
        let now = Instant::now();
        let anchor = match self.start_time {
            None => now,
            Some(anchor) => {
                if let Some(wait) = self.next_frame.checked_duration_since(now) {
                    ex.delay(wait).await?;
                    anchor
                } else if now.duration_since(self.next_frame) >= self.period_duration(buffer_size) {
                    // More than a period behind. Start counting again from here; the audio that
                    // should have been delivered in the gap is gone either way, and racing to
                    // deliver it now would only put the guest ahead of the endpoint.
                    self.total_frames = buffer_size as u64;
                    now
                } else {
                    anchor
                }
            }
        };
        self.start_time = Some(anchor);
        Ok(anchor)
    }

    fn period_duration(&self, buffer_size: usize) -> Duration {
        if self.frame_rate == 0 {
            return Duration::ZERO;
        }
        Duration::from_nanos(buffer_size as u64 * NANOS_PER_SEC as u64 / self.frame_rate as u64)
    }
}

#[async_trait(?Send)]
impl AsyncPlaybackBufferStream for AudioStream {
    fn set_idle(&mut self, idle: bool) {
        self.buffer_drop.stream.set_idle(idle);
    }

    async fn next_playback_buffer<'a>(
        &'a mut self,
        ex: &dyn AudioStreamsExecutor,
    ) -> Result<AsyncPlaybackBuffer<'a>, BoxError> {
        let buffer_size = self.buffer.len() / self.frame_size;
        let ring = self.buffer_drop.stream.open.ring.clone();
        if let Some(ring) = ring.filter(|ring| {
            self.buffer_drop.stream.connected() && ring.burst_frames() <= buffer_size
        }) {
            // The ring paces: its room is what the endpoint has played. A schedule of its own
            // here would only fall behind at every stall of this thread and, re-anchoring, leave
            // that much more of the guest's audio queued behind it for good -- the sound drifting
            // further behind the picture with each one. Re-anchors when it is next needed.
            self.start_time = None;
            self.total_frames = 0;
            // Waited here, on the executor, and not in the commit: the guest's periods reach this
            // stream through a task on the same executor, and a thread blocked in the commit
            // never lets it run -- every period then comes up empty and plays as silence.
            loop {
                let wait = ring.wait_for_room(buffer_size, self.frame_rate);
                if wait.is_zero()
                    || !self.buffer_drop.stream.connected()
                    || ring.lost.load(Ordering::Relaxed)
                {
                    break;
                }
                ex.delay(wait).await?;
            }
        } else {
            // A deep-buffer callback consumes several guest periods at once. Space the
            // completions so a cyclic WaveRT client can refill between periods.
            self.total_frames += buffer_size as u64;
            let start_time = self.pace(ex, buffer_size).await?;
            self.next_frame = start_time
                + Duration::from_millis(self.total_frames * 1000 / self.frame_rate as u64);
        }
        Ok(
            AsyncPlaybackBuffer::new(self.frame_size, self.buffer.as_mut(), &mut self.buffer_drop)
                .map_err(Box::new)?,
        )
    }
}

#[async_trait(?Send)]
impl CaptureBufferStream for AudioStream {
    fn next_capture_buffer<'b, 's: 'b>(&'s mut self) -> Result<CaptureBuffer<'b>, BoxError> {
        // This traits function is never called.
        unimplemented!()
    }
}

#[async_trait(?Send)]
impl AsyncCaptureBufferStream for AudioStream {
    fn set_idle(&mut self, idle: bool) {
        self.buffer_drop.stream.set_idle(idle);
    }

    async fn next_capture_buffer<'a>(
        &'a mut self,
        ex: &dyn AudioStreamsExecutor,
    ) -> Result<AsyncCaptureBuffer<'a>, BoxError> {
        let buffer_size = self.buffer.len() / self.frame_size;
        self.read_count += 1;
        self.total_frames += buffer_size as u64;
        let start_time = self.pace(ex, buffer_size).await?;
        self.next_frame =
            start_time + Duration::from_millis(self.total_frames * 1000 / self.frame_rate as u64);

        // Skip for at least (1.5x aaudio buffer size - buffer_size) to ensure there is always a
        // aaudio buffer available for read.
        if self.read_count < (self.aaudio_buffer_size * 3 / 2 / buffer_size) as i32 + 1 {
            self.buffer.fill(0);
            return Ok(AsyncCaptureBuffer::new(
                buffer_size,
                self.buffer.as_mut(),
                &mut self.buffer_drop,
            )
            .map_err(Box::new)?);
        }

        self.buffer_drop.stream.try_reconnect();
        if !self.buffer_drop.stream.check_connected() {
            // Nothing is listening. Hand the guest silence rather than an error: its stream keeps
            // running and the recording has a gap, which is recoverable, where a failed read
            // would end the application's capture.
            self.buffer.fill(0);
            return Ok(AsyncCaptureBuffer::new(
                buffer_size,
                self.buffer.as_mut(),
                &mut self.buffer_drop,
            )
            .map_err(Box::new)?);
        }

        // SAFETY:
        // The AAudioStream_read writes buffer for buffer.len() / frame_size * frame_size bytes
        let frames_read = unsafe {
            AAudioStream_read(
                self.buffer_drop.stream.stream_ptr,
                self.buffer.as_mut_ptr() as *mut c_void,
                (buffer_size) as i32,
                0,
            )
        };

        if frames_read < 0 {
            self.buffer_drop.stream.mark_lost("read failed");
            self.buffer.fill(0);
        } else if (frames_read as usize) < buffer_size {
            warn!(
                "AAudio stream read data not enough. frames read: {frames_read}, buffer size: {buffer_size}",
            );
            self.buffer[frames_read as usize * self.frame_size..].fill(0);
        }

        Ok(
            AsyncCaptureBuffer::new(buffer_size, self.buffer.as_mut(), &mut self.buffer_drop)
                .map_err(Box::new)?,
        )
    }
}

impl Drop for AAudioStreamPtr {
    fn drop(&mut self) {
        if self.stream_ptr.is_null() {
            return;
        }
        // SAFETY:
        // Interfacing with the AAudio C API. Assumes correct linking
        // and `stream_ptr` are valid and properly initialized.
        if unsafe { AAudioStream_close(self.stream_ptr) } != AAUDIO_OK {
            warn!("AAudio stream close failed.");
        }
    }
}

#[derive(Default)]
struct AndroidAudioStreamSource {
    /// The endpoint by a name that survives it being unplugged; see
    /// [`device_table`]. Empty, or [`device_table::SYSTEM_DEFAULT_KEY`], to follow the
    /// platform's own routing.
    host_key: String,
    /// Where the platform's current device list is published.
    table_path: PathBuf,
    /// Used when no name was given, so a caller that already knows the number still works.
    device_id: i32,
}

impl AndroidAudioStreamSource {
    /// Today's id for the configured endpoint.
    ///
    /// Resolved per stream rather than once, because the number changes every time the device is
    /// reconnected while the name does not -- that is the whole point of having the name. An
    /// endpoint that is not currently present resolves to
    /// [`AAUDIO_DEVICE_UNSPECIFIED`]: the stream opens on whatever the platform routes to rather
    /// than failing, and is reopened on the right endpoint when it comes back.
    fn open_params(
        &self,
        num_channels: usize,
        format: SampleFormat,
        frame_rate: u32,
        buffer_size: usize,
        direction: AndroidAudioStreamDirection,
    ) -> OpenParams {
        OpenParams {
            num_channels,
            format,
            frame_rate,
            buffer_size,
            direction,
            host_key: self.host_key.clone(),
            table_path: self.table_path.clone(),
            device_id: self.device_id,
            ring: match direction {
                AndroidAudioStreamDirection::Output => {
                    let frame_size = format.sample_bytes() * num_channels;
                    Some(Arc::new(OutputRing::new(
                        buffer_size * OUTPUT_RING_PERIODS * frame_size,
                        frame_size,
                    )))
                }
                AndroidAudioStreamDirection::Input => None,
            },
        }
    }
}

impl StreamSource for AndroidAudioStreamSource {
    #[allow(clippy::type_complexity)]
    fn new_playback_stream(
        &mut self,
        _num_channels: usize,
        _format: SampleFormat,
        _frame_rate: u32,
        _buffer_size: usize,
    ) -> Result<(Box<dyn StreamControl>, Box<dyn PlaybackBufferStream>), BoxError> {
        // This traits function is never called.
        unimplemented!();
    }

    #[allow(clippy::type_complexity)]
    fn new_async_playback_stream(
        &mut self,
        num_channels: usize,
        format: SampleFormat,
        frame_rate: u32,
        buffer_size: usize,
        _ex: &dyn AudioStreamsExecutor,
    ) -> Result<(Box<dyn StreamControl>, Box<dyn AsyncPlaybackBufferStream>), BoxError> {
        let audio_stream = AudioStream::new(
            num_channels,
            format,
            frame_rate,
            buffer_size,
            AndroidAudioStreamDirection::Output,
            self.open_params(
                num_channels,
                format,
                frame_rate,
                buffer_size,
                AndroidAudioStreamDirection::Output,
            ),
        )?;
        Ok((Box::new(NoopStreamControl::new()), Box::new(audio_stream)))
    }

    #[allow(clippy::type_complexity)]
    fn new_capture_stream(
        &mut self,
        _num_channels: usize,
        _format: SampleFormat,
        _frame_rate: u32,
        _buffer_size: usize,
        _effects: &[StreamEffect],
    ) -> std::result::Result<(Box<dyn StreamControl>, Box<dyn CaptureBufferStream>), BoxError> {
        // This traits function is never called.
        unimplemented!();
    }

    #[allow(clippy::type_complexity)]
    fn new_async_capture_stream(
        &mut self,
        num_channels: usize,
        format: SampleFormat,
        frame_rate: u32,
        buffer_size: usize,
        _effects: &[StreamEffect],
        _ex: &dyn AudioStreamsExecutor,
    ) -> std::result::Result<(Box<dyn StreamControl>, Box<dyn AsyncCaptureBufferStream>), BoxError>
    {
        let audio_stream = AudioStream::new(
            num_channels,
            format,
            frame_rate,
            buffer_size,
            AndroidAudioStreamDirection::Input,
            self.open_params(
                num_channels,
                format,
                frame_rate,
                buffer_size,
                AndroidAudioStreamDirection::Input,
            ),
        )?;
        Ok((Box::new(NoopStreamControl::new()), Box::new(audio_stream)))
    }
}

#[derive(Default)]
pub struct AndroidAudioStreamSourceGenerator {
    host_key: String,
    table_path: PathBuf,
    device_id: i32,
}

impl AndroidAudioStreamSourceGenerator {
    /// `device_id` is an `AAudioDeviceInfo` id as reported by Android's `AudioManager`, or
    /// [`AAUDIO_DEVICE_UNSPECIFIED`] to follow whatever the platform would route to anyway.
    pub fn new(device_id: i32) -> Self {
        AndroidAudioStreamSourceGenerator {
            host_key: String::new(),
            table_path: PathBuf::new(),
            device_id,
        }
    }

    /// Names the endpoint instead of numbering it. `host_key` is `TYPE|address` as Android's
    /// `AudioDeviceInfo` reports them, and `table_path` is where the current device list is
    /// published; both are needed, because the number the name resolves to changes every time
    /// the device is reconnected.
    pub fn with_host_key(host_key: String, table_path: PathBuf) -> Self {
        AndroidAudioStreamSourceGenerator {
            host_key,
            table_path,
            device_id: AAUDIO_DEVICE_UNSPECIFIED,
        }
    }
}

/// `AndroidAudioStreamSourceGenerator` is a struct that implements [`StreamSourceGenerator`]
/// for `AndroidAudioStreamSource`.
impl StreamSourceGenerator for AndroidAudioStreamSourceGenerator {
    fn generate(&self) -> Result<Box<dyn StreamSource>, BoxError> {
        Ok(Box::new(AndroidAudioStreamSource {
            host_key: self.host_key.clone(),
            table_path: self.table_path.clone(),
            device_id: self.device_id,
        }))
    }
}

#[cfg(test)]
mod tests {
    use std::future::Future;
    use std::mem::ManuallyDrop;
    use std::os::unix::net::UnixStream;
    use std::sync::Arc;
    use std::task::Context;
    use std::task::Poll;
    use std::task::Wake;
    use std::task::Waker;

    use audio_streams::AsyncStream;

    use super::*;

    const RATE: u32 = 48_000;
    const FRAME_SIZE: usize = 4;
    /// 10 ms at [`RATE`], which is the order of period virtio-snd asks for.
    const PERIOD_FRAMES: usize = 480;
    /// One period short of the value an `i32` counter died on, so a single period crosses it.
    const NEAR_THE_I32_CEILING: u64 = i32::MAX as u64 - 1;

    /// An executor whose `delay` is never reached.
    ///
    /// Every case below is arranged so that `pace` anchors the schedule and returns without
    /// waiting; a call here would mean the test set the stream up wrong, not that it must wait.
    struct NoDelay;

    #[async_trait(?Send)]
    impl AudioStreamsExecutor for NoDelay {
        fn async_unix_stream(&self, _f: UnixStream) -> std::io::Result<AsyncStream> {
            unreachable!("the frame counter does no io");
        }

        async fn delay(&self, _dur: Duration) -> std::io::Result<()> {
            unreachable!("none of these periods is due in the future");
        }
    }

    /// Runs a future that is not supposed to suspend.
    fn poll_once<F: Future>(fut: F) -> F::Output {
        struct Idle;
        impl Wake for Idle {
            fn wake(self: Arc<Self>) {}
        }
        let waker = Waker::from(Arc::new(Idle));
        let mut fut = Box::pin(fut);
        match fut.as_mut().poll(&mut Context::from_waker(&waker)) {
            Poll::Ready(out) => out,
            Poll::Pending => panic!("the stream waited, so `pace` did not take the branch meant"),
        }
    }

    /// An [`AudioStream`] with no endpoint behind it, already `total_frames` into its schedule.
    ///
    /// Built field by field because [`AudioStream::new`] opens an AAudio stream, and the counter
    /// under test never reaches the device. [`ManuallyDrop`] because dropping one would close the
    /// null `stream_ptr`, which on the host is [`libaaudio_stub`]'s `unimplemented!()`.
    fn seeded_stream(
        direction: AndroidAudioStreamDirection,
        total_frames: u64,
    ) -> ManuallyDrop<AudioStream> {
        let buffer = vec![0u8; PERIOD_FRAMES * FRAME_SIZE].into_boxed_slice();
        let buffer_ptr = buffer.as_ptr();
        ManuallyDrop::new(AudioStream {
            buffer,
            frame_size: FRAME_SIZE,
            frame_rate: RATE,
            next_frame: Instant::now(),
            start_time: None,
            total_frames,
            buffer_drop: AndroidAudioStreamCommit {
                buffer_ptr,
                stream: AAudioStreamPtr {
                    stream_ptr: std::ptr::null_mut(),
                    open: OpenParams {
                        num_channels: 2,
                        format: SampleFormat::S16LE,
                        frame_rate: RATE,
                        buffer_size: PERIOD_FRAMES,
                        direction,
                        host_key: String::new(),
                        table_path: PathBuf::new(),
                        device_id: AAUDIO_DEVICE_UNSPECIFIED,
                        ring: None,
                    },
                    // Far enough out that nothing tries to reopen the endpoint mid-test.
                    retry_at: Instant::now() + Duration::from_secs(3600),
                    reported_lost: true,
                    idle: false,
                    consecutive_stalls: 0,
                },
                direction,
                frame_size: FRAME_SIZE,
                frame_rate: RATE,
            },
            read_count: 0,
            aaudio_buffer_size: PERIOD_FRAMES * 4,
        })
    }

    /// Where the schedule says the period ending at `total_frames` is due, relative to the anchor.
    fn deadline_after(total_frames: u64) -> Duration {
        Duration::from_millis(total_frames * 1000 / RATE as u64)
    }

    /// The playback counter crosses 2^31 frames without panicking.
    ///
    /// That is 12.43 h of stream at 48 kHz, and with `overflow-checks = true` an `i32`
    /// `total_frames` panics on the period that crosses it -- measured on a real VM, 2026-09-19.
    #[test]
    fn a_playback_stream_survives_the_twelve_hour_mark() {
        let mut stream = seeded_stream(AndroidAudioStreamDirection::Output, NEAR_THE_I32_CEILING);
        let period = AsyncPlaybackBufferStream::next_playback_buffer(&mut *stream, &NoDelay);
        let before = Instant::now();
        poll_once(period).expect("a playback period");
        let after = Instant::now();

        let expected = NEAR_THE_I32_CEILING + PERIOD_FRAMES as u64;
        assert_eq!(stream.total_frames, expected);
        assert!(stream.total_frames > i32::MAX as u64);
        // The deadline is still derived from the whole counter: 12.43 h past the anchor, which
        // `pace` set to the instant of this call. A counter that wrapped would land near `before`.
        let due = deadline_after(expected);
        assert!(stream.next_frame >= before + due && stream.next_frame <= after + due);
    }

    /// The same counter, reached through the capture path.
    ///
    /// `read_count` is still inside the priming window, so this returns silence and the AAudio
    /// read is never attempted -- the frame counter is advanced either way.
    #[test]
    fn a_capture_stream_survives_the_twelve_hour_mark() {
        let mut stream = seeded_stream(AndroidAudioStreamDirection::Input, NEAR_THE_I32_CEILING);
        let period = AsyncCaptureBufferStream::next_capture_buffer(&mut *stream, &NoDelay);
        let before = Instant::now();
        poll_once(period).expect("a capture period");
        let after = Instant::now();

        let expected = NEAR_THE_I32_CEILING + PERIOD_FRAMES as u64;
        assert_eq!(stream.total_frames, expected);
        assert!(stream.total_frames > i32::MAX as u64);
        let due = deadline_after(expected);
        assert!(stream.next_frame >= before + due && stream.next_frame <= after + due);
    }

    /// Pacing is unchanged by the wider counter: a period more than a period late still abandons
    /// the backlog and starts counting again from this one.
    #[test]
    fn a_late_period_still_re_anchors_the_schedule() {
        let mut stream = seeded_stream(AndroidAudioStreamDirection::Output, NEAR_THE_I32_CEILING);
        let late = Instant::now() - Duration::from_millis(20);
        stream.start_time = Some(late);
        stream.next_frame = late;
        let period = AsyncPlaybackBufferStream::next_playback_buffer(&mut *stream, &NoDelay);
        let before = Instant::now();
        poll_once(period).expect("a playback period");
        let after = Instant::now();

        // Reset to this one period, not the 2^31 frames that were owed.
        assert_eq!(stream.total_frames, PERIOD_FRAMES as u64);
        let due = deadline_after(PERIOD_FRAMES as u64);
        assert!(stream.next_frame >= before + due && stream.next_frame <= after + due);
    }
    #[test]
    fn deep_buffer_ring_primes_and_recovers_without_debt_oscillation() {
        let burst = 1922usize;
        let ring = OutputRing::new(PERIOD_FRAMES * OUTPUT_RING_PERIODS * FRAME_SIZE, FRAME_SIZE);
        ring.fit_burst(burst);

        let period_bytes = PERIOD_FRAMES * FRAME_SIZE;
        let signal = vec![0x5Au8; period_bytes];
        let mut out = vec![0xFFu8; burst * FRAME_SIZE];

        // While fewer than 2 bursts are queued, callbacks output clean silence without draining
        // partial periods out of the ring.
        for _ in 0..8 {
            assert_eq!(ring.push(&signal, Duration::ZERO), period_bytes);
        }
        assert!(ring.state.lock().unwrap().data.len() < burst * 2 * FRAME_SIZE);
        output_data_callback(
            std::ptr::null_mut(),
            (&ring as *const OutputRing) as *mut c_void,
            out.as_mut_ptr() as *mut c_void,
            burst as i32,
        );
        assert!(out.iter().all(|&b| b == 0));
        assert_eq!(ring.state.lock().unwrap().data.len(), 8 * period_bytes);

        // Once the 9th period crosses 2 * burst, playback begins with full non-zero audio and
        // zero debt.
        assert_eq!(ring.push(&signal, Duration::ZERO), period_bytes);
        output_data_callback(
            std::ptr::null_mut(),
            (&ring as *const OutputRing) as *mut c_void,
            out.as_mut_ptr() as *mut c_void,
            burst as i32,
        );
        assert!(out.iter().all(|&b| b == 0x5A));
        assert_eq!(ring.state.lock().unwrap().debt, 0);
    }

    #[test]
    fn low_latency_ring_primes_without_debt_on_underrun() {
        let burst = 192usize;
        let ring = OutputRing::new(PERIOD_FRAMES * OUTPUT_RING_PERIODS * FRAME_SIZE, FRAME_SIZE);
        ring.fit_burst(burst);

        let period_bytes = PERIOD_FRAMES * FRAME_SIZE;
        let signal = vec![0x33u8; period_bytes];
        let mut out = vec![0xFFu8; burst * FRAME_SIZE];

        // First period alone (480 frames < burst + period = 672 frames) holds in buffering mode.
        assert_eq!(ring.push(&signal, Duration::ZERO), period_bytes);
        output_data_callback(
            std::ptr::null_mut(),
            (&ring as *const OutputRing) as *mut c_void,
            out.as_mut_ptr() as *mut c_void,
            burst as i32,
        );
        assert!(out.iter().all(|&b| b == 0));

        // Second period crosses the prime threshold; callback plays full burst cleanly.
        assert_eq!(ring.push(&signal, Duration::ZERO), period_bytes);
        output_data_callback(
            std::ptr::null_mut(),
            (&ring as *const OutputRing) as *mut c_void,
            out.as_mut_ptr() as *mut c_void,
            burst as i32,
        );
        assert!(out.iter().all(|&b| b == 0x33));
        assert_eq!(ring.state.lock().unwrap().debt, 0);
    }

    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setDataCallback(
        _builder: *mut AAudioStreamBuilder,
        _callback: extern "C" fn(*mut AAudioStream, *mut c_void, *mut c_void, i32) -> i32,
        _user: *mut c_void,
    ) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setErrorCallback(
        _builder: *mut AAudioStreamBuilder,
        _callback: extern "C" fn(*mut AAudioStream, *mut c_void, i32),
        _user: *mut c_void,
    ) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getPerformanceMode(_stream: *mut AAudioStream) -> i32 {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getFramesPerBurst(_stream: *mut AAudioStream) -> i32 {
        unimplemented!();
    }

    // The eight AAudio entry points this fork added and that `libaaudio_stub` never grew. The
    // host test binary does not link without them: both paths under test reach
    // `open_aaudio_stream`, through `try_reconnect` on the capture side and through the commit
    // vtable on the playback side, even though no test can ever call it -- these streams have no
    // endpoint. They belong beside the other fourteen in `libaaudio_stub.rs`; they are here
    // because this change is confined to one file.
    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setUsage(_builder: *mut AAudioStreamBuilder, _usage: i32) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setContentType(
        _builder: *mut AAudioStreamBuilder,
        _content_type: i32,
    ) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setInputPreset(
        _builder: *mut AAudioStreamBuilder,
        _input_preset: i32,
    ) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStreamBuilder_setPerformanceMode(
        _builder: *mut AAudioStreamBuilder,
        _mode: i32,
    ) {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getDeviceId(_stream: *mut AAudioStream) -> i32 {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getFormat(_stream: *mut AAudioStream) -> AaudioFormatT {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getSampleRate(_stream: *mut AAudioStream) -> i32 {
        unimplemented!();
    }

    #[no_mangle]
    extern "C" fn AAudioStream_getChannelCount(_stream: *mut AAudioStream) -> i32 {
        unimplemented!();
    }
}
