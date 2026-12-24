// SPDX-License-Identifier: BSD-3-Clause

use std::ffi::c_char;
use std::ffi::c_int;
use std::ffi::c_void;
use std::io;
use std::ptr;
use std::sync::mpsc;
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use sync::Mutex;

use super::SensorState;

const SENSOR_DEVICE_ORIENTATION: i32 = 27;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct SensorEvent {
    version: i32,
    sensor: i32,
    kind: i32,
    reserved: i32,
    timestamp: i64,
    values: [f32; 16],
    flags: u32,
    reserved_tail: [i32; 3],
}

const _: () = assert!(std::mem::size_of::<SensorEvent>() == 104);

fn unavailable() -> io::Error {
    io::Error::new(io::ErrorKind::NotFound, "Android accelerometer unavailable")
}

pub(super) fn start(state: Arc<Mutex<SensorState>>) -> io::Result<()> {
    let weak_state = Arc::downgrade(&state);
    let (ready, result) = mpsc::sync_channel(1);
    thread::Builder::new()
        .name("hid_accel_android".to_owned())
        .spawn(move || {
            if let Err(error) = sample_loop(weak_state, &ready) {
                let _ = ready.try_send(Err(error));
            }
        })?;
    result
        .recv_timeout(Duration::from_secs(1))
        .map_err(|_| unavailable())?
}

fn sample_loop(
    state: std::sync::Weak<Mutex<SensorState>>,
    ready: &mpsc::SyncSender<io::Result<()>>,
) -> io::Result<()> {
    // libandroid supplies the NDK sensor ABI on the host. Its handle remains valid
    // until the VM exits, as with crosvm's other dynamically loaded Android APIs.
    let lib = unsafe { libc::dlopen(c"libandroid.so".as_ptr(), libc::RTLD_NOW) };
    if lib.is_null() {
        return Err(unavailable());
    }
    macro_rules! bind {
        ($name:literal, $ty:ty) => {{
            let address = unsafe { libc::dlsym(lib, $name.as_ptr()) };
            if address.is_null() {
                return Err(unavailable());
            }
            // SAFETY: the symbol and its exact NDK declaration are paired below.
            unsafe { std::mem::transmute::<*mut c_void, $ty>(address) }
        }};
    }
    let manager_for_package = bind!(
        c"ASensorManager_getInstanceForPackage",
        unsafe extern "C" fn(*const c_char) -> *mut c_void
    );
    let default_sensor = bind!(
        c"ASensorManager_getDefaultSensor",
        unsafe extern "C" fn(*mut c_void, c_int) -> *const c_void
    );
    let create_queue = bind!(
        c"ASensorManager_createEventQueue",
        unsafe extern "C" fn(
            *mut c_void,
            *mut c_void,
            c_int,
            *const c_void,
            *mut c_void,
        ) -> *mut c_void
    );
    let destroy_queue = bind!(
        c"ASensorManager_destroyEventQueue",
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int
    );
    let register = bind!(
        c"ASensorEventQueue_registerSensor",
        unsafe extern "C" fn(*mut c_void, *const c_void, i32, i64) -> c_int
    );
    let get_events = bind!(
        c"ASensorEventQueue_getEvents",
        unsafe extern "C" fn(*mut c_void, *mut SensorEvent, usize) -> isize
    );
    let looper_prepare = bind!(
        c"ALooper_prepare",
        unsafe extern "C" fn(c_int) -> *mut c_void
    );
    let poll = bind!(
        c"ALooper_pollOnce",
        unsafe extern "C" fn(c_int, *mut c_int, *mut c_int, *mut *mut c_void) -> c_int
    );

    // SAFETY: all pointers are NDK objects, checked before use. This thread owns the queue.
    unsafe {
        let looper = looper_prepare(1); // ALOOPER_PREPARE_ALLOW_NON_CALLBACKS
        let manager = manager_for_package(ptr::null());
        if looper.is_null() || manager.is_null() {
            return Err(unavailable());
        }
        let accel = default_sensor(manager, 1); // ASENSOR_TYPE_ACCELEROMETER
        if accel.is_null() {
            return Err(unavailable());
        }
        let queue = create_queue(manager, looper, 1, ptr::null(), ptr::null_mut());
        if queue.is_null() {
            return Err(unavailable());
        }
        if register(queue, accel, 20_000, 0) != 0 {
            destroy_queue(manager, queue);
            return Err(unavailable());
        }
        let orientation = default_sensor(manager, SENSOR_DEVICE_ORIENTATION);
        if !orientation.is_null() && register(queue, orientation, 0, 0) == 0 {
            base::info!("USB HID sensor: Android device orientation registered");
        }
        if ready.send(Ok(())).is_ok() {
            let mut events = [SensorEvent::default(); 16];
            while state.strong_count() > 0 {
                if poll(200, ptr::null_mut(), ptr::null_mut(), ptr::null_mut()) < 0 {
                    continue;
                }
                let count = get_events(queue, events.as_mut_ptr(), events.len());
                if count <= 0 {
                    continue;
                }
                let Some(state) = state.upgrade() else {
                    break;
                };
                let batch = &events[..(count as usize).min(events.len())];
                let mut guard = state.lock();
                for event in batch.iter().filter(|event| event.kind == SENSOR_DEVICE_ORIENTATION) {
                    let direction = match event.values[0] {
                        0.0 => 3,
                        1.0 => 0,
                        2.0 => 1,
                        3.0 => 2,
                        _ => continue,
                    };
                    guard.set_platform_orientation(direction);
                }
                let reading = batch
                    .iter()
                    .rev()
                    .find(|event| event.kind == 1);
                if let Some(reading) = reading {
                    let [x, y, z] = [reading.values[0], reading.values[1], reading.values[2]];
                    if [x, y, z].iter().all(|axis| axis.is_finite()) {
                        // Android reports reaction to gravity; HID uses gravity in the guest's
                        // landscape panel frame (the phone's natural portrait frame turned 90°).
                        guard.set_reading(
                            [-y, x, -z].map(|axis| ((axis * (1000.0 / 9.80665)).round() as i16).max(-i16::MAX)),
                        );
                    }
                }
            }
        }
        destroy_queue(manager, queue);
    }
    Ok(())
}
