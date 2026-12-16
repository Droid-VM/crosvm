// Copyright 2026 The DroidVM Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! TCG PC Client TPM 2.0 Command Response Buffer (CRB) MMIO / Start Method 8 device.
//!
//! Exposes a standard 4 KiB CRB register/buffer block backed on Android arm64 (when built with
//! `--features tpm2_crb` and linked with `libtpms`) by an embedded `libtpms` TPM 2.0 engine with
//! persistent NVRAM state stored at the explicit path passed via `--tpm2-state-path`.

use std::path::PathBuf;
#[allow(unused_imports)]
use std::sync::Mutex;

#[allow(unused_imports)]
use base::error;
#[allow(unused_imports)]
use base::info;
use base::warn;
use snapshot::AnySnapshot;
use vm_memory::GuestAddress;
use vm_memory::GuestMemory;

use crate::pci::CrosvmDeviceId;
use crate::BusAccessInfo;
use crate::BusDevice;
use crate::DeviceId;
use crate::Suspendable;

/// Total MMIO size of the TPM CRB region (1 page = 4 KiB).
pub const TPM_CRB_MMIO_SIZE: u64 = 0x1000;
/// Page offset inside the Gunyah shared handoff region reserved for Start Method 8 CRB RAM.
pub const TPM_CRB_SHARED_OFFSET: u64 = 0x1000;
/// Offset of the CRB Control Area inside the 4 KiB block (advertised in ACPI TPM2).
pub const TPM_CRB_CTRL_AREA_OFFSET: u64 = 0x40;
/// Offset of the shared Command/Response data buffer inside the 4 KiB block.
const CRB_DATA_BUF_OFFSET: usize = 0x80;
/// Size of the shared Command/Response data buffer (`0x1000 - 0x80 = 3968` bytes).
const CRB_DATA_BUF_SIZE: usize = (TPM_CRB_MMIO_SIZE as usize) - CRB_DATA_BUF_OFFSET;

// CRB register offsets (TCG PC Client PTP Spec v1.05, Table 19).
const CRB_LOC_STATE: usize = 0x00;
const CRB_LOC_CTRL: usize = 0x08;
const CRB_LOC_STS: usize = 0x0C;
const CRB_INTF_ID_LO: usize = 0x30;
const CRB_INTF_ID_HI: usize = 0x34;
const CRB_CTRL_EXT_LO: usize = 0x38;
const CRB_CTRL_EXT_HI: usize = 0x3C;
const CRB_CTRL_REQ: usize = 0x40;
const CRB_CTRL_STS: usize = 0x44;
const CRB_CTRL_CANCEL: usize = 0x48;
const CRB_CTRL_START: usize = 0x4C;
const CRB_CTRL_INT_ENABLE: usize = 0x50;
const CRB_CTRL_INT_STS: usize = 0x54;
const CRB_CTRL_CMD_SIZE: usize = 0x58;
const CRB_CTRL_CMD_LADDR: usize = 0x5C;
const CRB_CTRL_CMD_HADDR: usize = 0x60;
const CRB_CTRL_RSP_SIZE: usize = 0x64;
const CRB_CTRL_RSP_LADDR: usize = 0x68;
const CRB_CTRL_RSP_HADDR: usize = 0x6C;

// CRB_LOC_STATE bits
const LOC_STATE_TPM_ESTABLISHED: u32 = 1 << 0;
const LOC_STATE_LOC_ASSIGNED: u32 = 1 << 1;
const LOC_STATE_TPM_REG_VALID_STS: u32 = 1 << 7;

// CRB_LOC_CTRL bits
const LOC_CTRL_REQUEST_ACCESS: u32 = 1 << 0;
const LOC_CTRL_RELINQUISH: u32 = 1 << 1;

// CRB_LOC_STS bits
const LOC_STS_GRANTED: u32 = 1 << 0;

// CRB_CTRL_REQ bits
const CTRL_REQ_CMD_READY: u32 = 1 << 0;
const CTRL_REQ_GO_IDLE: u32 = 1 << 1;

// CRB_CTRL_STS bits
const CTRL_STS_TPM_IDLE: u32 = 1 << 1;

// CRB_INTF_ID (TCG PTP Table 20):
//   InterfaceType=1 (CRB), InterfaceVersion=1, CapLocality=0,
//   CapCRBIdleBypass=1 (bit 9), CapDataXferSizeSupport=3 (64-bit, bits 12:11),
//   CapCRB=1 (bit 14), InterfaceSelector=1 (CRB, bits 18:17), IntfSelLock=1 (bit 19).
const INTF_ID_LO_VAL: u32 =
    0x1 | (0x1 << 4) | (1 << 9) | (0x3 << 11) | (1 << 14) | (0x1 << 17) | (1 << 19);
// High 32 bits: RID=0x01 (bits 7:0), VID=0x17CB Qualcomm (bits 31:16).
const INTF_ID_HI_VAL: u32 = 0x0000_0001 | (0x17CB << 16);

#[cfg(all(target_os = "android", target_arch = "aarch64", feature = "tpm2_crb"))]
mod tpms_backend {
    use super::*;
    use std::ffi::CStr;
    use std::os::raw::c_char;
    use std::os::raw::c_int;
    use std::ptr;

    const TPM_SUCCESS: u32 = 0;
    const TPM_FAIL: u32 = 9;
    const TPM_RETRY: u32 = 0x800;
    const TPMLIB_TPM_VERSION_2: c_int = 1;

    #[repr(C)]
    struct LibtpmsCallbacks {
        size_of_struct: c_int,
        tpm_nvram_init: Option<unsafe extern "C" fn() -> u32>,
        tpm_nvram_loaddata:
            Option<unsafe extern "C" fn(*mut *mut u8, *mut u32, u32, *const c_char) -> u32>,
        tpm_nvram_storedata: Option<unsafe extern "C" fn(*const u8, u32, u32, *const c_char) -> u32>,
        tpm_nvram_deletename: Option<unsafe extern "C" fn(u32, *const c_char, u8) -> u32>,
        tpm_io_init: Option<unsafe extern "C" fn() -> u32>,
        tpm_io_getlocality: Option<unsafe extern "C" fn(*mut u32, u32) -> u32>,
        tpm_io_getphysicalpresence: Option<unsafe extern "C" fn(*mut u8, u32) -> u32>,
    }

    extern "C" {
        fn TPMLIB_ChooseTPMVersion(ver: c_int) -> u32;
        fn TPMLIB_RegisterCallbacks(callbacks: *mut LibtpmsCallbacks) -> u32;
        fn TPMLIB_SetBufferSize(wanted_size: u32, min_size: *mut u32, max_size: *mut u32) -> u32;
        fn TPMLIB_MainInit() -> u32;
        fn TPMLIB_Terminate();
        fn TPMLIB_Process(
            respbuffer: *mut *mut u8,
            resp_size: *mut u32,
            respbufsize: *mut u32,
            command: *mut u8,
            command_size: u32,
        ) -> u32;
    }

    static TPM_LOCK: Mutex<()> = Mutex::new(());
    static STATE_PATH: Mutex<Option<PathBuf>> = Mutex::new(None);

    fn state_file_for(name: &str) -> Option<PathBuf> {
        let guard = STATE_PATH.lock().ok()?;
        let base = guard.as_ref()?;
        if name == "permall" {
            Some(base.clone())
        } else {
            None
        }
    }

    unsafe extern "C" fn cb_nvram_init() -> u32 {
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_nvram_loaddata(
        data: *mut *mut u8,
        length: *mut u32,
        _tpm_number: u32,
        name: *const c_char,
    ) -> u32 {
        if data.is_null() || length.is_null() || name.is_null() {
            return TPM_FAIL;
        }
        let name_str = match CStr::from_ptr(name).to_str() {
            Ok(s) => s,
            Err(_) => return TPM_FAIL,
        };
        let path = match state_file_for(name_str) {
            Some(p) => p,
            None => return TPM_RETRY,
        };
        let bytes = match std::fs::read(&path) {
            Ok(b) if !b.is_empty() => b,
            Ok(_) => {
                error!("tpm_crb: '{}' state file {} is empty", name_str, path.display());
                return TPM_FAIL;
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return TPM_RETRY,
            Err(e) => {
                error!(
                    "tpm_crb: failed to read '{}' state from {}: {}",
                    name_str,
                    path.display(),
                    e
                );
                return TPM_FAIL;
            }
        };
        const MAX_NVRAM_STATE_BYTES: usize = 16 * 1024 * 1024;
        let len_u32 = match u32::try_from(bytes.len()) {
            Ok(n) if bytes.len() <= MAX_NVRAM_STATE_BYTES => n,
            _ => {
                error!(
                    "tpm_crb: rejecting oversized '{}' state ({} bytes) at {}",
                    name_str,
                    bytes.len(),
                    path.display()
                );
                return TPM_FAIL;
            }
        };
        let buf = libc::malloc(bytes.len()) as *mut u8;
        if buf.is_null() {
            error!("tpm_crb: malloc failed loading '{}' ({} bytes)", name_str, bytes.len());
            return TPM_FAIL;
        }
        ptr::copy_nonoverlapping(bytes.as_ptr(), buf, bytes.len());
        *data = buf;
        *length = len_u32;
        info!("tpm_crb: loaded {} bytes of '{}' state from {}", bytes.len(), name_str, path.display());
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_nvram_storedata(
        data: *const u8,
        length: u32,
        _tpm_number: u32,
        name: *const c_char,
    ) -> u32 {
        use std::io::Write;
        if data.is_null() || name.is_null() {
            return TPM_FAIL;
        }
        let name_str = match CStr::from_ptr(name).to_str() {
            Ok(s) => s,
            Err(_) => return TPM_FAIL,
        };
        let path = match state_file_for(name_str) {
            Some(p) => p,
            None => return TPM_SUCCESS,
        };
        let slice = std::slice::from_raw_parts(data, length as usize);
        let mut tmp = path.clone();
        let tmp_name = format!(
            "{}.tmp",
            path.file_name().and_then(|s| s.to_str()).unwrap_or("tpm2")
        );
        tmp.set_file_name(tmp_name);
        let persist_res = (|| -> std::io::Result<()> {
            let mut f = std::fs::File::create(&tmp)?;
            f.write_all(slice)?;
            f.sync_all()?;
            drop(f);
            std::fs::rename(&tmp, &path)
        })();
        if let Err(e) = persist_res {
            error!("tpm_crb: failed to persist '{}' to {}: {}", name_str, path.display(), e);
            return TPM_FAIL;
        }
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_nvram_deletename(
        _tpm_number: u32,
        name: *const c_char,
        _must_exist: u8,
    ) -> u32 {
        if name.is_null() {
            return TPM_FAIL;
        }
        if let Ok(name_str) = CStr::from_ptr(name).to_str() {
            if let Some(path) = state_file_for(name_str) {
                let _ = std::fs::remove_file(path);
            }
        }
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_io_init() -> u32 {
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_io_getlocality(locality: *mut u32, _tpm_number: u32) -> u32 {
        if !locality.is_null() {
            *locality = 0;
        }
        TPM_SUCCESS
    }

    unsafe extern "C" fn cb_io_getphysicalpresence(pp: *mut u8, _tpm_number: u32) -> u32 {
        if !pp.is_null() {
            *pp = 0;
        }
        TPM_SUCCESS
    }

    pub struct Backend {
        ready: bool,
        resp_buf: *mut u8,
        resp_buf_size: u32,
    }

    // SAFETY: All libtpms operations are serialized through TPM_LOCK and BusDevice's Mutex.
    unsafe impl Send for Backend {}

    impl Backend {
        pub fn new(state_path: PathBuf) -> Self {
            let _guard = TPM_LOCK.lock().unwrap();
            if let Ok(mut sp) = STATE_PATH.lock() {
                *sp = Some(state_path.clone());
            }

            let mut cbs = LibtpmsCallbacks {
                size_of_struct: std::mem::size_of::<LibtpmsCallbacks>() as c_int,
                tpm_nvram_init: Some(cb_nvram_init),
                tpm_nvram_loaddata: Some(cb_nvram_loaddata),
                tpm_nvram_storedata: Some(cb_nvram_storedata),
                tpm_nvram_deletename: Some(cb_nvram_deletename),
                tpm_io_init: Some(cb_io_init),
                tpm_io_getlocality: Some(cb_io_getlocality),
                tpm_io_getphysicalpresence: Some(cb_io_getphysicalpresence),
            };

            let mut ready = false;
            unsafe {
                let rc1 = TPMLIB_ChooseTPMVersion(TPMLIB_TPM_VERSION_2);
                let rc2 = TPMLIB_RegisterCallbacks(&mut cbs);
                let _ = TPMLIB_SetBufferSize(CRB_DATA_BUF_SIZE as u32, ptr::null_mut(), ptr::null_mut());
                let rc3 = TPMLIB_MainInit();
                if rc1 == TPM_SUCCESS && rc2 == TPM_SUCCESS && rc3 == TPM_SUCCESS {
                    ready = true;
                    info!("tpm_crb: libtpms TPM 2.0 initialized (state={})", state_path.display());
                } else {
                    error!(
                        "tpm_crb: libtpms init failed (choose=0x{:x}, cb=0x{:x}, main=0x{:x})",
                        rc1, rc2, rc3
                    );
                }
            }

            let mut backend = Backend {
                ready,
                resp_buf: ptr::null_mut(),
                resp_buf_size: 0,
            };

            if backend.ready {
                // Firmware-equivalent TPM2_Startup(TPM_SU_CLEAR) + TPM2_SelfTest(YES).
                let mut startup = [
                    0x80u8, 0x01, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x01, 0x44, 0x00, 0x00,
                ];
                let mut out = [0u8; 64];
                if let Some(n) = backend.process_locked(&mut startup, &mut out) {
                    if n >= 10 {
                        let rc = u32::from_be_bytes([out[6], out[7], out[8], out[9]]);
                        info!("tpm_crb: TPM2_Startup(CLEAR) -> rc=0x{:08x}", rc);
                    }
                }
                let mut selftest = [
                    0x80u8, 0x01, 0x00, 0x00, 0x00, 0x0B, 0x00, 0x00, 0x01, 0x43, 0x01,
                ];
                if let Some(n) = backend.process_locked(&mut selftest, &mut out) {
                    if n >= 10 {
                        let rc = u32::from_be_bytes([out[6], out[7], out[8], out[9]]);
                        info!("tpm_crb: TPM2_SelfTest(YES) -> rc=0x{:08x}", rc);
                    }
                }
            }

            backend
        }

        fn process_locked(&mut self, cmd: &mut [u8], out: &mut [u8]) -> Option<usize> {
            if !self.ready || cmd.len() < 10 {
                return None;
            }
            let mut resp_len: u32 = 0;
            let rc = unsafe {
                TPMLIB_Process(
                    &mut self.resp_buf,
                    &mut resp_len,
                    &mut self.resp_buf_size,
                    cmd.as_mut_ptr(),
                    cmd.len() as u32,
                )
            };
            if rc != TPM_SUCCESS || self.resp_buf.is_null() || resp_len == 0 {
                error!("tpm_crb: TPMLIB_Process failed rc=0x{:x} len={}", rc, resp_len);
                return None;
            }
            if resp_len > self.resp_buf_size || (resp_len as usize) > out.len() {
                error!(
                    "tpm_crb: rejecting response len={} (alloc_size={}, out_cap={})",
                    resp_len,
                    self.resp_buf_size,
                    out.len()
                );
                return None;
            }
            let copy_len = resp_len as usize;
            unsafe {
                ptr::copy_nonoverlapping(self.resp_buf, out.as_mut_ptr(), copy_len);
            }
            Some(copy_len)
        }

        pub fn process(&mut self, cmd: &mut [u8], out: &mut [u8]) -> Option<usize> {
            let _guard = TPM_LOCK.lock().unwrap();
            self.process_locked(cmd, out)
        }
    }

    impl Drop for Backend {
        fn drop(&mut self) {
            let _guard = TPM_LOCK.lock().unwrap();
            if self.ready {
                unsafe { TPMLIB_Terminate() };
                self.ready = false;
            }
            if !self.resp_buf.is_null() {
                unsafe { libc::free(self.resp_buf as *mut libc::c_void) };
                self.resp_buf = ptr::null_mut();
                self.resp_buf_size = 0;
            }
        }
    }
}

#[cfg(not(all(target_os = "android", target_arch = "aarch64", feature = "tpm2_crb")))]
mod tpms_backend {
    use super::*;

    pub struct Backend;

    impl Backend {
        pub fn new(state_path: PathBuf) -> Self {
            warn!(
                "tpm_crb: --tpm2-state-path ({}) requested, but crosvm was built without feature \
                 'tpm2_crb'; using stub backend returning TPM_RC_FAILURE",
                state_path.display()
            );
            Backend
        }

        pub fn process(&mut self, _cmd: &mut [u8], out: &mut [u8]) -> Option<usize> {
            // Host-only fallback stub: TPM_RC_FAILURE (0x101)
            if out.len() >= 10 {
                out[..10].copy_from_slice(&[0x80, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x01]);
                return Some(10);
            }
            None
        }
    }
}

/// Read the architectural minimum data-cache line size in bytes from `CTR_EL0.DminLine`
/// (bits `[19:16]` encode `log2(words)`, where a word is 4 bytes).
#[cfg(target_arch = "aarch64")]
#[inline]
fn dcache_line_size() -> usize {
    let ctr: u64;
    // SAFETY: `CTR_EL0` is readable at EL0 on Linux/Android ARM64 (SCTLR_EL1.UCT=1).
    unsafe {
        core::arch::asm!(
            "mrs {0}, ctr_el0",
            out(reg) ctr,
            options(nomem, nostack, preserves_flags),
        );
    }
    let dmin_line = ((ctr >> 16) & 0xf) as u32;
    4usize << dmin_line
}

/// Flush and invalidate host data-cache lines covering a Gunyah-shared RAM page so
/// non-cacheable guest (`MmMapIoSpaceEx(..., PAGE_NOCACHE)`) writes/reads stay coherent.
#[inline]
fn cache_clean_invalidate(ptr: *const u8, len: usize) {
    #[cfg(target_arch = "aarch64")]
    // SAFETY: `dc civac` is permitted at EL0 on Linux/Android ARM64 (SCTLR_EL1.UCI=1) and
    // `ptr..ptr+len` is a valid readable/writable mapping obtained from `GuestMemory`.
    unsafe {
        let line = dcache_line_size();
        let start = (ptr as usize) & !(line - 1);
        let end = (ptr as usize).saturating_add(len);
        let mut addr = start;
        while addr < end {
            core::arch::asm!(
                "dc civac, {0}",
                in(reg) addr,
                options(nostack, preserves_flags),
            );
            addr += line;
        }
        core::arch::asm!("dsb sy", options(nostack, preserves_flags));
    }
    #[cfg(not(target_arch = "aarch64"))]
    let _ = (ptr, len);
}

/// TCG PC Client TPM 2.0 CRB MMIO / shared-RAM doorbell device.
pub struct TpmCrb {
    base_addr: u64,
    shared_buf: Option<(GuestMemory, GuestAddress)>,
    regs: [u8; CRB_DATA_BUF_OFFSET],
    data_buf: [u8; CRB_DATA_BUF_SIZE],
    backend: tpms_backend::Backend,
}

impl TpmCrb {
    pub fn new(
        base_addr: u64,
        shared_buf: Option<(GuestMemory, GuestAddress)>,
        state_path: PathBuf,
    ) -> Self {
        let backend = tpms_backend::Backend::new(state_path);
        let mut dev = TpmCrb {
            base_addr,
            shared_buf,
            regs: [0u8; CRB_DATA_BUF_OFFSET],
            data_buf: [0u8; CRB_DATA_BUF_SIZE],
            backend,
        };
        dev.init_regs();
        dev
    }

    fn write_u32_reg(&mut self, offset: usize, val: u32) {
        if offset + 4 <= self.regs.len() {
            self.regs[offset..offset + 4].copy_from_slice(&val.to_le_bytes());
        }
    }

    fn read_u32_reg(&self, offset: usize) -> u32 {
        if offset + 4 <= self.regs.len() {
            u32::from_le_bytes([
                self.regs[offset],
                self.regs[offset + 1],
                self.regs[offset + 2],
                self.regs[offset + 3],
            ])
        } else {
            0
        }
    }

    fn init_regs(&mut self) {
        self.regs.fill(0);
        let crb_base = self
            .shared_buf
            .as_ref()
            .map(|(_, gpa)| gpa.offset())
            .unwrap_or(self.base_addr);
        let buf_addr = crb_base + (CRB_DATA_BUF_OFFSET as u64);
        self.write_u32_reg(
            CRB_LOC_STATE,
            LOC_STATE_TPM_ESTABLISHED | LOC_STATE_TPM_REG_VALID_STS,
        );
        self.write_u32_reg(CRB_INTF_ID_LO, INTF_ID_LO_VAL);
        self.write_u32_reg(CRB_INTF_ID_HI, INTF_ID_HI_VAL);
        self.write_u32_reg(CRB_CTRL_EXT_LO, 0);
        self.write_u32_reg(CRB_CTRL_EXT_HI, 0);
        self.write_u32_reg(CRB_CTRL_STS, 0); // ready, no error
        self.write_u32_reg(CRB_CTRL_CMD_SIZE, CRB_DATA_BUF_SIZE as u32);
        self.write_u32_reg(CRB_CTRL_CMD_LADDR, buf_addr as u32);
        self.write_u32_reg(CRB_CTRL_CMD_HADDR, (buf_addr >> 32) as u32);
        self.write_u32_reg(CRB_CTRL_RSP_SIZE, CRB_DATA_BUF_SIZE as u32);
        self.write_u32_reg(CRB_CTRL_RSP_LADDR, buf_addr as u32);
        self.write_u32_reg(CRB_CTRL_RSP_HADDR, (buf_addr >> 32) as u32);

        if let Some((ref mem, gpa)) = self.shared_buf {
            let mut page = [0u8; TPM_CRB_MMIO_SIZE as usize];
            page[..CRB_DATA_BUF_OFFSET].copy_from_slice(&self.regs);
            if let Err(e) = mem.write_all_at_addr(&page, gpa) {
                error!("tpm_crb: failed to init shared CRB page at {:#x}: {}", gpa.offset(), e);
            } else if let Ok(ptr) = mem.get_host_address_range(gpa, TPM_CRB_MMIO_SIZE as usize) {
                cache_clean_invalidate(ptr, TPM_CRB_MMIO_SIZE as usize);
                info!(
                    "tpm_crb: initialized StartMethod=8 shared CRB page at gpa={:#x} (ctrl={:#x}, buf={:#x})",
                    gpa.offset(),
                    gpa.offset() + TPM_CRB_CTRL_AREA_OFFSET,
                    buf_addr,
                );
            }
        }
    }

    /// Process a Start Method 8 ACPI `_DSM` doorbell write against the Gunyah-shared CRB page.
    fn handle_shared_doorbell(&mut self) {
        let (mem, gpa) = match self.shared_buf.as_ref() {
            Some((m, g)) => (m.clone(), *g),
            None => return,
        };
        let host_ptr = match mem.get_host_address_range(gpa, TPM_CRB_MMIO_SIZE as usize) {
            Ok(p) => p,
            Err(e) => {
                error!("tpm_crb: shared CRB host addr error: {}", e);
                return;
            }
        };

        // Pull non-cacheable guest writes into host view.
        cache_clean_invalidate(host_ptr, TPM_CRB_MMIO_SIZE as usize);

        let read_u32 = |off: usize| -> u32 {
            let mut b = [0u8; 4];
            if mem.read_exact_at_addr(&mut b, gpa.unchecked_add(off as u64)).is_ok() {
                u32::from_le_bytes(b)
            } else {
                0
            }
        };
        let write_u32 = |off: usize, v: u32| {
            let _ = mem.write_all_at_addr(&v.to_le_bytes(), gpa.unchecked_add(off as u64));
        };

        let mut req = read_u32(CRB_CTRL_REQ);
        let mut sts = read_u32(CRB_CTRL_STS);
        let cancel = read_u32(CRB_CTRL_CANCEL);
        let start = read_u32(CRB_CTRL_START);

        if req & CTRL_REQ_CMD_READY != 0 {
            sts &= !CTRL_STS_TPM_IDLE;
            req = 0;
            write_u32(CRB_CTRL_STS, sts);
            write_u32(CRB_CTRL_REQ, req);
        } else if req & CTRL_REQ_GO_IDLE != 0 {
            sts |= CTRL_STS_TPM_IDLE;
            req = 0;
            write_u32(CRB_CTRL_STS, sts);
            write_u32(CRB_CTRL_REQ, req);
        }

        if cancel & 1 != 0 {
            write_u32(CRB_CTRL_START, 0);
        } else if start & 1 != 0 {
            let buf_gpa = gpa.unchecked_add(CRB_DATA_BUF_OFFSET as u64);
            if mem.read_exact_at_addr(&mut self.data_buf, buf_gpa).is_ok() {
                self.execute_command();
                let _ = mem.write_all_at_addr(&self.data_buf, buf_gpa);
            }
            write_u32(CRB_CTRL_STS, sts & !CTRL_STS_TPM_IDLE);
            write_u32(CRB_CTRL_START, 0);
        }

        // Push host response and cleared CRB control bits to PoC for non-cacheable guest reads.
        cache_clean_invalidate(host_ptr, TPM_CRB_MMIO_SIZE as usize);
    }

    fn execute_command(&mut self) {
        let cmd_len = u32::from_be_bytes([
            self.data_buf[2],
            self.data_buf[3],
            self.data_buf[4],
            self.data_buf[5],
        ]) as usize;

        if cmd_len < 10 || cmd_len > CRB_DATA_BUF_SIZE {
            warn!("tpm_crb: invalid TPM command length {}", cmd_len);
            // Return TPM_RC_COMMAND_SIZE (0x142)
            self.data_buf[..10]
                .copy_from_slice(&[0x80, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x42]);
            self.write_u32_reg(CRB_CTRL_START, 0);
            return;
        }

        let mut cmd_copy = self.data_buf[..cmd_len].to_vec();
        let mut resp = [0u8; CRB_DATA_BUF_SIZE];
        if let Some(n) = self.backend.process(&mut cmd_copy, &mut resp) {
            self.data_buf[..n].copy_from_slice(&resp[..n]);
        } else {
            self.data_buf[..10]
                .copy_from_slice(&[0x80, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x01, 0x01]);
        }
        self.write_u32_reg(CRB_CTRL_START, 0);
    }

    fn handle_reg_write_u32(&mut self, reg_off: usize, val: u32) {
        match reg_off {
            CRB_LOC_CTRL => {
                let mut loc_state = self.read_u32_reg(CRB_LOC_STATE);
                let mut loc_sts = self.read_u32_reg(CRB_LOC_STS);
                if val & LOC_CTRL_REQUEST_ACCESS != 0 {
                    loc_state |= LOC_STATE_LOC_ASSIGNED;
                    loc_sts |= LOC_STS_GRANTED;
                }
                if val & LOC_CTRL_RELINQUISH != 0 {
                    loc_state &= !LOC_STATE_LOC_ASSIGNED;
                    loc_sts &= !LOC_STS_GRANTED;
                }
                self.write_u32_reg(CRB_LOC_STATE, loc_state);
                self.write_u32_reg(CRB_LOC_STS, loc_sts);
                self.write_u32_reg(CRB_LOC_CTRL, 0);
            }
            CRB_CTRL_REQ => {
                let mut sts = self.read_u32_reg(CRB_CTRL_STS);
                if val & CTRL_REQ_CMD_READY != 0 {
                    sts &= !CTRL_STS_TPM_IDLE;
                } else if val & CTRL_REQ_GO_IDLE != 0 {
                    sts |= CTRL_STS_TPM_IDLE;
                }
                self.write_u32_reg(CRB_CTRL_STS, sts);
                self.write_u32_reg(CRB_CTRL_REQ, 0);
            }
            CRB_CTRL_CANCEL => {
                self.write_u32_reg(CRB_CTRL_CANCEL, 0);
            }
            CRB_CTRL_START => {
                if val & 1 != 0 {
                    self.write_u32_reg(CRB_CTRL_START, 1);
                    self.execute_command();
                } else {
                    self.write_u32_reg(CRB_CTRL_START, 0);
                }
            }
            CRB_CTRL_INT_ENABLE => {
                self.write_u32_reg(CRB_CTRL_INT_ENABLE, val);
            }
            CRB_CTRL_INT_STS => {
                let cur = self.read_u32_reg(CRB_CTRL_INT_STS);
                self.write_u32_reg(CRB_CTRL_INT_STS, cur & !val);
            }
            // CMD/RSP size & address registers are fixed to our 0x80..0xFFF buffer
            CRB_CTRL_CMD_SIZE | CRB_CTRL_CMD_LADDR | CRB_CTRL_CMD_HADDR | CRB_CTRL_RSP_SIZE
            | CRB_CTRL_RSP_LADDR | CRB_CTRL_RSP_HADDR => {}
            _ => {}
        }
    }
}

impl BusDevice for TpmCrb {
    fn device_id(&self) -> DeviceId {
        CrosvmDeviceId::TpmCrb.into()
    }

    fn debug_label(&self) -> String {
        "tpm-crb".to_owned()
    }

    fn read(&mut self, info: BusAccessInfo, data: &mut [u8]) {
        let off = info.offset as usize;
        if off >= CRB_DATA_BUF_OFFSET {
            let buf_off = off - CRB_DATA_BUF_OFFSET;
            if buf_off < self.data_buf.len() {
                let n = data.len().min(self.data_buf.len() - buf_off);
                data[..n].copy_from_slice(&self.data_buf[buf_off..buf_off + n]);
                if n < data.len() {
                    data[n..].fill(0);
                }
            } else {
                data.fill(0);
            }
            return;
        }
        for (i, b) in data.iter_mut().enumerate() {
            let pos = off + i;
            if pos < CRB_DATA_BUF_OFFSET {
                *b = self.regs[pos];
            } else if pos - CRB_DATA_BUF_OFFSET < self.data_buf.len() {
                *b = self.data_buf[pos - CRB_DATA_BUF_OFFSET];
            } else {
                *b = 0;
            }
        }
    }

    fn write(&mut self, info: BusAccessInfo, data: &[u8]) {
        if self.shared_buf.is_some() {
            self.handle_shared_doorbell();
            return;
        }
        let off = info.offset as usize;
        if off >= CRB_DATA_BUF_OFFSET {
            let buf_off = off - CRB_DATA_BUF_OFFSET;
            if buf_off < self.data_buf.len() {
                let n = data.len().min(self.data_buf.len() - buf_off);
                self.data_buf[buf_off..buf_off + n].copy_from_slice(&data[..n]);
            }
            return;
        }

        // Handle 4-byte or 8-byte aligned register writes cleanly.
        if data.len() == 4 && off % 4 == 0 {
            let val = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            self.handle_reg_write_u32(off, val);
        } else if data.len() == 8 && off % 4 == 0 {
            let lo = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            let hi = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
            self.handle_reg_write_u32(off, lo);
            self.handle_reg_write_u32(off + 4, hi);
        } else if !data.is_empty() {
            let reg_base = off & !3;
            let mut cur = self.read_u32_reg(reg_base).to_le_bytes();
            let shift = off - reg_base;
            let n = data.len().min(4 - shift);
            cur[shift..shift + n].copy_from_slice(&data[..n]);
            self.handle_reg_write_u32(reg_base, u32::from_le_bytes(cur));
        }
    }
}

impl Suspendable for TpmCrb {
    fn snapshot(&mut self) -> anyhow::Result<AnySnapshot> {
        AnySnapshot::to_any(())
    }

    fn restore(&mut self, _data: AnySnapshot) -> anyhow::Result<()> {
        Ok(())
    }

    fn sleep(&mut self) -> anyhow::Result<()> {
        Ok(())
    }

    fn wake(&mut self) -> anyhow::Result<()> {
        Ok(())
    }
}
