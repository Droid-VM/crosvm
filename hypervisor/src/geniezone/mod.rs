// Copyright 2023 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

pub mod geniezone_sys;

use std::cmp::Reverse;
use std::collections::BTreeMap;
use std::collections::BinaryHeap;
use std::convert::TryFrom;
use std::ffi::CString;
use std::mem::offset_of;
use std::os::raw::c_ulong;
use std::os::unix::prelude::OsStrExt;
use std::path::Path;
use std::path::PathBuf;
use std::sync::Arc;

use base::errno_result;
use base::error;
use base::ioctl;
use base::ioctl_with_mut_ref;
use base::ioctl_with_ref;
use base::ioctl_with_val;
use base::pagesize;
use base::AsRawDescriptor;
use base::Error;
use base::Event;
use base::FromRawDescriptor;
use base::MappedRegion;
use base::MemoryMapping;
use base::MemoryMappingBuilder;
use base::MmapError;
use base::Protection;
use base::RawDescriptor;
use base::Result;
use base::SafeDescriptor;
use cros_fdt::Fdt;
pub use geniezone_sys::*;
use libc::open;
use libc::EFAULT;
use libc::EINVAL;
use libc::EIO;
use libc::ENOENT;
use libc::ENOMEM;
use libc::ENOSPC;
use libc::ENOTSUP;
use libc::EOVERFLOW;
use libc::O_CLOEXEC;
use libc::O_RDWR;
use snapshot::AnySnapshot;
use sync::Mutex;
use vm_memory::GuestAddress;
use vm_memory::GuestMemory;
use vm_memory::MemoryRegionPurpose;

use crate::AArch64SysRegId;
use crate::BalloonEvent;
use crate::ClockState;
use crate::Config;
use crate::Datamatch;
use crate::DeviceKind;
use crate::Hypervisor;
use crate::HypervisorCap;
use crate::HypervisorKind;
use crate::IoEventAddress;
use crate::IoOperation;
use crate::IoParams;
use crate::MemCacheType;
use crate::MemSlot;
use crate::PsciVersion;
use crate::Vcpu;
use crate::VcpuAArch64;
use crate::VcpuExit;
use crate::VcpuFeature;
use crate::VcpuRegAArch64;
use crate::VcpuSignalHandle;
use crate::VcpuSignalHandleInner;
use crate::Vm;
use crate::VmAArch64;
use crate::VmCap;
use crate::PSCI_1_1;

impl Geniezone {
    /// Get the size of guest physical addresses (IPA) in bits.
    pub fn get_guest_phys_addr_bits(&self) -> u8 {
        ipa_bits(self)
    }
}

/// The IPA size in bits, asked of a GZVM device or VM fd.
///
/// Unlike KVM, GZVM_CHECK_EXTENSION takes a pointer to the capability, returns 0 when it knows it
/// and writes the value back through the pointer. Passing the capability by value fails with
/// EFAULT.
fn ipa_bits(fd: &dyn AsRawDescriptor) -> u8 {
    // The size to assume when the extension is not supported.
    const DEFAULT_IPA_BITS: u8 = 40;
    let mut cap: u64 = GZVM_CAP_ARM_VM_IPA_SIZE.into();
    // SAFETY:
    // Safe because the kernel reads and writes one u64 through the pointer, which outlives the
    // call, and we check the return value.
    let ret = unsafe { ioctl_with_mut_ref(fd, GZVM_CHECK_EXTENSION, &mut cap) };
    match u8::try_from(cap) {
        // 32 to 52 bits are what the architecture can describe; an untouched capability is not.
        Ok(bits) if ret == 0 && (32..=52).contains(&bits) => bits,
        _ => DEFAULT_IPA_BITS,
    }
}

impl GeniezoneVm {
    /// Does platform specific initialization for the GeniezoneVm.
    pub fn init_arch(&self, cfg: &Config) -> Result<()> {
        #[cfg(target_arch = "aarch64")]
        if cfg.mte {
            // SAFETY:
            // Safe because it does not take pointer arguments.
            unsafe {
                self.ctrl_geniezone_enable_capability(GeniezoneCap::ArmMte, &[0, 0, 0, 0, 0])
            }?;
        }
        Ok(())
    }

    /// Checks if a particular `VmCap` is available, or returns None if arch-independent
    /// Vm.check_capability() should handle the check.
    pub fn check_capability_arch(&self, _c: VmCap) -> Option<bool> {
        None
    }

    /// Arch-specific implementation of `Vm::get_pvclock`.  Always returns an error on AArch64.
    pub fn get_pvclock_arch(&self) -> Result<ClockState> {
        // TODO: Geniezone not support pvclock currently
        error!("Geniezone: not support get_pvclock_arch");
        Err(Error::new(EINVAL))
    }

    /// Arch-specific implementation of `Vm::set_pvclock`.  Always returns an error on AArch64.
    pub fn set_pvclock_arch(&self, _state: &ClockState) -> Result<()> {
        // TODO: Geniezone not support pvclock currently
        error!("Geniezone: not support set_pvclock_arch");
        Err(Error::new(EINVAL))
    }

    fn get_protected_vm_info(&self) -> Result<u64> {
        // SAFETY:
        // Safe because we allocated the struct and we know the kernel won't write beyond the end of
        // the struct or keep a pointer to it.
        let cap: gzvm_enable_cap = unsafe {
            self.ctrl_geniezone_enable_capability(
                GeniezoneCap::ArmProtectedVm,
                &[GZVM_CAP_ARM_PVM_GET_PVMFW_SIZE as u64, 0, 0, 0, 0],
            )
        }?;
        Ok(cap.args[1])
    }

    fn set_protected_vm_firmware_ipa(&self, fw_addr: GuestAddress) -> Result<()> {
        // SAFETY:
        // Safe because none of the args are pointers.
        unsafe {
            self.ctrl_geniezone_enable_capability(
                GeniezoneCap::ArmProtectedVm,
                &[GZVM_CAP_ARM_PVM_SET_PVMFW_IPA as u64, fw_addr.0, 0, 0, 0],
            )
        }?;
        Ok(())
    }
}

impl VmAArch64 for GeniezoneVm {
    fn get_hypervisor(&self) -> &dyn Hypervisor {
        &self.geniezone
    }

    fn load_protected_vm_firmware(
        &mut self,
        fw_addr: GuestAddress,
        fw_max_size: u64,
    ) -> Result<()> {
        let size: u64 = self.get_protected_vm_info()?;
        if size == 0 {
            Err(Error::new(EINVAL))
        } else {
            if size > fw_max_size {
                return Err(Error::new(ENOMEM));
            }
            self.set_protected_vm_firmware_ipa(fw_addr)
        }
    }

    fn create_vcpu(&self, id: usize) -> Result<Box<dyn VcpuAArch64>> {
        Ok(Box::new(GeniezoneVm::create_vcpu(self, id)?))
    }

    fn create_fdt(&self, _fdt: &mut Fdt, _phandles: &BTreeMap<&str, u32>) -> cros_fdt::Result<()> {
        Ok(())
    }

    fn init_arch(
        &self,
        _payload_entry_address: GuestAddress,
        fdt_address: GuestAddress,
        fdt_size: usize,
    ) -> Result<()> {
        let dtb_config = gzvm_dtb_config {
            dtb_addr: fdt_address.offset(),
            dtb_size: fdt_size.try_into().unwrap(),
        };
        // SAFETY:
        // Safe because we allocated the struct and we know the kernel will modify exactly the size
        // of the struct.
        let ret = unsafe { ioctl_with_ref(self, GZVM_SET_DTB_CONFIG, &dtb_config) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }
}

impl GeniezoneVcpu {
    /// The IPA size this VM was created with, read from the VM fd (qemu-gzvm does the same with
    /// `gzvm_vm_ioctl(GZVM_CHECK_EXTENSION, GZVM_CAP_ARM_VM_IPA_SIZE)`).
    #[cfg(target_arch = "aarch64")]
    fn guest_phys_addr_bits(&self) -> u8 {
        ipa_bits(&self.vm)
    }

    fn set_one_geniezone_reg_u64(
        &self,
        gzvm_reg_id: GeniezoneVcpuRegister,
        data: u64,
    ) -> Result<()> {
        self.set_one_geniezone_reg(gzvm_reg_id, data.to_ne_bytes().as_slice())
    }

    fn set_one_geniezone_reg(&self, gzvm_reg_id: GeniezoneVcpuRegister, data: &[u8]) -> Result<()> {
        let onereg = gzvm_one_reg {
            id: gzvm_reg_id.into(),
            addr: (data.as_ptr() as usize)
                .try_into()
                .expect("can't represent usize as u64"),
        };
        // SAFETY:
        // Safe because we allocated the struct and we know the kernel will read exactly the size of
        // the struct.
        let ret = unsafe { ioctl_with_ref(self, GZVM_SET_ONE_REG, &onereg) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    fn get_one_geniezone_reg_u64(&self, gzvm_reg_id: GeniezoneVcpuRegister) -> Result<u64> {
        let mut bytes = 0u64.to_ne_bytes();
        self.get_one_geniezone_reg(gzvm_reg_id, bytes.as_mut_slice())?;
        Ok(u64::from_ne_bytes(bytes))
    }

    fn get_one_geniezone_reg(
        &self,
        gzvm_reg_id: GeniezoneVcpuRegister,
        data: &mut [u8],
    ) -> Result<()> {
        let onereg = gzvm_one_reg {
            id: gzvm_reg_id.into(),
            addr: (data.as_mut_ptr() as usize)
                .try_into()
                .expect("can't represent usize as u64"),
        };

        // SAFETY:
        // Safe because we allocated the struct and we know the kernel will read exactly the size of
        // the struct.
        let ret = unsafe { ioctl_with_ref(self, GZVM_GET_ONE_REG, &onereg) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }
}

#[allow(dead_code)]
/// GZVM registers as used by the `GET_ONE_REG`/`SET_ONE_REG` ioctl API
pub enum GeniezoneVcpuRegister {
    /// General Purpose Registers X0-X30
    X(u8),
    /// Stack Pointer
    Sp,
    /// Program Counter
    Pc,
    /// Processor State
    Pstate,
    /// FP & SIMD Registers V0-V31
    V(u8),
    /// Geniezone Firmware Pseudo-Registers
    Firmware(u16),
    /// System Registers
    System(AArch64SysRegId),
    /// CCSIDR_EL1 Demultiplexed by CSSELR_EL1
    Ccsidr(u8),
}

/// Gives the `u64` register ID expected by the `GET_ONE_REG`/`SET_ONE_REG` ioctl API.
impl From<GeniezoneVcpuRegister> for u64 {
    fn from(register: GeniezoneVcpuRegister) -> Self {
        const fn reg(size: u64, kind: u64, fields: u64) -> u64 {
            GZVM_REG_ARM64 | size | kind | fields
        }

        const fn gzvm_regs_reg(size: u64, offset: usize) -> u64 {
            let offset = offset / std::mem::size_of::<u32>();

            reg(size, GZVM_REG_ARM_CORE as u64, offset as u64)
        }

        const fn gzvm_reg(offset: usize) -> u64 {
            gzvm_regs_reg(GZVM_REG_SIZE_U64, offset)
        }

        fn spsr_reg(spsr_reg: u32) -> u64 {
            let n = std::mem::size_of::<u64>() * (spsr_reg as usize);
            gzvm_reg(offset_of!(gzvm_regs, spsr) + n)
        }

        fn user_pt_reg(offset: usize) -> u64 {
            gzvm_regs_reg(GZVM_REG_SIZE_U64, offset_of!(gzvm_regs, regs) + offset)
        }

        fn user_fpsimd_state_reg(size: u64, offset: usize) -> u64 {
            gzvm_regs_reg(size, offset_of!(gzvm_regs, fp_regs) + offset)
        }

        const fn reg_u64(kind: u64, fields: u64) -> u64 {
            reg(GZVM_REG_SIZE_U64, kind, fields)
        }

        const fn demux_reg(size: u64, index: u64, value: u64) -> u64 {
            let index =
                (index << GZVM_REG_ARM_DEMUX_ID_SHIFT) & (GZVM_REG_ARM_DEMUX_ID_MASK as u64);
            let value =
                (value << GZVM_REG_ARM_DEMUX_VAL_SHIFT) & (GZVM_REG_ARM_DEMUX_VAL_MASK as u64);

            reg(size, GZVM_REG_ARM_DEMUX as u64, index | value)
        }

        match register {
            GeniezoneVcpuRegister::X(n @ 0..=30) => {
                let n = std::mem::size_of::<u64>() * (n as usize);

                user_pt_reg(offset_of!(user_pt_regs, regs) + n)
            }
            GeniezoneVcpuRegister::X(n) => {
                unreachable!("invalid GeniezoneVcpuRegister Xn index: {n}")
            }
            GeniezoneVcpuRegister::Sp => user_pt_reg(offset_of!(user_pt_regs, sp)),
            GeniezoneVcpuRegister::Pc => user_pt_reg(offset_of!(user_pt_regs, pc)),
            GeniezoneVcpuRegister::Pstate => user_pt_reg(offset_of!(user_pt_regs, pstate)),
            GeniezoneVcpuRegister::V(n @ 0..=31) => {
                let n = std::mem::size_of::<u128>() * (n as usize);
                user_fpsimd_state_reg(GZVM_REG_SIZE_U128, offset_of!(user_fpsimd_state, vregs) + n)
            }
            GeniezoneVcpuRegister::V(n) => {
                unreachable!("invalid GeniezoneVcpuRegister Vn index: {n}")
            }
            GeniezoneVcpuRegister::System(AArch64SysRegId::FPSR) => {
                user_fpsimd_state_reg(GZVM_REG_SIZE_U32, offset_of!(user_fpsimd_state, fpsr))
            }
            GeniezoneVcpuRegister::System(AArch64SysRegId::FPCR) => {
                user_fpsimd_state_reg(GZVM_REG_SIZE_U32, offset_of!(user_fpsimd_state, fpcr))
            }
            GeniezoneVcpuRegister::System(AArch64SysRegId::SPSR_EL1) => spsr_reg(0),
            GeniezoneVcpuRegister::System(AArch64SysRegId::SPSR_abt) => spsr_reg(1),
            GeniezoneVcpuRegister::System(AArch64SysRegId::SPSR_und) => spsr_reg(2),
            GeniezoneVcpuRegister::System(AArch64SysRegId::SPSR_irq) => spsr_reg(3),
            GeniezoneVcpuRegister::System(AArch64SysRegId::SPSR_fiq) => spsr_reg(4),
            GeniezoneVcpuRegister::System(AArch64SysRegId::SP_EL1) => {
                gzvm_reg(offset_of!(gzvm_regs, sp_el1))
            }
            GeniezoneVcpuRegister::System(AArch64SysRegId::ELR_EL1) => {
                gzvm_reg(offset_of!(gzvm_regs, elr_el1))
            }
            GeniezoneVcpuRegister::System(sysreg) => {
                reg_u64(GZVM_REG_ARM64_SYSREG.into(), sysreg.encoded().into())
            }
            GeniezoneVcpuRegister::Firmware(n) => reg_u64(GZVM_REG_ARM, n.into()),
            GeniezoneVcpuRegister::Ccsidr(n) => demux_reg(GZVM_REG_SIZE_U32, 0, n.into()),
        }
    }
}

impl From<VcpuRegAArch64> for GeniezoneVcpuRegister {
    fn from(reg: VcpuRegAArch64) -> Self {
        match reg {
            VcpuRegAArch64::X(n @ 0..=30) => Self::X(n),
            VcpuRegAArch64::X(n) => unreachable!("invalid VcpuRegAArch64 index: {n}"),
            VcpuRegAArch64::Sp => Self::Sp,
            VcpuRegAArch64::Pc => Self::Pc,
            VcpuRegAArch64::Pstate => Self::Pstate,
            VcpuRegAArch64::System(sysreg) => Self::System(sysreg),
        }
    }
}

/// Guest-visible CPU ID registers on GenieZone.
///
/// GZVM passes the host ID registers through to the guest by default.  That means the guest sees
/// whatever the physical core reports: SVE/SME (which GZVM does not virtualise), a PMU it cannot
/// use, and a PARANGE that may exceed the IPA size the VM was created with.  qemu-gzvm solves
/// this by probing the host's ID registers and writing masked values back with
/// GZVM_SET_ONE_REG (`gzvm_arch_set_id_regs`); this is the same list and the same masks.
///
/// GZVM_GET_ONE_REG is not implemented by the kernel driver, so the host values are read with
/// MRS (Linux traps the ID registers for EL0 when HWCAP_CPUID is set) from one pinned CPU and
/// cached, so every vCPU of the VM is modelled consistently even on big.LITTLE hosts.
///
/// GZVM also rejects ID-register writes on secondary vCPUs, which are created powered off and
/// get the host's registers when PSCI brings them up.  Only the boot vCPU is programmed here;
/// this is the same limitation qemu-gzvm documents (the secondaries may report different
/// feature bits, e.g. MPAMIDR, but the boot CPU's CTR_EL0 and PMU masking are what matter).
#[cfg(target_arch = "aarch64")]
mod guest_id_regs {
    use std::sync::OnceLock;

    use base::warn;

    use super::*;
    use crate::VcpuAArch64;
    use crate::VcpuRegAArch64;

    const ID_AA64PFR0_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 4, 0);
    const ID_AA64PFR1_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 4, 1);
    const ID_AA64ZFR0_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 4, 4);
    const ID_AA64SMFR0_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 4, 5);
    const ID_AA64DFR0_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 5, 0);
    const ID_AA64MMFR0_EL1: AArch64SysRegId = AArch64SysRegId::new_unchecked(3, 0, 0, 7, 0);

    /// Read one host ID register with MRS.  `S3_0_C0_C4_4`-style encodings are used for the
    /// newer registers whose names the assembler in some toolchains does not know.
    macro_rules! read {
        ($out:ident, $op0:expr, $op1:expr, $crn:expr, $crm:expr, $op2:expr, $enc:literal) => {{
            let value: u64;
            // SAFETY: MRS of an ID register is allowed at EL0 when HWCAP_CPUID is set; the
            // caller checks that before probing.  Options say this neither reads memory nor
            // clobbers flags.
            unsafe {
                core::arch::asm!(
                    concat!("mrs {value}, ", $enc),
                    value = out(reg) value,
                    options(nomem, nostack, preserves_flags),
                );
            }
            $out.push((
                AArch64SysRegId::new_unchecked($op0, $op1, $crn, $crm, $op2),
                value,
            ));
        }};
    }

    fn hwcap_cpuid() -> bool {
        // SAFETY: getauxval is a plain libc call with no pointer arguments.
        let hwcap = unsafe { libc::getauxval(libc::AT_HWCAP) };
        hwcap & (1 << 11) != 0 // HWCAP_CPUID
    }

    fn parse_kernel_version(release: &str) -> Option<(u32, u32)> {
        let mut parts = release.split('.');
        let major = parts.next()?.parse::<u32>().ok()?;
        let minor_str: String = parts
            .next()?
            .chars()
            .take_while(|c| c.is_ascii_digit())
            .collect();
        let minor = minor_str.parse::<u32>().ok()?;
        Some((major, minor))
    }

    fn host_kernel_version() -> Option<(u32, u32)> {
        // SAFETY: utsname is plain old data; libc::uname writes a NUL-terminated release string.
        let (rc, uts) = unsafe {
            let mut uts: libc::utsname = std::mem::zeroed();
            let rc = libc::uname(&mut uts);
            (rc, uts)
        };
        if rc != 0 {
            return None;
        }
        // SAFETY: uts.release is a NUL-terminated C string populated by uname(2).
        let release = unsafe { std::ffi::CStr::from_ptr(uts.release.as_ptr()) }
            .to_str()
            .ok()?;
        parse_kernel_version(release)
    }

    /// The ID registers qemu-gzvm's GZVM_ID_REG_LIST writes, in the same order.  MIDR_EL1 and
    /// REVIDR_EL1 are not in that list: they are read-only to the guest and GZVM does not
    /// virtualise them (qemu-gzvm does not write them either).
    fn probe_host() -> Vec<(AArch64SysRegId, u64)> {
        let kernel = host_kernel_version();
        let at_least = |maj: u32, min: u32| kernel.is_some_and(|(m, n)| (m, n) >= (maj, min));
        let mut regs = Vec::with_capacity(16);
        read!(regs, 3, 0, 0, 4, 0, "S3_0_C0_C4_0"); // ID_AA64PFR0_EL1
        read!(regs, 3, 0, 0, 4, 1, "S3_0_C0_C4_1"); // ID_AA64PFR1_EL1
        // ZFR0 and SMFR0 are unconditionally zeroed for the guest, so avoid trapping MRS
        // on older kernels that do not emulate SVE/SME ID registers at EL0.
        regs.push((ID_AA64ZFR0_EL1, 0));
        regs.push((ID_AA64SMFR0_EL1, 0));
        read!(regs, 3, 0, 0, 5, 0, "S3_0_C0_C5_0"); // ID_AA64DFR0_EL1
        read!(regs, 3, 0, 0, 5, 1, "S3_0_C0_C5_1"); // ID_AA64DFR1_EL1
        read!(regs, 3, 0, 0, 5, 4, "S3_0_C0_C5_4"); // ID_AA64AFR0_EL1
        read!(regs, 3, 0, 0, 5, 5, "S3_0_C0_C5_5"); // ID_AA64AFR1_EL1
        read!(regs, 3, 0, 0, 6, 0, "S3_0_C0_C6_0"); // ID_AA64ISAR0_EL1
        read!(regs, 3, 0, 0, 6, 1, "S3_0_C0_C6_1"); // ID_AA64ISAR1_EL1
        if at_least(5, 15) {
            read!(regs, 3, 0, 0, 6, 2, "S3_0_C0_C6_2"); // ID_AA64ISAR2_EL1
        }
        read!(regs, 3, 0, 0, 7, 0, "S3_0_C0_C7_0"); // ID_AA64MMFR0_EL1
        read!(regs, 3, 0, 0, 7, 1, "S3_0_C0_C7_1"); // ID_AA64MMFR1_EL1
        read!(regs, 3, 0, 0, 7, 2, "S3_0_C0_C7_2"); // ID_AA64MMFR2_EL1
        if at_least(6, 2) {
            read!(regs, 3, 0, 0, 7, 3, "S3_0_C0_C7_3"); // ID_AA64MMFR3_EL1
        }
        read!(regs, 3, 3, 0, 0, 1, "S3_3_C0_C0_1"); // CTR_EL0
        regs
    }

    fn host_regs() -> Option<&'static [(AArch64SysRegId, u64)]> {
        static HOST_ID_REGS: OnceLock<Option<Vec<(AArch64SysRegId, u64)>>> = OnceLock::new();
        HOST_ID_REGS
            .get_or_init(|| {
                if !hwcap_cpuid() {
                    return None;
                }
                // Probe on one CPU so MIDR (sysfs cpu0) and the feature registers describe the
                // same core; restore the affinity before returning.
                let saved = base::get_cpu_affinity().ok();
                if let Some(first) = saved.as_ref().and_then(|cpus| cpus.first().copied()) {
                    let _ = base::set_cpu_affinity([first]);
                }
                let regs = probe_host();
                if let Some(saved) = saved {
                    let _ = base::set_cpu_affinity(saved);
                }
                if regs.is_empty() {
                    None
                } else {
                    Some(regs)
                }
            })
            .as_deref()
    }

    /// Round an IPA size down to the ID_AA64MMFR0.PARANGE encoding (qemu-gzvm's
    /// `round_down_to_parange_index`).
    fn parange_index(ipa_bits: u8) -> u64 {
        match ipa_bits {
            // Largest pamax_map entry (32, 36, 40, 42, 44, 48, 52) not above ipa_bits.
            0..=35 => 0,
            36..=39 => 1,
            40..=41 => 2,
            42..=43 => 3,
            44..=47 => 4,
            48..=51 => 5,
            _ => 6,
        }
    }

    /// Mask one host ID-register value into what the guest may see (qemu-gzvm's
    /// `gzvm_mask_sve_sme` / `gzvm_mask_pmu` / `gzvm_override_ipa_size`).
    fn masked_id_reg(id: AArch64SysRegId, host_value: u64, parange: u64) -> u64 {
        let mut value = host_value;
        if id == ID_AA64PFR0_EL1 {
            // SVE is not virtualised by GZVM (crosvm reports VmCap::Sve = false).
            value &= !(0xfu64 << 32);
        } else if id == ID_AA64PFR1_EL1 {
            // SME and NMI are not virtualised by GZVM.
            value &= !((0xfu64 << 24) | (0xfu64 << 36));
        } else if id == ID_AA64DFR0_EL1 {
            // No PMU: crosvm reports HypervisorCap::ArmPmuV3 = false and does not expose a
            // PMU node, so a guest that saw PMUVER != 0 would program a missing PMU.
            value &= !(0xfu64 << 8);
        } else if id == ID_AA64ZFR0_EL1 || id == ID_AA64SMFR0_EL1 {
            value = 0;
        } else if id == ID_AA64MMFR0_EL1 {
            // Linux marks PARANGE as FTR_HIDDEN for EL0 MRS (reading 0), while a host
            // exposing a larger PARANGE must still not exceed the VM's stage-2 IPA width.
            // Override PARANGE directly with the VM's configured IPA encoding.
            value = (value & !0xfu64) | (parange & 0xfu64);
        }
        value
    }

    /// Mask and write the guest ID registers of the boot vCPU.  Failures are warnings: qemu-gzvm
    /// does the same, so a kernel that rejects a register does not stop the VM from booting.
    pub(super) fn apply(vcpu: &GeniezoneVcpu) {
        let Some(host) = host_regs() else {
            warn!("geniezone: cannot probe host ID registers; guest keeps GZVM defaults");
            return;
        };
        let parange = parange_index(vcpu.guest_phys_addr_bits());
        let mut failed = 0u32;
        for (id, host_value) in host {
            let value = masked_id_reg(*id, *host_value, parange);
            if let Err(e) = vcpu.set_one_reg(VcpuRegAArch64::System(*id), value) {
                failed += 1;
                warn!(
                    "geniezone: failed to set ID register {id:?} (value {value:#x}): {e}",
                );
            }
        }
        if failed > 0 {
            warn!(
                "geniezone: {failed}/{} ID register writes failed; guest ID registers are only \
                 partially masked",
                host.len()
            );
        } else {
            base::info!(
                "geniezone: wrote {} masked ID registers to the boot vCPU (PMU/SVE/SME/NMI \
                 cleared, PARANGE={})",
                host.len(),
                parange
            );
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        const MASK4: u64 = 0xf;

        #[test]
        fn masks_sve_sme_nmi() {
            let pfr0 = masked_id_reg(ID_AA64PFR0_EL1, 0x0001_0001_0011_0011, 5);
            assert_eq!(pfr0 & (MASK4 << 32), 0, "SVE must be cleared");
            assert_eq!(
                pfr0 & !(MASK4 << 32),
                0x0001_0001_0011_0011 & !(MASK4 << 32)
            );

            let pfr1 = masked_id_reg(ID_AA64PFR1_EL1, 0x0000_00ff_0000_00ff, 5);
            assert_eq!(pfr1 & (MASK4 << 24), 0, "SME must be cleared");
            assert_eq!(pfr1 & (MASK4 << 36), 0, "NMI must be cleared");
            assert_eq!(
                pfr1 & !((MASK4 << 24) | (MASK4 << 36)),
                0x0000_00ff_0000_00ff & !((MASK4 << 24) | (MASK4 << 36))
            );
        }

        #[test]
        fn masks_pmu() {
            let dfr0 = masked_id_reg(ID_AA64DFR0_EL1, 0x0000_0000_0000_0706, 5);
            assert_eq!(dfr0 & (MASK4 << 8), 0, "PMUVER must be cleared");
            assert_eq!(dfr0 & !(MASK4 << 8), 0x706 & !(MASK4 << 8));
        }

        #[test]
        fn zeroes_zfr0_and_smfr0() {
            assert_eq!(masked_id_reg(ID_AA64ZFR0_EL1, u64::MAX, 5), 0);
            assert_eq!(masked_id_reg(ID_AA64SMFR0_EL1, u64::MAX, 5), 0);
        }

        #[test]
        fn sets_parange_to_vm_ipa() {
            // PARANGE is bits 3:0.  EL0 MRS reads 0 (FTR_HIDDEN); IPA 48 bits -> index 5.
            assert_eq!(
                masked_id_reg(ID_AA64MMFR0_EL1, 0x2000_0111_ff00_0000, 5),
                0x2000_0111_ff00_0005
            );
            // A host reporting 6 (52 bits) is clamped down to a 40-bit VM's index 2.
            assert_eq!(
                masked_id_reg(ID_AA64MMFR0_EL1, 0x2000_0111_ff00_0006, 2),
                0x2000_0111_ff00_0002
            );
        }

        #[test]
        fn leaves_other_registers_alone() {
            let isar0 = 0x0021_1111_1021_2120;
            assert_eq!(
                masked_id_reg(AArch64SysRegId::new_unchecked(3, 0, 0, 6, 0), isar0, 5),
                isar0
            );
        }

        #[test]
        fn parange_index_rounds_down() {
            assert_eq!(parange_index(32), 0);
            assert_eq!(parange_index(35), 0);
            assert_eq!(parange_index(36), 1);
            assert_eq!(parange_index(40), 2);
            assert_eq!(parange_index(48), 5);
            assert_eq!(parange_index(52), 6);
            assert_eq!(parange_index(64), 6);
        }

        #[test]
        fn parses_android_kernel_versions() {
            assert_eq!(
                parse_kernel_version("5.10.209-android12-9-00001-g12345"),
                Some((5, 10))
            );
            assert_eq!(
                parse_kernel_version("5.15.148-android13-8"),
                Some((5, 15))
            );
            assert_eq!(
                parse_kernel_version("6.6.30-android15-8-gabcdef"),
                Some((6, 6))
            );
            assert_eq!(parse_kernel_version("6.12-rc1"), Some((6, 12)));
        }
    }
}

impl VcpuAArch64 for GeniezoneVcpu {
    fn init(&self, features: &[VcpuFeature]) -> Result<()> {
        // GZVM initialises secondary vCPUs in the PSCI powered-off state and rejects
        // GZVM_SET_ONE_REG of their ID registers (qemu-gzvm's gzvm_arch_put_registers notes
        // EINVAL from the first ID register write on every secondary). Only the boot vCPU is
        // programmed; `PowerOff` is set exactly for the others.
        #[cfg(target_arch = "aarch64")]
        if !features.contains(&VcpuFeature::PowerOff) {
            guest_id_regs::apply(self);
        }
        #[cfg(not(target_arch = "aarch64"))]
        let _ = features;
        Ok(())
    }

    fn init_pmu(&self, _irq: u64) -> Result<()> {
        // TODO: Geniezone not support pmu currently
        // temporary return ok since aarch64/src/lib.rs will use this
        Ok(())
    }

    fn has_pvtime_support(&self) -> bool {
        // TODO: Geniezone not support pvtime currently
        false
    }

    fn init_pvtime(&self, _pvtime_ipa: u64) -> Result<()> {
        // TODO: Geniezone not support pvtime currently
        error!("Geniezone: not support init_pvtime");
        Err(Error::new(EINVAL))
    }

    fn set_one_reg(&self, reg_id: VcpuRegAArch64, data: u64) -> Result<()> {
        self.set_one_geniezone_reg_u64(GeniezoneVcpuRegister::from(reg_id), data)
    }

    fn get_one_reg(&self, reg_id: VcpuRegAArch64) -> Result<u64> {
        self.get_one_geniezone_reg_u64(GeniezoneVcpuRegister::from(reg_id))
    }

    fn set_vector_reg(&self, _reg_num: u8, _data: u128) -> Result<()> {
        unimplemented!()
    }

    fn get_vector_reg(&self, _reg_num: u8) -> Result<u128> {
        unimplemented!()
    }

    fn get_psci_version(&self) -> Result<PsciVersion> {
        // GZVM implements PSCI 1.1 (qemu-gzvm sets psci_version = PSCI_VERSION_1_1 under
        // GZVM). The FDT advertises the backward-compatible `arm,psci-1.0` +
        // `arm,psci-0.2` compatibles through psci_compatible().
        Ok(PSCI_1_1)
    }

    fn get_max_hw_bps(&self) -> Result<usize> {
        // TODO: Geniezone not support gdb currently
        error!("Geniezone: not support get_max_hw_bps");
        Err(Error::new(EINVAL))
    }

    fn get_system_regs(&self) -> Result<BTreeMap<AArch64SysRegId, u64>> {
        error!("Geniezone: not support get_system_regs");
        Err(Error::new(EINVAL))
    }

    fn get_cache_info(&self) -> Result<BTreeMap<u8, u64>> {
        error!("Geniezone: not support get_cache_info");
        Err(Error::new(EINVAL))
    }

    fn set_cache_info(&self, _cache_info: BTreeMap<u8, u64>) -> Result<()> {
        error!("Geniezone: not support set_cache_info");
        Err(Error::new(EINVAL))
    }

    fn hypervisor_specific_snapshot(&self) -> anyhow::Result<AnySnapshot> {
        // TODO: Geniezone not support gdb currently
        Err(anyhow::anyhow!(
            "Geniezone: not support hypervisor_specific_snapshot"
        ))
    }

    fn hypervisor_specific_restore(&self, _data: AnySnapshot) -> anyhow::Result<()> {
        // TODO: Geniezone not support gdb currently
        Err(anyhow::anyhow!(
            "Geniezone: not support hypervisor_specific_restore"
        ))
    }

    fn set_guest_debug(&self, _addrs: &[GuestAddress], _enable_singlestep: bool) -> Result<()> {
        // TODO: Geniezone not support gdb currently
        error!("Geniezone: not support set_guest_debug");
        Err(Error::new(EINVAL))
    }
}

// Wrapper around GZVM_SET_USER_MEMORY_REGION ioctl, which creates, modifies, or deletes a mapping
// from guest physical to host user pages.
//
// SAFETY:
// Safe when the guest regions are guaranteed not to overlap.
unsafe fn set_user_memory_region(
    descriptor: &SafeDescriptor,
    slot: MemSlot,
    _read_only: bool,
    _log_dirty_pages: bool,
    guest_addr: u64,
    memory_size: u64,
    userspace_addr: *mut u8,
    flags: u32,
) -> Result<()> {
    let region = gzvm_userspace_memory_region {
        slot,
        flags,
        guest_phys_addr: guest_addr,
        memory_size,
        userspace_addr: userspace_addr as u64,
    };

    let ret = ioctl_with_ref(descriptor, GZVM_SET_USER_MEMORY_REGION, &region);
    if ret == 0 {
        Ok(())
    } else {
        errno_result()
    }
}

/// Helper function to determine the size in bytes of a dirty log bitmap for the given memory region
/// size.
///
/// # Arguments
///
/// * `size` - Number of bytes in the memory region being queried.
pub fn dirty_log_bitmap_size(size: usize) -> usize {
    let page_size = pagesize();
    (((size + page_size - 1) / page_size) + 7) / 8
}

pub struct Geniezone {
    geniezone: SafeDescriptor,
}

#[repr(u32)]
pub enum GeniezoneCap {
    ArmMte,
    ArmProtectedVm = GZVM_CAP_ARM_PROTECTED_VM,
}

impl Geniezone {
    pub fn new_with_path(device_path: &Path) -> Result<Geniezone> {
        let c_path = CString::new(device_path.as_os_str().as_bytes()).unwrap();
        // SAFETY:
        // Open calls are safe because we give a nul-terminated string and verify the result.
        let ret = unsafe { open(c_path.as_ptr(), O_RDWR | O_CLOEXEC) };
        if ret < 0 {
            return errno_result();
        }
        Ok(Geniezone {
            // SAFETY:
            // Safe because we verify that ret is valid and we own the fd.
            geniezone: unsafe { SafeDescriptor::from_raw_descriptor(ret) },
        })
    }

    /// Opens `/dev/gzvm/` and returns a gzvm object on success.
    pub fn new() -> Result<Geniezone> {
        Geniezone::new_with_path(&PathBuf::from("/dev/gzvm"))
    }

    /// Gets the size of the mmap required to use vcpu's `gzvm_vcpu_run` structure.
    pub fn get_vcpu_mmap_size(&self) -> Result<usize> {
        // We don't use mmap, return sizeof(gzvm_vcpu_run) directly
        let res = std::mem::size_of::<gzvm_vcpu_run>();
        Ok(res)
    }
}

impl AsRawDescriptor for Geniezone {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        self.geniezone.as_raw_descriptor()
    }
}

impl Hypervisor for Geniezone {
    fn try_clone(&self) -> Result<Self> {
        Ok(Geniezone {
            geniezone: self.geniezone.try_clone()?,
        })
    }

    fn check_capability(&self, cap: HypervisorCap) -> bool {
        match cap {
            HypervisorCap::UserMemory => true,
            HypervisorCap::ArmPmuV3 => false,
            HypervisorCap::ImmediateExit => true,
            // GenieZone is not a protected VM: guest RAM is mapped directly into the
            // host (see GeniezoneVm::new), so there is no bounce pool to reserve and
            // simplefb can live at its fixed MMIO address instead of the end of RAM
            // (cf. qemu-gzvm, which has no swiotlb for GZVM).
            HypervisorCap::StaticSwiotlbAllocationRequired => false,
            HypervisorCap::HypervisorInitializedBootContext => false,
            HypervisorCap::S390UserSigp | HypervisorCap::TscDeadlineTimer => false,
        }
    }
}

/// A wrapper around creating and using a Geniezone VM.
pub struct GeniezoneVm {
    geniezone: Geniezone,
    vm: SafeDescriptor,
    guest_mem: GuestMemory,
    mem_regions: Arc<Mutex<BTreeMap<MemSlot, Box<dyn MappedRegion>>>>,
    /// A min heap of MemSlot numbers that were used and then removed and can now be re-used
    mem_slot_gaps: Arc<Mutex<BinaryHeap<Reverse<MemSlot>>>>,
}

impl GeniezoneVm {
    /// Constructs a new `GeniezoneVm` using the given `Geniezone` instance.
    pub fn new(geniezone: &Geniezone, guest_mem: GuestMemory, cfg: Config) -> Result<GeniezoneVm> {
        // SAFETY:
        // Safe because we know gzvm is a real gzvm fd as this module is the only one that can make
        // gzvm objects.
        let ret = unsafe { ioctl(geniezone, GZVM_CREATE_VM) };
        if ret < 0 {
            return errno_result();
        }
        // SAFETY:
        // Safe because we verify that ret is valid and we own the fd.
        let vm_descriptor = unsafe { SafeDescriptor::from_raw_descriptor(ret) };
        for region in guest_mem.regions() {
            let flags = match region.options.purpose {
                MemoryRegionPurpose::Bios => GZVM_USER_MEM_REGION_GUEST_MEM,
                // DroidVM GpuPool is a Gunyah concept; treat as plain guest memory here.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::GpuPool => GZVM_USER_MEM_REGION_GUEST_MEM,
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::GpuPoolGuest => GZVM_USER_MEM_REGION_GUEST_MEM,
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::Drm2KgslPool => GZVM_USER_MEM_REGION_GUEST_MEM,
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::VenusPool => GZVM_USER_MEM_REGION_GUEST_MEM,
                // The virtio-media pools are Gunyah concepts too; plain guest memory here.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::MediaPool => GZVM_USER_MEM_REGION_GUEST_MEM,
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::MediaPoolGuest => GZVM_USER_MEM_REGION_GUEST_MEM,
                // Growable pools are a Gunyah-protected concept; here it is ordinary guest memory
                // and its pre_alloc/step are ignored, same as every other pool on this backend.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::DynamicTestPool => GZVM_USER_MEM_REGION_GUEST_MEM,
                // Pseudo-unprotected is a Gunyah shape; here guest RAM is guest RAM and the
                // handoff page is a page nobody needs to hand anything over through.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::SharedGuestRam => GZVM_USER_MEM_REGION_GUEST_MEM,
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                MemoryRegionPurpose::ShimHandoff => GZVM_USER_MEM_REGION_GUEST_MEM,
                MemoryRegionPurpose::GuestMemoryRegion => GZVM_USER_MEM_REGION_GUEST_MEM,
                MemoryRegionPurpose::ProtectedFirmwareRegion => GZVM_USER_MEM_REGION_PROTECT_FW,
                MemoryRegionPurpose::ReservedMemory => GZVM_USER_MEM_REGION_GUEST_MEM,
                MemoryRegionPurpose::SharedFramebuffer => GZVM_USER_MEM_REGION_GUEST_MEM,
                MemoryRegionPurpose::PciBootFramebuffer => GZVM_USER_MEM_REGION_GUEST_MEM,
                MemoryRegionPurpose::StaticSwiotlbRegion => GZVM_USER_MEM_REGION_STATIC_SWIOTLB,
            };
            // SAFETY:
            // Safe because the guest regions are guaranteed not to overlap.
            unsafe {
                set_user_memory_region(
                    &vm_descriptor,
                    region.index as MemSlot,
                    false,
                    false,
                    region.guest_addr.offset(),
                    region.size as u64,
                    region.host_addr as *mut u8,
                    flags,
                )
            }?;
        }

        let vm = GeniezoneVm {
            geniezone: geniezone.try_clone()?,
            vm: vm_descriptor,
            guest_mem,
            mem_regions: Arc::new(Mutex::new(BTreeMap::new())),
            mem_slot_gaps: Arc::new(Mutex::new(BinaryHeap::new())),
        };
        vm.init_arch(&cfg)?;
        Ok(vm)
    }

    fn create_vcpu(&self, id: usize) -> Result<GeniezoneVcpu> {
        // run is a data stucture shared with ko and geniezone
        let run_mmap_size = self.geniezone.get_vcpu_mmap_size()?;

        let fd =
            // SAFETY:
            // Safe because we know that our file is a VM fd and we verify the return result.
            unsafe { ioctl_with_val(self, GZVM_CREATE_VCPU, c_ulong::try_from(id).unwrap()) };

        if fd < 0 {
            return errno_result();
        }

        // SAFETY:
        // Wrap the vcpu now in case the following ? returns early. This is safe because we verified
        // the value of the fd and we own the fd.
        let vcpu = unsafe { SafeDescriptor::from_raw_descriptor(fd) };

        // Memory mapping --> Memory allocation
        let run_mmap = MemoryMappingBuilder::new(run_mmap_size)
            .build()
            .map_err(|_| Error::new(ENOSPC))?;

        Ok(GeniezoneVcpu {
            vm: self.vm.try_clone()?,
            vcpu,
            id,
            run_mmap: Arc::new(run_mmap),
        })
    }

    /// Creates an in kernel interrupt controller.
    ///
    /// See the documentation on the GZVM_CREATE_IRQCHIP ioctl.
    pub fn create_irq_chip(&self) -> Result<()> {
        // SAFETY:
        // Safe because we know that our file is a VM fd and we verify the return result.
        let ret = unsafe { ioctl(self, GZVM_CREATE_IRQCHIP) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    /// Sets the level on the given irq to 1 if `active` is true, and 0 otherwise.
    pub fn set_irq_line(&self, irq: u32, active: bool) -> Result<()> {
        let mut irq_level = gzvm_irq_level::default();
        irq_level.__bindgen_anon_1.irq = irq;
        irq_level.level = active as u32;

        // SAFETY:
        // Safe because we know that our file is a VM fd, we know the kernel will only read the
        // correct amount of memory from our pointer, and we verify the return result.
        let ret = unsafe { ioctl_with_ref(self, GZVM_IRQ_LINE, &irq_level) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    /// Registers an event that will, when signalled, trigger the `gsi` irq, and `resample_evt`
    /// ( when not None ) will be triggered when the irqchip is resampled.
    pub fn register_irqfd(
        &self,
        gsi: u32,
        evt: &Event,
        resample_evt: Option<&Event>,
    ) -> Result<()> {
        let mut irqfd = gzvm_irqfd {
            fd: evt.as_raw_descriptor() as u32,
            gsi,
            ..Default::default()
        };

        if let Some(r_evt) = resample_evt {
            irqfd.flags = GZVM_IRQFD_FLAG_RESAMPLE;
            irqfd.resamplefd = r_evt.as_raw_descriptor() as u32;
        }

        // SAFETY:
        // Safe because we know that our file is a VM fd, we know the kernel will only read the
        // correct amount of memory from our pointer, and we verify the return result.
        let ret = unsafe { ioctl_with_ref(self, GZVM_IRQFD, &irqfd) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    /// Unregisters an event that was previously registered with
    /// `register_irqfd`.
    ///
    /// The `evt` and `gsi` pair must be the same as the ones passed into
    /// `register_irqfd`.
    pub fn unregister_irqfd(&self, gsi: u32, evt: &Event) -> Result<()> {
        let irqfd = gzvm_irqfd {
            fd: evt.as_raw_descriptor() as u32,
            gsi,
            flags: GZVM_IRQFD_FLAG_DEASSIGN,
            ..Default::default()
        };
        // SAFETY:
        // Safe because we know that our file is a VM fd, we know the kernel will only read the
        // correct amount of memory from our pointer, and we verify the return result.
        let ret = unsafe { ioctl_with_ref(self, GZVM_IRQFD, &irqfd) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    fn ioeventfd(
        &self,
        evt: &Event,
        addr: IoEventAddress,
        datamatch: Datamatch,
        deassign: bool,
    ) -> Result<()> {
        let (do_datamatch, datamatch_value, datamatch_len) = match datamatch {
            Datamatch::AnyLength => (false, 0, 0),
            Datamatch::U8(v) => match v {
                Some(u) => (true, u as u64, 1),
                None => (false, 0, 1),
            },
            Datamatch::U16(v) => match v {
                Some(u) => (true, u as u64, 2),
                None => (false, 0, 2),
            },
            Datamatch::U32(v) => match v {
                Some(u) => (true, u as u64, 4),
                None => (false, 0, 4),
            },
            Datamatch::U64(v) => match v {
                Some(u) => (true, u, 8),
                None => (false, 0, 8),
            },
        };
        let mut flags = 0;
        if deassign {
            flags |= 1 << gzvm_ioeventfd_flag_nr_deassign;
        }
        if do_datamatch {
            flags |= 1 << gzvm_ioeventfd_flag_nr_datamatch
        }
        if let IoEventAddress::Pio(_) = addr {
            flags |= 1 << gzvm_ioeventfd_flag_nr_pio;
        }
        let ioeventfd = gzvm_ioeventfd {
            datamatch: datamatch_value,
            len: datamatch_len,
            addr: match addr {
                IoEventAddress::Pio(p) => p,
                IoEventAddress::Mmio(m) => m,
            },
            fd: evt.as_raw_descriptor(),
            flags,
            ..Default::default()
        };
        // SAFETY:
        // Safe because we know that our file is a VM fd, we know the kernel will only read the
        // correct amount of memory from our pointer, and we verify the return result.
        let ret = unsafe { ioctl_with_ref(self, GZVM_IOEVENTFD, &ioeventfd) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    /// Checks whether a particular GZVM-specific capability is available for this VM.
    fn check_raw_capability(&self, capability: GeniezoneCap) -> bool {
        let mut cap: u64 = capability as u64;
        // SAFETY:
        // Safe because we know that our file is a GZVM fd, and if the cap is invalid GZVM assumes
        // it's an unavailable extension and returns 0.
        unsafe {
            ioctl_with_mut_ref(self, GZVM_CHECK_EXTENSION, &mut cap);
        }
        cap == 1
    }

    // Currently only used on aarch64, but works on any architecture.
    #[allow(dead_code)]
    /// Enables a GZVM-specific capability for this VM, with the given arguments.
    ///
    /// # Safety
    /// This function is marked as unsafe because `args` may be interpreted as pointers for some
    /// capabilities. The caller must ensure that any pointers passed in the `args` array are
    /// allocated as the kernel expects, and that mutable pointers are owned.
    unsafe fn ctrl_geniezone_enable_capability(
        &self,
        capability: GeniezoneCap,
        args: &[u64; 5],
    ) -> Result<gzvm_enable_cap> {
        let gzvm_cap = gzvm_enable_cap {
            cap: capability as u64,
            args: *args,
        };
        // Safe because we allocated the struct and we know the kernel will read exactly the size of
        // the struct, and because we assume the caller has allocated the args appropriately.
        let ret = ioctl_with_ref(self, GZVM_ENABLE_CAP, &gzvm_cap);
        if ret == 0 {
            Ok(gzvm_cap)
        } else {
            errno_result()
        }
    }

    pub fn create_geniezone_device(&self, dev: gzvm_create_device) -> Result<()> {
        // SAFETY:
        // Safe because we allocated the struct and we know the kernel will modify exactly the size
        // of the struct and the return value is checked.
        let ret = unsafe { base::ioctl_with_ref(self, GZVM_CREATE_DEVICE, &dev) };
        if ret == 0 {
            Ok(())
        } else {
            errno_result()
        }
    }

    fn handle_inflate(&mut self, guest_address: GuestAddress, size: u64) -> Result<()> {
        match self.guest_mem.remove_range(guest_address, size) {
            Ok(_) => Ok(()),
            Err(vm_memory::Error::MemoryAccess(_, MmapError::SystemCallFailed(e))) => Err(e),
            Err(_) => Err(Error::new(EIO)),
        }
    }

    fn handle_deflate(&mut self, _guest_address: GuestAddress, _size: u64) -> Result<()> {
        // No-op, when the guest attempts to access the pages again, Linux/GZVM will provide them.
        Ok(())
    }
}

impl Vm for GeniezoneVm {
    fn try_clone(&self) -> Result<Self> {
        Ok(GeniezoneVm {
            geniezone: self.geniezone.try_clone()?,
            vm: self.vm.try_clone()?,
            guest_mem: self.guest_mem.clone(),
            mem_regions: self.mem_regions.clone(),
            mem_slot_gaps: self.mem_slot_gaps.clone(),
        })
    }

    fn try_clone_descriptor(&self) -> Result<SafeDescriptor> {
        error!("try_clone_descriptor hasn't been tested on geniezone, returning -ENOTSUP");
        Err(Error::new(ENOTSUP))
    }

    fn hypervisor_kind(&self) -> HypervisorKind {
        HypervisorKind::Geniezone
    }

    fn check_capability(&self, c: VmCap) -> bool {
        if let Some(val) = self.check_capability_arch(c) {
            return val;
        }
        match c {
            VmCap::DirtyLog => true,
            VmCap::PvClock => false,
            VmCap::Protected => self.check_raw_capability(GeniezoneCap::ArmProtectedVm),
            VmCap::EarlyInitCpuid => false,
            VmCap::ReadOnlyMemoryRegion => false,
            VmCap::MemNoncoherentDma => false,
            VmCap::Sve => false,
        }
    }

    fn get_guest_phys_addr_bits(&self) -> u8 {
        self.geniezone.get_guest_phys_addr_bits()
    }

    fn get_memory(&self) -> &GuestMemory {
        &self.guest_mem
    }

    fn add_memory_region(
        &mut self,
        guest_addr: GuestAddress,
        mem: Box<dyn MappedRegion>,
        read_only: bool,
        log_dirty_pages: bool,
        _cache: MemCacheType,
    ) -> Result<MemSlot> {
        let pgsz = pagesize() as u64;
        // GZVM require to set the user memory region with page size aligned size. Safe to extend
        // the mem.size() to be page size aligned because the mmap will round up the size to be
        // page size aligned if it is not.
        let size = (mem.size() as u64 + pgsz - 1) / pgsz * pgsz;
        let end_addr = guest_addr
            .checked_add(size)
            .ok_or_else(|| Error::new(EOVERFLOW))?;
        if self.guest_mem.range_overlap(guest_addr, end_addr) {
            return Err(Error::new(ENOSPC));
        }
        let mut regions = self.mem_regions.lock();
        let mut gaps = self.mem_slot_gaps.lock();
        let slot = match gaps.pop() {
            Some(gap) => gap.0,
            None => (regions.len() + self.guest_mem.num_regions() as usize) as MemSlot,
        };
        let flags = 0;

        // SAFETY:
        // Safe because we check that the given guest address is valid and has no overlaps. We also
        // know that the pointer and size are correct because the MemoryMapping interface ensures
        // this. We take ownership of the memory mapping so that it won't be unmapped until the slot
        // is removed.
        let res = unsafe {
            set_user_memory_region(
                &self.vm,
                slot,
                read_only,
                log_dirty_pages,
                guest_addr.offset(),
                size,
                mem.as_ptr(),
                flags,
            )
        };

        if let Err(e) = res {
            gaps.push(Reverse(slot));
            return Err(e);
        }
        regions.insert(slot, mem);
        Ok(slot)
    }

    fn msync_memory_region(&mut self, slot: MemSlot, offset: usize, size: usize) -> Result<()> {
        let mut regions = self.mem_regions.lock();
        let mem = regions.get_mut(&slot).ok_or_else(|| Error::new(ENOENT))?;

        mem.msync(offset, size).map_err(|err| match err {
            MmapError::InvalidAddress => Error::new(EFAULT),
            MmapError::NotPageAligned => Error::new(EINVAL),
            MmapError::SystemCallFailed(e) => e,
            _ => Error::new(EIO),
        })
    }

    fn madvise_pageout_memory_region(
        &mut self,
        _slot: MemSlot,
        _offset: usize,
        _size: usize,
    ) -> Result<()> {
        Err(Error::new(ENOTSUP))
    }

    fn madvise_remove_memory_region(
        &mut self,
        _slot: MemSlot,
        _offset: usize,
        _size: usize,
    ) -> Result<()> {
        Err(Error::new(ENOTSUP))
    }

    fn remove_memory_region(&mut self, slot: MemSlot) -> Result<Box<dyn MappedRegion>> {
        let mut regions = self.mem_regions.lock();
        if !regions.contains_key(&slot) {
            return Err(Error::new(ENOENT));
        }
        // SAFETY:
        // Safe because the slot is checked against the list of memory slots.
        unsafe {
            set_user_memory_region(&self.vm, slot, false, false, 0, 0, std::ptr::null_mut(), 0)?;
        }
        self.mem_slot_gaps.lock().push(Reverse(slot));
        // This remove will always succeed because of the contains_key check above.
        Ok(regions.remove(&slot).unwrap())
    }

    fn create_device(&self, _kind: DeviceKind) -> Result<SafeDescriptor> {
        // This function should not be invoked because the vgic device is created in irqchip.
        errno_result()
    }

    fn get_dirty_log(&self, _slot: MemSlot, _dirty_log: &mut [u8]) -> Result<()> {
        Err(Error::new(ENOTSUP))
    }

    fn register_ioevent(
        &mut self,
        evt: &Event,
        addr: IoEventAddress,
        datamatch: Datamatch,
    ) -> Result<()> {
        self.ioeventfd(evt, addr, datamatch, false)
    }

    fn unregister_ioevent(
        &mut self,
        evt: &Event,
        addr: IoEventAddress,
        datamatch: Datamatch,
    ) -> Result<()> {
        self.ioeventfd(evt, addr, datamatch, true)
    }

    fn handle_io_events(&self, _addr: IoEventAddress, _data: &[u8]) -> Result<()> {
        // GZVM delivers IO events in-kernel with ioeventfds, so this is a no-op
        Ok(())
    }

    fn get_pvclock(&self) -> Result<ClockState> {
        self.get_pvclock_arch()
    }

    fn set_pvclock(&self, state: &ClockState) -> Result<()> {
        self.set_pvclock_arch(state)
    }

    fn add_fd_mapping(
        &mut self,
        slot: u32,
        offset: usize,
        size: usize,
        fd: &dyn AsRawDescriptor,
        fd_offset: u64,
        prot: Protection,
    ) -> Result<()> {
        let mut regions = self.mem_regions.lock();
        let region = regions.get_mut(&slot).ok_or_else(|| Error::new(EINVAL))?;

        match region.add_fd_mapping(offset, size, fd, fd_offset, prot) {
            Ok(()) => Ok(()),
            Err(MmapError::SystemCallFailed(e)) => Err(e),
            Err(_) => Err(Error::new(EIO)),
        }
    }

    fn remove_mapping(&mut self, slot: u32, offset: usize, size: usize) -> Result<()> {
        let mut regions = self.mem_regions.lock();
        let region = regions.get_mut(&slot).ok_or_else(|| Error::new(EINVAL))?;

        match region.remove_mapping(offset, size) {
            Ok(()) => Ok(()),
            Err(MmapError::SystemCallFailed(e)) => Err(e),
            Err(_) => Err(Error::new(EIO)),
        }
    }

    fn handle_balloon_event(&mut self, event: BalloonEvent) -> Result<()> {
        match event {
            BalloonEvent::Inflate(m) => self.handle_inflate(m.guest_address, m.size),
            BalloonEvent::Deflate(m) => self.handle_deflate(m.guest_address, m.size),
            BalloonEvent::BalloonTargetReached(_) => Ok(()),
        }
    }
}

impl AsRawDescriptor for GeniezoneVm {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        self.vm.as_raw_descriptor()
    }
}

struct GeniezoneVcpuSignalHandle {
    run_mmap: Arc<MemoryMapping>,
}

impl VcpuSignalHandleInner for GeniezoneVcpuSignalHandle {
    fn signal_immediate_exit(&self) {
        // SAFETY: we ensure `run_mmap` is a valid mapping of `kvm_run` at creation time, and the
        // `Arc` ensures the mapping still exists while we hold a reference to it.
        unsafe {
            let run = self.run_mmap.as_ptr() as *mut gzvm_vcpu_run;
            (*run).immediate_exit = 1;
        }
    }
}

/// A wrapper around using a Geniezone Vcpu.
pub struct GeniezoneVcpu {
    vm: SafeDescriptor,
    vcpu: SafeDescriptor,
    id: usize,
    run_mmap: Arc<MemoryMapping>,
}

/// The MMIO exit in a vCPU's run structure.
type MmioExit = gzvm_vcpu_run__bindgen_ty_1__bindgen_ty_1;

/// Whether an interrupted GZVM_RUN that found `before` in the run structure left a new MMIO exit
/// there, rather than the one we have already handled.
///
/// A read that repeats the previous read, down to what the buffer holds, is taken for the old one
/// and gets the previous answer. A write that a kernel ioeventfd has already taken is handled again,
/// which for a doorbell is one kick too many. Both are harmless; losing a write is not.
fn is_new_mmio(before: Option<MmioExit>, after: Option<MmioExit>) -> bool {
    let key = |m: MmioExit| (m.phys_addr, m.data, m.size, m.reg_nr, m.is_write);
    match (before, after) {
        (_, None) => false,
        (None, Some(after)) => (1..=after.data.len() as u64).contains(&after.size),
        (Some(before), Some(after)) => {
            (1..=after.data.len() as u64).contains(&after.size) && key(before) != key(after)
        }
    }
}

impl GeniezoneVcpu {
    /// The MMIO exit in the run structure, if that is what it holds.
    #[allow(clippy::cast_ptr_alignment)]
    fn last_mmio(&self) -> Option<MmioExit> {
        let run = self.run_mmap.as_ptr() as *const gzvm_vcpu_run;
        // SAFETY:
        // Safe because we mapped enough memory to hold the gzvm_vcpu_run struct, page aligned, and
        // `exit_reason` says which union field is valid. Only this thread and its GZVM_RUN write
        // these fields.
        unsafe {
            ((*run).exit_reason == GZVM_EXIT_MMIO).then(|| (*run).__bindgen_anon_1.mmio)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mmio(phys_addr: u64, value: u8, is_write: u8) -> Option<MmioExit> {
        Some(MmioExit {
            phys_addr,
            data: [value, 0, 0, 0, 0, 0, 0, 0],
            size: 1,
            reg_nr: 3,
            is_write,
        })
    }

    #[test]
    fn interrupted_run_finds_new_mmio() {
        // Nothing new: the run was refused, or interrupted by something else.
        assert!(!is_new_mmio(None, None));
        assert!(!is_new_mmio(mmio(0x3ff, 1, 1), mmio(0x3ff, 1, 1)));
        assert!(!is_new_mmio(mmio(0x3ff, 1, 1), None));
        // The first access, another address, another value, a read after a write.
        assert!(is_new_mmio(None, mmio(0x3ff, 1, 1)));
        assert!(is_new_mmio(mmio(0x3ff, 1, 1), mmio(0x3f8, 1, 1)));
        assert!(is_new_mmio(mmio(0x3ff, 1, 1), mmio(0x3ff, 2, 1)));
        assert!(is_new_mmio(mmio(0x3ff, 1, 1), mmio(0x3ff, 1, 0)));
        // The same write again, after handle_mmio has inverted the handled one.
        assert!(is_new_mmio(mmio(0x3ff, !1, 1), mmio(0x3ff, 1, 1)));
        // A size that does not fit the buffer is not an access.
        let mut bad = mmio(0x3ff, 1, 1).unwrap();
        bad.size = 9;
        assert!(!is_new_mmio(None, Some(bad)));
    }
}

impl Vcpu for GeniezoneVcpu {
    fn try_clone(&self) -> Result<Self> {
        let vm = self.vm.try_clone()?;
        let vcpu = self.vcpu.try_clone()?;

        Ok(GeniezoneVcpu {
            vm,
            vcpu,
            id: self.id,
            run_mmap: self.run_mmap.clone(),
        })
    }

    fn as_vcpu(&self) -> &dyn Vcpu {
        self
    }

    fn id(&self) -> usize {
        self.id
    }

    #[allow(clippy::cast_ptr_alignment)]
    fn set_immediate_exit(&self, exit: bool) {
        // TODO(b/315998194): Add safety comment
        #[allow(clippy::undocumented_unsafe_blocks)]
        let run = unsafe { &mut *(self.run_mmap.as_ptr() as *mut gzvm_vcpu_run) };
        run.immediate_exit = exit as u8;
    }

    fn signal_handle(&self) -> VcpuSignalHandle {
        VcpuSignalHandle {
            inner: Box::new(GeniezoneVcpuSignalHandle {
                run_mmap: self.run_mmap.clone(),
            }),
        }
    }

    fn on_suspend(&self) -> Result<()> {
        Ok(())
    }

    unsafe fn enable_raw_capability(&self, _cap: u32, _args: &[u64; 4]) -> Result<()> {
        Err(Error::new(libc::ENXIO))
    }

    #[allow(clippy::cast_ptr_alignment)]
    // The pointer is page aligned so casting to a different type is well defined, hence the clippy
    // allow attribute.
    fn run(&mut self) -> Result<VcpuExit> {
        let before = self.last_mmio();
        // SAFETY:
        // Safe because we know that our file is a VCPU fd and we verify the return result.
        let ret = unsafe { ioctl_with_val(self, GZVM_RUN, self.run_mmap.as_ptr() as u64) };
        if ret != 0 {
            let err = Error::last();
            // GZVM copies the exit to us before it looks for a pending signal, so EINTR can come
            // with an MMIO exit that nobody has handled. Entering the guest again would lose a
            // write and answer a read with what the buffer held before.
            if err.errno() == libc::EINTR && is_new_mmio(before, self.last_mmio()) {
                return Ok(VcpuExit::Mmio);
            }
            return Err(err);
        }

        // SAFETY:
        // Safe because we know we mapped enough memory to hold the gzvm_vcpu_run struct because the
        // kernel told us how large it was.
        let run = unsafe { &mut *(self.run_mmap.as_ptr() as *mut gzvm_vcpu_run) };

        match run.exit_reason {
            GZVM_EXIT_MMIO => Ok(VcpuExit::Mmio),
            GZVM_EXIT_IRQ => Ok(VcpuExit::IrqWindowOpen),
            GZVM_EXIT_HVC => Ok(VcpuExit::Hypercall),
            GZVM_EXIT_EXCEPTION => {
                // SAFETY:
                // Safe because the exit_reason (which comes from the kernel) told us which
                // union field to use.
                let exception = unsafe { run.__bindgen_anon_1.exception };
                error!(
                    "vcpu {}: gzvm exception {:#x}, error code {:#x}",
                    self.id, exception.exception, exception.error_code
                );
                Err(Error::new(EINVAL))
            }
            GZVM_EXIT_DEBUG => Ok(VcpuExit::Debug),
            GZVM_EXIT_FAIL_ENTRY => {
                // SAFETY:
                // Safe because the exit_reason (which comes from the kernel) told us which
                // union field to use.
                let hardware_entry_failure_reason = unsafe {
                    run.__bindgen_anon_1
                        .fail_entry
                        .hardware_entry_failure_reason
                };
                Ok(VcpuExit::FailEntry {
                    hardware_entry_failure_reason,
                })
            }
            GZVM_EXIT_SYSTEM_EVENT => {
                // SAFETY:
                // Safe because the exit_reason (which comes from the kernel) told us which
                // union field to use.
                let event_type = unsafe { run.__bindgen_anon_1.system_event.type_ };
                match event_type {
                    GZVM_SYSTEM_EVENT_SHUTDOWN => Ok(VcpuExit::SystemEventShutdown),
                    GZVM_SYSTEM_EVENT_RESET => Ok(VcpuExit::SystemEventReset),
                    GZVM_SYSTEM_EVENT_CRASH => Ok(VcpuExit::SystemEventCrash),
                    _ => {
                        error!("Unknown GZVM system event {}", event_type);
                        Err(Error::new(EINVAL))
                    }
                }
            }
            GZVM_EXIT_INTERNAL_ERROR => {
                // SAFETY:
                // Safe because the exit_reason (which comes from the kernel) told us which
                // union field to use.
                let internal = unsafe { run.__bindgen_anon_1.internal };
                let ndata = (internal.ndata as usize).min(internal.data.len());
                // One known cause: GenieZone does not forward accesses to unmapped addresses
                // above the start of RAM, it ends the vCPU like this instead.
                error!(
                    "vcpu {}: gzvm internal error, suberror {:#x}, data {:x?}",
                    self.id,
                    internal.suberror,
                    &internal.data[..ndata]
                );
                Ok(VcpuExit::InternalError)
            }
            GZVM_EXIT_SHUTDOWN => Ok(VcpuExit::Shutdown(Ok(()))),
            GZVM_EXIT_UNKNOWN => {
                error!("unknown gzvm exit reason (GZVM_EXIT_UNKNOWN)");
                Err(Error::new(EINVAL))
            }
            r => {
                error!("unknown gzvm exit reason: {}", r);
                Err(Error::new(EINVAL))
            }
        }
    }

    fn handle_mmio(&self, handle_fn: &mut dyn FnMut(IoParams) -> Result<()>) -> Result<()> {
        // SAFETY:
        // Safe because we know we mapped enough memory to hold the gzvm_vcpu_run struct because the
        // kernel told us how large it was. The pointer is page aligned so casting to a different
        // type is well defined, hence the clippy allow attribute.
        let run = unsafe { &mut *(self.run_mmap.as_ptr() as *mut gzvm_vcpu_run) };

        // Verify that the handler is called in the right context.
        assert!(run.exit_reason == GZVM_EXIT_MMIO);
        // SAFETY:
        // Safe because the exit_reason (which comes from the kernel) told us which
        // union field to use.
        let mmio = unsafe { &mut run.__bindgen_anon_1.mmio };
        let address = mmio.phys_addr;
        let data = &mut mmio.data[..mmio.size as usize];

        if mmio.is_write != 0 {
            let result = handle_fn(IoParams {
                address,
                operation: IoOperation::Write(data),
            });
            // Nobody reads the data of a write that has been handled. Change it, so that `run` can
            // tell the guest writing the same value again from this exit, still in the buffer.
            data.iter_mut().for_each(|byte| *byte = !*byte);
            result
        } else {
            handle_fn(IoParams {
                address,
                operation: IoOperation::Read(data),
            })
        }
    }

    fn handle_io(&self, _handle_fn: &mut dyn FnMut(IoParams)) -> Result<()> {
        Err(Error::new(EINVAL))
    }
}

impl AsRawDescriptor for GeniezoneVcpu {
    fn as_raw_descriptor(&self) -> RawDescriptor {
        self.vcpu.as_raw_descriptor()
    }
}
