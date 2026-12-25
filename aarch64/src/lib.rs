// Copyright 2018 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! ARM 64-bit architecture support.

#![cfg(any(target_arch = "arm", target_arch = "aarch64"))]

use std::collections::BTreeMap;
use std::fs::File;
use std::io;
use std::path::PathBuf;
use std::sync::atomic::AtomicU32;
use std::sync::mpsc;
use std::sync::Arc;

use arch::get_serial_cmdline;
use arch::CpuSet;
use arch::DtbOverlay;
use arch::FdtPosition;
use arch::GetSerialCmdlineError;
use arch::MemoryRegionConfig;
use arch::RunnableLinuxVm;
use arch::SimplefbParams;
use arch::SveConfig;
use arch::VcpuAffinity;
use arch::VmComponents;
use arch::VmImage;
use base::AsRawDescriptor;
use base::MemoryMappingBuilder;
use base::SendTube;
use base::Tube;
use devices::serial_device::SerialHardware;
use devices::serial_device::SerialParameters;
use devices::vmwdt::VMWDT_DEFAULT_CLOCK_HZ;
use devices::vmwdt::VMWDT_DEFAULT_TIMEOUT_SEC;
use devices::Bus;
use devices::BusDevice;
use devices::BusDeviceObj;
use devices::BusError;
use devices::BusType;
use devices::IrqChip;
use devices::IrqChipAArch64;
use devices::IrqEventSource;
use devices::PciAddress;
use devices::PciConfigMmio;
use devices::PciDevice;
use devices::PciRootCommand;
use devices::Pflash;
use devices::SbsaUart;
use devices::Serial;
#[cfg(any(target_os = "android", target_os = "linux"))]
use devices::VirtCpufreq;
#[cfg(any(target_os = "android", target_os = "linux"))]
use devices::VirtCpufreqV2;
#[cfg(feature = "gdb")]
use gdbstub::arch::Arch;
#[cfg(feature = "gdb")]
use gdbstub_arch::aarch64::reg::id::AArch64RegId;
#[cfg(feature = "gdb")]
use gdbstub_arch::aarch64::AArch64 as GdbArch;
#[cfg(feature = "gdb")]
use hypervisor::AArch64SysRegId;
use hypervisor::CpuConfigAArch64;
use hypervisor::DeviceKind;
use hypervisor::Hypervisor;
use hypervisor::HypervisorCap;
use hypervisor::HypervisorKind;
use hypervisor::IoEventAddress;
use hypervisor::MemCacheType;
use hypervisor::ProtectionType;
use hypervisor::VcpuAArch64;
use hypervisor::VcpuFeature;
use hypervisor::VcpuInitAArch64;
use hypervisor::VcpuRegAArch64;
use hypervisor::Vm;
use hypervisor::VmAArch64;
use hypervisor::VmCap;
#[cfg(windows)]
use jail::FakeMinijailStub as Minijail;
use kernel_loader::LoadedKernel;
#[cfg(any(target_os = "android", target_os = "linux"))]
use minijail::Minijail;
use remain::sorted;
use resources::address_allocator::AddressAllocator;
use resources::AddressRange;
use resources::MmioType;
use resources::SystemAllocator;
use resources::SystemAllocatorConfig;
use sync::Condvar;
use sync::Mutex;
use thiserror::Error;
use vm_control::BatControl;
use vm_control::BatteryType;
use vm_memory::GuestAddress;
use vm_memory::GuestMemory;
use vm_memory::GuestMemoryError;
use vm_memory::MemoryRegionOptions;
use vm_memory::MemoryRegionPurpose;

mod fdt;

const AARCH64_FDT_MAX_SIZE: u64 = 0x200000;
const AARCH64_FDT_ALIGN: u64 = 0x200000;
const AARCH64_INITRD_ALIGN: u64 = 0x1000000;

// Maximum Linux arm64 kernel command line size (arch/arm64/include/uapi/asm/setup.h).
const AARCH64_CMDLINE_MAX_SIZE: usize = 2048;

// These constants indicate the address space used by the ARM vGIC.
const AARCH64_GIC_DIST_SIZE: u64 = 0x10000;
const AARCH64_GIC_CPUI_SIZE: u64 = 0x20000;

// This indicates the start of DRAM inside the physical address space.
pub const AARCH64_PHYS_MEM_START: u64 = 0x80000000;
const AARCH64_PLATFORM_MMIO_SIZE: u64 = 0x800000;
const AARCH64_PFLASH_MAX_SIZE: u64 = AARCH64_PLATFORM_MMIO_SIZE;

/// The lent region a pseudo-unprotected VM boots in: the shim, then the device tree.
///
/// One folio, which is the smallest a lent region can usefully be -- the reserve pool serves 2 MiB
/// folios and the tree has to live in lent memory, because the resource manager finds the guest's
/// image through the parcel that contains it. Everything in it is overhead: a byte here is a byte
/// the guest does not get as RAM.
///
/// Nothing in it is big -- the shim is ~13 KiB of code plus a 16 KiB stack, and the tree crosvm
/// generates for these VMs is about 6 KiB -- so 4 MiB is almost all waste. It is not 2 MiB
/// because of the resource manager: with the tree at 64 KiB in and declared 1 MiB long, a 2 MiB
/// boot region works on android14-6.1 and the RM on 6.12 refuses VM_INIT outright
/// (`RM rejected message 5600000b. Error: 10` = MEM_INVALID). That generation wants the tree
/// where an ordinary VM puts it, at AARCH64_FDT_ALIGN and AARCH64_FDT_MAX_SIZE long, and a region
/// holding both that and a shim at offset zero cannot be smaller than the two of them.
///
/// Everything above this is the window -- the guest's real RAM -- which is why this comes out of
/// `--mem` rather than being added to it: the pools and the MMIO windows are placed relative to
/// the top of the block `--mem` describes, so a VM in this mode has exactly the layout it would
/// have had, with its RAM starting a few megabytes higher.
const AARCH64_SHIM_BOOT_REGION_SIZE: u64 = AARCH64_FDT_ALIGN + AARCH64_FDT_MAX_SIZE;

/// Where the device tree goes inside the boot region, and how much room it has there. Both are
/// what an ordinary VM uses, for the resource manager's sake; see the note above.
const AARCH64_SHIM_FDT_OFFSET: u64 = AARCH64_FDT_ALIGN;
const AARCH64_SHIM_FDT_MAX_SIZE: u64 = AARCH64_FDT_MAX_SIZE;

/// The page the host and the shim talk through. One folio, immediately above the boot region.
const AARCH64_SHIM_HANDOFF_SIZE: u64 = 0x200000;

/// The least guest RAM the Gunyah resource manager will start a VM with.
///
/// Checked because `--mem` is not the guest's RAM: the swiotlb, the framebuffer and every pool
/// tagged `consume_system_mem` come out of it first, and each of those is configured somewhere
/// else -- so it is entirely possible to ask for a VM whose parts add up to more than it has.
/// Without this the subtraction is what notices, either by panicking on the overflow check or, if
/// that is off, by wrapping into a region tens of exabytes long.
const AARCH64_MIN_GUEST_RAM: u64 = 4 << 20;

const AARCH64_PROTECTED_VM_FW_MAX_SIZE: u64 = 0x400000;
const AARCH64_PROTECTED_VM_FW_START: u64 =
    AARCH64_PHYS_MEM_START - AARCH64_PROTECTED_VM_FW_MAX_SIZE;

const AARCH64_PVTIME_IPA_MAX_SIZE: u64 = 0x10000;
const AARCH64_PVTIME_IPA_START: u64 = 0x1ff0000;
const AARCH64_PVTIME_SIZE: u64 = 64;

// These constants indicate the placement of the GIC registers in the physical
// address space.
const AARCH64_GIC_DIST_BASE: u64 = 0x40000000 - AARCH64_GIC_DIST_SIZE;
const AARCH64_GIC_CPUI_BASE: u64 = AARCH64_GIC_DIST_BASE - AARCH64_GIC_CPUI_SIZE;
const AARCH64_GIC_REDIST_SIZE: u64 = 0x20000;

// PSR (Processor State Register) bits
const PSR_MODE_EL1H: u64 = 0x00000005;
const PSR_F_BIT: u64 = 0x00000040;
const PSR_I_BIT: u64 = 0x00000080;
const PSR_A_BIT: u64 = 0x00000100;
const PSR_D_BIT: u64 = 0x00000200;

// This was the speed kvmtool used, not sure if it matters.
const AARCH64_SERIAL_SPEED: u32 = 1843200;
// The serial device gets the first interrupt line
// Which gets mapped to the first SPI interrupt (physical 32).
const AARCH64_SERIAL_1_3_IRQ: u32 = 0;
const AARCH64_SERIAL_2_4_IRQ: u32 = 2;

// Place the RTC device at page 2
const AARCH64_RTC_ADDR: u64 = 0x2000;
// The RTC device gets one 4k page
const AARCH64_RTC_SIZE: u64 = 0x1000;
// The RTC device gets the second interrupt line
const AARCH64_RTC_IRQ: u32 = 1;

// The Goldfish battery device gets the 3rd interrupt line
const AARCH64_BAT_IRQ: u32 = 3;
// and the page after the MBI frame, outside the PCI window. It came from the PCI window's own
// allocator, after the BARs, and the FDT gives the guest that whole window: a guest that assigns
// the BARs itself (macOS's IOPCIConfigurator) put a BAR over the battery as soon as its layout
// ran past the last BAR crosvm had placed (one xHCI controller more), and that device never
// answered. Its address no longer moves with the PCI devices a VM has either.
const AARCH64_BAT_MMIO_ADDR: u64 = 0x8000;

// Place the virtual watchdog device at page 3
const AARCH64_VMWDT_ADDR: u64 = 0x3000;
// The virtual watchdog device gets one 4k page
const AARCH64_VMWDT_SIZE: u64 = 0x1000;

// Place the PL061 GPIO controller (power/sleep button) at page 4
const AARCH64_GPIO_ADDR: u64 = 0x4000;
// ARM SBSA UART: a standalone PL011-subset device, independent of the four fixed
// 16550 COM ports. It occupies a free 4k page in the low MMIO map; its SPI is drawn
// from the dynamic pool (allocate_irq) at wire-up time. Windows-on-ARM binds it via
// ACPI SPCR (SBSA subtype) + SerPL011.sys.
// NB: page 0x5000 is reserved by the ACPI FADT for the DroidVM PmReset controller
// (SleepControlReg 0x5000 / ResetReg 0x5008, see edk2 ArmFadtGenerator); the UART
// must not squat on it, so it lives at page 0x6000.
const AARCH64_SBSA_UART_BASE: u64 = 0x6000;
const AARCH64_SBSA_UART_SIZE: u64 = 0x1000;

// virtio-mmio devices (--virtio-mmio-block): one 4 KiB page each from a free spot of the low
// MMIO area, below the GIC and inside what Gunyah traps to the VMM. 32 pages, to 0x0a02_0000
// (nothing else lives there; pflash ends at 0x0480_0000): an iPadOS guest's disks, input
// devices, net, GPU, sound and media devices took all 16 before any virtio-console port.
const AARCH64_VIRTIO_MMIO_BASE: u64 = 0x0a00_0000;
const AARCH64_VIRTIO_MMIO_STRIDE: u64 = 0x1000;
const AARCH64_VIRTIO_MMIO_MAX: usize = 32;
// DroidVM PmReset: ACPI reduced-hardware power controller backing the FADT's
// SLEEP_CONTROL_REG (0x5000) / SLEEP_STATUS_REG (0x5004) / RESET_REG (0x5008).
// Windows-on-ARM has no PSCI, so power-off/reboot come through these registers.
// One 4k page keeps the whole FADT-declared block inside a single mapping.
const AARCH64_PMRESET_ADDR: u64 = 0x5000;
const AARCH64_PMRESET_SIZE: u64 = 0x1000;
// GICv3 message-based interrupts (--mbi-spis): the doorbell frame (devices::MbiFrame, a GICv2m MSI
// frame) that mbi-alias and the MADT's GIC MSI Frame point at; an MSI's address is its
// MSI_SETSPI_NS. The MBI SPIs follow the ones the board wires (AARCH64_GIC_NR_SPIS).
const AARCH64_MBI_FRAME_ADDR: u64 = 0x7000;
pub(crate) const AARCH64_MBI_FRAME_SIZE: u64 = 0x1000;
// TCG PC Client TPM 2.0 CRB MMIO region (4 KiB page; Control Area at +0x40, data buffer +0x80..).
// Placed at 0x9000 so 0x8000 stays reserved for Goldfish Battery (wip/virtio-mmio / #25);
// edk2-gunyah#13 reads the doorbell base dynamically from FDT `tcg,tpm-crb` `reg`.
pub(crate) const AARCH64_TPM_CRB_ADDR: u64 = 0x9000;
pub(crate) const AARCH64_TPM_CRB_SIZE: u64 = 0x1000;

// Ensure `ShimHandoff` at offset 0 of the shared handoff region can never overlap the Start Method 8
// TPM 2.0 CRB page placed at `TPM_CRB_SHARED_OFFSET`.
const _: () = assert!(
    std::mem::size_of::<hypervisor::gunyah_shim_abi::ShimHandoff>() <= devices::tpm_crb::TPM_CRB_SHARED_OFFSET as usize
);
// The GPIO controller gets one 4k page
const AARCH64_GPIO_SIZE: u64 = 0x1000;
// The GPIO controller uses a fixed high SPI (like the vmwdt) so it does not
// collide with the dynamically allocated virtio interrupts. It must stay at the
// very top of the SPI range (NR_SPIS-2): a VNC + gfxstream VM with the app's
// evdev bridge already spins up ~11 virtio-pci devices (gpu + block + net + the
// gpu display-window inputs + the daemon --input devices), and the PCI IRQ
// allocator hands those out from AARCH64_IRQ_BASE upward. At the old value 14 the
// 11th device's IRQ collided here, and GH_VM_ADD_FUNCTION(GH_FN_IRQFD) failed
// with EEXIST ("failed to register irq fd: File exists"). The PCI pool below
// reserves the top two SPIs for GPIO/VMWDT.
const AARCH64_GPIO_IRQ: u32 = 30;

// Default PCI MMIO configuration region base address.
const AARCH64_PCI_CAM_BASE_DEFAULT: u64 = 0x10000;
// Default PCIe ECAM MMIO configuration region size.
// bus-range is [0, 0], so one bus consumes 1 MiB in ECAM space.
const AARCH64_PCI_CAM_SIZE_DEFAULT: u64 = 0x100000;
// Default PCI mem base address.
const AARCH64_PCI_MEM_BASE_DEFAULT: u64 = 0x2000000;
// Default PCI mem size.
const AARCH64_PCI_MEM_SIZE_DEFAULT: u64 = 0x2000000;
// Keep pflash below the legacy Gunyah VMMIO limit and outside the default PCI aperture.
const AARCH64_PFLASH_BASE: u64 = AARCH64_PCI_MEM_BASE_DEFAULT + AARCH64_PCI_MEM_SIZE_DEFAULT;
/// The PCI memory window on GenieZone, unless `--pci mem=` names another.
///
/// GenieZone forwards guest accesses to unbacked addresses only below the start of RAM; above it
/// they end the vCPU with an internal error. So there is no window above 4 GiB, and 64-bit BARs
/// share this one. It starts above the fixed framebuffer (AARCH64_SIMPLEFB_FIXED_ADDR, with room
/// for 8K) and ends below the protected VM firmware (AARCH64_PROTECTED_VM_FW_START).
pub const AARCH64_GENIEZONE_PCI_MEM_BASE: u64 = 0x5a000000;
pub const AARCH64_GENIEZONE_PCI_MEM_SIZE: u64 = 0x25000000;
// Virtio devices start at SPI interrupt number 4
const AARCH64_IRQ_BASE: u32 = 4;

// Virtual CPU Frequency Device.
const AARCH64_VIRTFREQ_BASE: u64 = 0x1040000;
const AARCH64_VIRTFREQ_SIZE: u64 = 0x8;
const AARCH64_VIRTFREQ_MAXSIZE: u64 = 0x10000;
const AARCH64_VIRTFREQ_V2_SIZE: u64 = 0x1000;

// PMU PPI interrupt, same as qemu
const AARCH64_PMU_IRQ: u32 = 7;

// VCPU stall detector interrupt. Fixed high SPI (NR_SPIS-1); see AARCH64_GPIO_IRQ.
const AARCH64_VMWDT_IRQ: u32 = 31;

const AARCH64_SIMPLEFB_FIXED_ADDR: u64 = 0x50000000;

/// Exclusive top of the Gunyah 64-bit PCI MMIO window, a deterministic function of the
/// end of guest RAM (`plat_mmio_base`). This is the single source of truth for the
/// window top: `get_system_allocator_config` sizes the window with it, and the GPU pool
/// region is placed immediately ABOVE it (a reserved-memory node INSIDE the window makes
/// the guest's pci-host-generic bridge fail its window claim and kills virtio-blk).
/// `gunyah/aarch64.rs` derives `size-max` from the same formula (kept in sync there).
fn gunyah_high_mmio_window_top(plat_mmio_base: u64) -> u64 {
    let base = plat_mmio_base + AARCH64_PLATFORM_MMIO_SIZE;
    const BAR_TARGET: u64 = 4u64 << 30; // 4 GiB host-visible BAR headroom
    base.next_multiple_of(BAR_TARGET) + BAR_TARGET + (1u64 << 29)
}

/// Compute the page-aligned framebuffer data size for simplefb.
fn simplefb_data_size(sfb: &arch::SimplefbParams) -> u64 {
    // The PADDED stride, not `width * bpp`: this number decides how much memory the region holds,
    // and a region sized for a packed layout would leave the last rows of a padded one outside it.
    let stride = arch::simplefb_stride(sfb.width, &sfb.format);
    let size = (stride as u64) * (sfb.height as u64);
    (size + 0x1f_ffff) & !0x1f_ffff
}

pub fn get_simplefb_addr(
    sfb: &arch::SimplefbParams,
    memory_size: u64,
    swiotlb: Option<u64>,
    hypervisor: &(impl Hypervisor + ?Sized),
) -> u64 {
    if !hypervisor.check_capability(HypervisorCap::StaticSwiotlbAllocationRequired) {
        return AARCH64_SIMPLEFB_FIXED_ADDR;
    }
    let swiotlb_size = swiotlb.unwrap_or(0);
    let fb_size = simplefb_data_size(sfb);
    let addr = AARCH64_PHYS_MEM_START + memory_size - swiotlb_size - fb_size;
    addr & !(0x200000 - 1)
}

/// Total allocated size for the simplefb memory region, including any
/// alignment gap between the end of framebuffer data and swiotlb.
pub fn get_simplefb_size(
    sfb: &arch::SimplefbParams,
    memory_size: u64,
    swiotlb: Option<u64>,
    hypervisor: &(impl Hypervisor + ?Sized),
) -> u64 {
    if !hypervisor.check_capability(HypervisorCap::StaticSwiotlbAllocationRequired) {
        return simplefb_data_size(sfb);
    }
    let swiotlb_size = swiotlb.unwrap_or(0);
    let swiotlb_start = AARCH64_PHYS_MEM_START + memory_size - swiotlb_size;
    let fb_addr = get_simplefb_addr(sfb, memory_size, swiotlb, hypervisor);
    swiotlb_start - fb_addr
}

enum PayloadType {
    Bios {
        entry: GuestAddress,
        image_size: u64,
    },
    Kernel(LoadedKernel),
}

impl PayloadType {
    fn entry(&self) -> GuestAddress {
        match self {
            Self::Bios {
                entry,
                image_size: _,
            } => *entry,
            Self::Kernel(k) => k.entry,
        }
    }

    fn size(&self) -> u64 {
        match self {
            Self::Bios {
                entry: _,
                image_size,
            } => *image_size,
            Self::Kernel(k) => k.size,
        }
    }

    fn address_range(&self) -> AddressRange {
        match self {
            Self::Bios { entry, image_size } => {
                AddressRange::from_start_and_size(entry.offset(), *image_size)
                    .expect("invalid BIOS address range")
            }
            Self::Kernel(k) => {
                // TODO: b/389759119: use `k.address_range` to include regions that are present in
                // memory but not in the original image file (e.g. `.bss` section).
                AddressRange::from_start_and_size(k.entry.offset(), k.size)
                    .expect("invalid kernel address range")
            }
        }
    }
}

// When static swiotlb allocation is required, returns the address it should be allocated at.
// Otherwise, returns None.
fn get_swiotlb_addr(
    memory_size: u64,
    swiotlb_size: u64,
    hypervisor: &(impl Hypervisor + ?Sized),
) -> Option<GuestAddress> {
    if hypervisor.check_capability(HypervisorCap::StaticSwiotlbAllocationRequired) {
        Some(GuestAddress(
            AARCH64_PHYS_MEM_START + memory_size - swiotlb_size,
        ))
    } else {
        None
    }
}

#[sorted]
#[derive(Error, Debug)]
pub enum Error {
    #[error("failed to allocate IRQ number")]
    AllocateIrq,
    #[error("bios could not be loaded: {0}")]
    BiosLoadFailure(arch::LoadImageError),
    #[error("failed to build arm pvtime memory: {0}")]
    BuildPvtimeError(base::MmapError),
    #[error("unable to clone an Event: {0}")]
    CloneEvent(base::Error),
    #[error("failed to clone IRQ chip: {0}")]
    CloneIrqChip(base::Error),
    #[error("the given kernel command line was invalid: {0}")]
    Cmdline(kernel_cmdline::Error),
    #[error("bad PCI CAM configuration: {0}")]
    ConfigurePciCam(String),
    #[error("bad PCI mem configuration: {0}")]
    ConfigurePciMem(String),
    #[error("failed to configure CPU Frequencies: {0}")]
    CpuFrequencies(base::Error),
    #[error("failed to configure CPU topology: {0}")]
    CpuTopology(base::Error),
    #[error("unable to create battery devices: {0}")]
    CreateBatDevices(arch::DeviceRegistrationError),
    #[error("unable to make an Event: {0}")]
    CreateEvent(base::Error),
    #[error("FDT could not be created: {0}")]
    CreateFdt(cros_fdt::Error),
    #[error("failed to create GIC: {0}")]
    CreateGICFailure(base::Error),
    #[error("failed to create a PCI root hub: {0}")]
    CreatePciRoot(arch::DeviceRegistrationError),
    #[error("failed to create PL061 GPIO device: {0}")]
    CreatePl061Device(anyhow::Error),
    #[error("failed to create platform bus: {0}")]
    CreatePlatformBus(arch::DeviceRegistrationError),
    #[error("unable to create serial devices: {0}")]
    CreateSerialDevices(arch::DeviceRegistrationError),
    #[error("failed to create socket: {0}")]
    CreateSocket(io::Error),
    #[error("failed to create tube: {0}")]
    CreateTube(base::TubeError),
    #[error("failed to create VCPU: {0}")]
    CreateVcpu(base::Error),
    #[error("unable to create vm watchdog timer device: {0}")]
    CreateVmwdtDevice(anyhow::Error),
    #[error("custom pVM firmware could not be loaded: {0}")]
    CustomPvmFwLoadFailure(arch::LoadImageError),
    #[error("vm created wrong kind of vcpu")]
    DowncastVcpu,
    #[error("failed to set up the MBI SPIs: {0}")]
    EnableMbi(base::Error),
    #[error("failed to enable singlestep execution: {0}")]
    EnableSinglestep(base::Error),
    #[error("failed to finalize IRQ chip: {0}")]
    FinalizeIrqChip(base::Error),
    #[error("failed to get HW breakpoint count: {0}")]
    GetMaxHwBreakPoint(base::Error),
    #[error("failed to get PSCI version: {0}")]
    GetPsciVersion(base::Error),
    #[error("failed to get serial cmdline: {0}")]
    GetSerialCmdline(GetSerialCmdlineError),
    #[error(
        "--mem {mem:#x} leaves {ram:#x} for the guest, below the {floor:#x} the resource manager \
         will start a VM with: {swiotlb:#x} swiotlb, {simplefb:#x} framebuffer and {pools:#x} of \
         pools all come out of it"
    )]
    GuestRamTooSmall {
        mem: u64,
        ram: u64,
        floor: u64,
        swiotlb: u64,
        simplefb: u64,
        pools: u64,
    },
    #[error("failed to initialize arm pvtime: {0}")]
    InitPvtimeError(base::Error),
    #[error("initrd could not be loaded: {0}")]
    InitrdLoadFailure(arch::LoadImageError),
    #[error("failed to initialize virtual machine {0}")]
    InitVmError(base::Error),
    #[error("kernel could not be loaded: {0}")]
    KernelLoadFailure(kernel_loader::Error),
    #[error("error loading Kernel from Elf image: {0}")]
    LoadElfKernel(kernel_loader::Error),
    #[error("failed to map arm pvtime memory: {0}")]
    MapPvtimeError(base::Error),
    #[error("pflash image is empty")]
    PflashEmpty,
    #[error("failed to query pflash image: {0}")]
    PflashIo(io::Error),
    #[error("failed to instantiate pflash device: {0}")]
    PflashSetup(anyhow::Error),
    #[error("pflash image size {0} exceeds maximum {1}")]
    PflashTooLarge(u64, u64),
    #[error("failed to prepare gpu blob arena: {0}")]
    PrepareBlobArena(base::Error),
    #[error(
        "--mem {0:#x} leaves no room for the guest's RAM: a pseudo-unprotected VM spends the \
         bottom of it on the shim, the device tree and the handoff page"
    )]
    PseudoUnprotectedTooSmall(u64),
    #[error("pVM firmware could not be loaded: {0}")]
    PvmFwLoadFailure(base::Error),
    #[error("ramoops address is different from high_mmio_base: {0} vs {1}")]
    RamoopsAddress(u64, u64),
    #[error("error reading guest memory: {0}")]
    ReadGuestMemory(vm_memory::GuestMemoryError),
    #[error("error reading CPU register: {0}")]
    ReadReg(base::Error),
    #[error("error reading CPU registers: {0}")]
    ReadRegs(base::Error),
    #[error("failed to register an ioevent: {0}")]
    RegisterIoevent(base::Error),
    #[error("failed to register irq fd: {0}")]
    RegisterIrqfd(base::Error),
    #[error("error registering the MBI doorbell frame: {0}")]
    RegisterMbiFrame(BusError),
    #[error("error registering PCI bus: {0}")]
    RegisterPci(BusError),
    #[error("error registering pflash device: {0}")]
    RegisterPflash(BusError),
    #[error("error registering virtual cpufreq device: {0}")]
    RegisterVirtCpufreq(BusError),
    #[error("error registering virtio-mmio device: {0}")]
    RegisterVirtioMmio(BusError),
    #[error("error registering virtual socket device: {0}")]
    RegisterVsock(arch::DeviceRegistrationError),
    #[error("failed to set device attr: {0}")]
    SetDeviceAttr(base::Error),
    #[error("failed to set a hardware breakpoint: {0}")]
    SetHwBreakpoint(base::Error),
    #[error("failed to set register: {0}")]
    SetReg(base::Error),
    #[error("failed to set up guest memory: {0}")]
    SetupGuestMemory(GuestMemoryError),
    #[error("the compiled-in boot shim does not start with the header magic ({0:#x})")]
    ShimBadImage(u64),
    #[error("boot shim could not be written to guest memory: {0}")]
    ShimLoadFailure(vm_memory::GuestMemoryError),
    #[error("this function isn't supported")]
    Unsupported,
    #[error("failed to initialize VCPU: {0}")]
    VcpuInit(base::Error),
    #[error("too many virtio-mmio devices: {0} (at most {AARCH64_VIRTIO_MMIO_MAX})")]
    VirtioMmioTooMany(usize),
    #[error("error writing guest memory: {0}")]
    WriteGuestMemory(GuestMemoryError),
    #[error("error writing CPU register: {0}")]
    WriteReg(base::Error),
    #[error("error writing CPU registers: {0}")]
    WriteRegs(base::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

fn load_kernel(
    guest_mem: &GuestMemory,
    kernel_start: GuestAddress,
    mut kernel_image: &mut File,
) -> Result<LoadedKernel> {
    if let Ok(elf_kernel) = kernel_loader::load_elf(
        guest_mem,
        kernel_start,
        &mut kernel_image,
        AARCH64_PHYS_MEM_START,
    ) {
        return Ok(elf_kernel);
    }

    if let Ok(lz4_kernel) =
        kernel_loader::load_arm64_kernel_lz4(guest_mem, kernel_start, &mut kernel_image)
    {
        return Ok(lz4_kernel);
    }

    kernel_loader::load_arm64_kernel(guest_mem, kernel_start, kernel_image)
        .map_err(Error::KernelLoadFailure)
}

pub struct AArch64;

fn get_block_size() -> u64 {
    let page_size = base::pagesize();
    // Each PTE entry being 8 bytes long, we can fit in one page (page_size / 8)
    // entries.
    let ptes_per_page = page_size / 8;
    let block_size = page_size * ptes_per_page;

    block_size as u64
}

/// The boot shim, built before crosvm and compiled in.
///
/// A separate file would be one more thing that can be stale on the phone while looking right in
/// the log, and the shim and crosvm share an ABI neither can check at run time: a mismatch is a VM
/// that starts, hangs, and says nothing.
const SHIM_IMAGE: &[u8] = include_bytes!("../../hypervisor/src/gunyah/shim.bin");

/// The ABI version in the header that a shim was built with.
const fn shim_image_version(image: &[u8]) -> u32 {
    let at = hypervisor::gunyah_shim_abi::SHIM_HEADER_OFFSET + 8; // behind the magic
    u32::from_le_bytes([image[at], image[at + 1], image[at + 2], image[at + 3]])
}

// shim.bin is no part of the repository, so a build easily takes an old one. The shim refuses the
// header of another version, and every pseudo-unprotected VM then hangs with a black screen. (It
// may be empty: that is a build which will never start such a VM.)
const _: () = assert!(
    SHIM_IMAGE.is_empty()
        || shim_image_version(SHIM_IMAGE) == hypervisor::gunyah_shim_abi::SHIM_ABI_VERSION,
    "hypervisor/src/gunyah/shim.bin has another ABI version than shim_abi.rs: build droidvm-shim again"
);

/// Copy the shim to the base of the boot region and fill in the two addresses only the host knows.
///
/// Everything else in the shim is position-independent; these two are not, and there is no second
/// chance to write them -- the region is lent immediately after this.
fn load_shim(
    mem: &GuestMemory,
    at: GuestAddress,
    payload: GuestAddress,
    handoff: GuestAddress,
    probe_exec: bool,
) -> std::result::Result<(), Error> {
    use hypervisor::gunyah_shim_abi as abi;

    mem.write_all_at_addr(SHIM_IMAGE, at)
        .map_err(Error::ShimLoadFailure)?;

    let mut flags = 0u32;
    if probe_exec {
        flags |= abi::SHIM_FLAG_PROBE_EXEC;
    }
    let header = abi::ShimHeader {
        magic: abi::SHIM_HEADER_MAGIC,
        version: abi::SHIM_ABI_VERSION,
        flags,
        payload: payload.offset(),
        handoff: handoff.offset(),
        dtb_max_size: AARCH64_SHIM_FDT_MAX_SIZE,
        reserved: [0; 3],
    };
    // The magic the image was built with has to be the magic we are about to overwrite: if the
    // blob compiled in is not the shim this crosvm was built against, better to say so here than
    // to hand the hypervisor an entry point and watch it go quiet.
    let built_magic = u64::from_le_bytes(
        SHIM_IMAGE[abi::SHIM_HEADER_OFFSET..abi::SHIM_HEADER_OFFSET + 8]
            .try_into()
            .unwrap(),
    );
    if built_magic != abi::SHIM_HEADER_MAGIC {
        return Err(Error::ShimBadImage(built_magic));
    }
    let header_at = at
        .checked_add(abi::SHIM_HEADER_OFFSET as u64)
        .ok_or(Error::ShimBadImage(0))?;
    // SAFETY: ShimHeader is repr(C) and made only of integers, so every byte pattern is a valid
    // one and there is no padding to leak.
    let bytes = unsafe {
        std::slice::from_raw_parts(
            &header as *const abi::ShimHeader as *const u8,
            std::mem::size_of::<abi::ShimHeader>(),
        )
    };
    mem.write_all_at_addr(bytes, header_at)
        .map_err(Error::ShimLoadFailure)?;
    base::info!(
        "GH-SHIM: {} bytes at {:#x}; payload {:#x}, handoff {:#x}, flags {:#x}",
        SHIM_IMAGE.len(),
        at.offset(),
        payload.offset(),
        handoff.offset(),
        flags,
    );
    Ok(())
}

/// Put the handoff page into the state the shim expects to find it in.
///
/// Only the magic and the version: the parcels are filled in after the VM has started, because
/// their handles do not exist until then. `ready` stays zero until they are, which is what stops a
/// shim that outruns the host from accepting a handle of zero.
fn init_handoff(mem: &GuestMemory, at: GuestAddress) -> std::result::Result<(), Error> {
    use hypervisor::gunyah_shim_abi as abi;

    let handoff = abi::ShimHandoff::default();
    // SAFETY: repr(C), integers and a byte array; no padding to leak and no invalid pattern.
    let bytes = unsafe {
        std::slice::from_raw_parts(
            &handoff as *const abi::ShimHandoff as *const u8,
            std::mem::size_of::<hypervisor::gunyah_shim_abi::ShimHandoff>(),
        )
    };
    mem.write_all_at_addr(bytes, at)
        .map_err(Error::ShimLoadFailure)
}

fn get_vcpu_mpidr_aff<Vcpu: VcpuAArch64>(vcpus: &[Vcpu], index: usize) -> Option<u64> {
    const MPIDR_AFF_MASK: u64 = 0xff_00ff_ffff;

    Some(vcpus.get(index)?.get_mpidr().ok()? & MPIDR_AFF_MASK)
}

/// One pre-allocated pool, as both the layout and the sys-RAM accounting need to see it.
struct PoolSpec {
    /// For the log line that reports the layout.
    name: &'static str,
    size: u64,
    purpose: MemoryRegionPurpose,
    /// Whether this pool's `prealloc` comes out of `--mem` rather than being added on top of it.
    ///
    /// Purely accounting, and nothing else: the pool is laid out in the same place either way, at
    /// the same size, shared and grown the same. All this decides is whether `--mem` is made
    /// smaller by the pool's pre-shared prefix first -- which is the same VM the operator would
    /// get by typing that smaller number themselves, and exactly why it is safe to set on any
    /// pool whatever it is for and whether or not it grows.
    ///
    /// Internal to crosvm on purpose: no CLI reaches it. A pool is either the kind that belongs
    /// inside a VM's memory budget or it is not, and that is a property of what the pool is for,
    /// not something an operator should have to get right per VM.
    consume_system_mem: bool,
    /// Bytes SHARE'd before boot; the rest is granted at runtime in `step` chunks.
    prealloc: u64,
    step: u64,
    max_grants: u32,
    /// Guest-physical address space to leave empty in front of the pool. Diagnostic; test only.
    gap_before: u64,
}

/// Every pool the layout can create, in the order it lays them out.
///
/// This list is the only place a pool is written down. It used to be written down twice -- an
/// env-var array for the accounting and a block per pool in the layout -- and the two could
/// disagree, which the reconciliation log at the end of the layout existed to notice after the
/// fact. A pool added to one and not the other silently came out of the space above the pools,
/// which belongs to the swiotlb and the framebuffer.
///
/// `consume_system_mem` is per pool, and the three HOST pools fix it to true. They hold a
/// renderer's own command-stream buffers -- tens of MiB, and only for whichever renderer the VM
/// happens to run -- so adding them on top of `--mem` would make what a VM costs depend on a
/// choice that has nothing to do with how much memory it was given. Splitting a fixed reserve
/// between VMs then means doing that arithmetic by hand, per VM, to answer "will two of these
/// fit". The guest pool is the opposite: it is the VM's VRAM, it is sized deliberately, and it is
/// already in anyone's budget, so it stays additive unless asked otherwise.
fn pool_specs() -> Vec<PoolSpec> {
    let mb = |name: &str| -> u64 {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse::<u64>().ok())
            .unwrap_or(0)
            << 20
    };
    let mut out = Vec::new();

    let gfx = mb("NCTX_GFX_POOL_MB");
    if gfx != 0 {
        out.push(PoolSpec {
            name: "gfx_host",
            size: gfx,
            purpose: MemoryRegionPurpose::GpuPool,
            consume_system_mem: true,
            prealloc: gfx,
            step: 0,
            max_grants: 0,
            gap_before: 0,
        });
    }

    let guest = mb("NCTX_GFX_GUEST_POOL_MB");
    if guest != 0 {
        let prealloc = std::env::var("NCTX_GFX_GUEST_POOL_PREALLOC_MB")
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .map(|v| v << 20)
            .unwrap_or(guest);
        out.push(PoolSpec {
            name: "gpu_guest",
            size: guest,
            purpose: MemoryRegionPurpose::GpuPoolGuest,
            // The VRAM the operator asked for, on top of the RAM they asked for. Flipping this
            // to true would fold it into `--mem` like the host pools -- a one-word change, but it
            // redefines what the app's "video memory" field means against the memory field beside
            // it, so it is the app's decision to make, not a default to drift into.
            consume_system_mem: false,
            prealloc: prealloc.min(guest),
            step: mb("NCTX_GFX_GUEST_POOL_STEP_MB"),
            max_grants: std::env::var("NCTX_GFX_GUEST_POOL_MAX_GRANTS")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(0),
            gap_before: 0,
        });
    }

    let drm = mb("NCTX_DRM2KGSL_POOL_MB");
    if drm != 0 {
        out.push(PoolSpec {
            name: "drm2kgsl_host",
            size: drm,
            purpose: MemoryRegionPurpose::Drm2KgslPool,
            consume_system_mem: true,
            prealloc: drm,
            step: 0,
            max_grants: 0,
            gap_before: 0,
        });
    }

    let venus = mb("NCTX_VENUS_POOL_MB");
    if venus != 0 {
        out.push(PoolSpec {
            name: "venus_host",
            size: venus,
            purpose: MemoryRegionPurpose::VenusPool,
            consume_system_mem: true,
            prealloc: venus,
            step: 0,
            max_grants: 0,
            gap_before: 0,
        });
    }

    // The virtio-media pools. Both are fully pre-shared (step 0): a growable one would need
    // runtime grants over a share device the development phone does not load, and would put a
    // second growable pool into the `pool_id` ordering, which is assigned by call order in the
    // device tree and by address order on the host. See VPU_DESIGN.md §2.2.
    let media = mb("NCTX_MEDIA_POOL_MB");
    if media != 0 {
        out.push(PoolSpec {
            name: "media_host",
            size: media,
            purpose: MemoryRegionPurpose::MediaPool,
            // Host-owned, like the other three host pools: the media device's own buffers, sized
            // by how many streams the VM runs rather than by how much memory it was given.
            consume_system_mem: true,
            prealloc: media,
            step: 0,
            max_grants: 0,
            gap_before: 0,
        });
    }

    let media_guest = mb("NCTX_MEDIA_GUEST_POOL_MB");
    if media_guest != 0 {
        out.push(PoolSpec {
            name: "media_guest",
            size: media_guest,
            purpose: MemoryRegionPurpose::MediaPoolGuest,
            // Guest-owned, like gpu_guest: the guest driver allocates from it, it is the VM's
            // memory, and it stays on top of `--mem` rather than inside it.
            consume_system_mem: false,
            prealloc: media_guest,
            step: 0,
            max_grants: 0,
            gap_before: 0,
        });
    }

    for suffix in ["", "_2"] {
        let size = mb(&format!("DROIDVM_TEST_POOL{}_MB", suffix));
        if size == 0 {
            continue;
        }
        let prealloc = std::env::var(format!("DROIDVM_TEST_POOL{}_PREALLOC_MB", suffix))
            .ok()
            .and_then(|s| s.parse::<u64>().ok())
            .map(|v| v << 20)
            .unwrap_or(size);
        out.push(PoolSpec {
            name: if suffix.is_empty() { "test" } else { "test_2" },
            size,
            purpose: MemoryRegionPurpose::DynamicTestPool,
            // Test scaffolding: additive, so a test pool never moves the guest's RAM out from
            // under whatever is being measured.
            consume_system_mem: false,
            prealloc: prealloc.min(size),
            step: mb(&format!("DROIDVM_TEST_POOL{}_STEP_MB", suffix)),
            // One grant is one memparcel and the VM-wide limit is 1024, shared with Android's
            // own. 64 is deliberately far below it: this pool is for testing, and exhausting
            // the quota takes the phone down until it reboots.
            max_grants: 64,
            gap_before: mb(&format!("DROIDVM_TEST_POOL{}_GAP_MB", suffix)),
        });
    }
    out
}

/// How much of `--mem` the pools take out of it, rounded to the folios the host backs them in.
///
/// A pool's `prealloc`, not its `size`: that is what is really held when the VM boots. The rest of
/// a growable pool's window is address space with nothing behind it until the guest asks for a
/// grant, and a grant is memory the VM did not have a moment earlier -- so charging for it up
/// front would make a VM cost less than `--mem` at boot, which is the same kind of arithmetic by
/// hand this is trying to remove, only in the other direction.
///
/// `gap_before` is not counted: it is address space, and address space no longer comes out of
/// `--mem` now that the pools sit above the block rather than inside it.
fn sys_ram_pool_bytes() -> u64 {
    let folio = 2 << 20;
    pool_specs()
        .iter()
        .filter(|p| p.consume_system_mem)
        .map(|p| p.prealloc.next_multiple_of(folio))
        .sum()
}

/// The height of the block `--mem` describes: guest RAM, the simplefb and the swiotlb, and nothing
/// else. Everything anchored to the top of the VM's memory is anchored to this.
///
/// `--mem` minus what the pools take out of it. The pools' windows then start where this ends, so
/// what the VM holds at boot is the block plus every pool's pre-shared prefix -- which adds back
/// up to `--mem` exactly when every pool comes out of it, and grows past `--mem` only when a
/// growable pool is actually granted more.
fn vm_block_size(components: &VmComponents) -> u64 {
    // Saturating, and deliberately not the place that complains: this is called from eight places
    // that have no way to refuse, and they all have to agree on one number. `guest_memory_layout`
    // makes the judgement once, before anything is laid out at all -- so by the time the rest of
    // these run, a block this arithmetic could not produce honestly has already been rejected.
    components.memory_size.saturating_sub(sys_ram_pool_bytes())
}

fn main_memory_size(components: &VmComponents, hypervisor: &(impl Hypervisor + ?Sized)) -> u64 {
    // Static swiotlb and simplefb are allocated from the end of the block as separate memory
    // regions (for Gunyah), so make the main region smaller. The block itself is already smaller
    // than `--mem` by whatever the pools took; see `vm_block_size`.
    let block = vm_block_size(components);
    let mut main_memory_size = block;
    if hypervisor.check_capability(HypervisorCap::StaticSwiotlbAllocationRequired) {
        if let Some(size) = components.swiotlb {
            main_memory_size = main_memory_size.saturating_sub(size);
        }
        if let Some(ref sfb) = components.simplefb {
            main_memory_size = main_memory_size
                .saturating_sub(get_simplefb_size(sfb, block, components.swiotlb, hypervisor));
        }
    }
    main_memory_size
}

pub struct ArchMemoryLayout {
    pci_cam: AddressRange,
    pci_mem: AddressRange,
}

impl arch::LinuxArch for AArch64 {
    type Error = Error;
    type ArchMemoryLayout = ArchMemoryLayout;

    fn arch_memory_layout(
        components: &VmComponents,
    ) -> std::result::Result<Self::ArchMemoryLayout, Self::Error> {
        let (pci_cam_start, pci_cam_size) = match components.pci_config.cam {
            Some(MemoryRegionConfig { start, size }) => {
                (start, size.unwrap_or(AARCH64_PCI_CAM_SIZE_DEFAULT))
            }
            None => (AARCH64_PCI_CAM_BASE_DEFAULT, AARCH64_PCI_CAM_SIZE_DEFAULT),
        };
        // TODO: Make the PCI slot allocator aware of the CAM size so we can remove this check.
        if pci_cam_size != AARCH64_PCI_CAM_SIZE_DEFAULT {
            return Err(Error::ConfigurePciCam(format!(
                "PCI CAM size must be {AARCH64_PCI_CAM_SIZE_DEFAULT:#x}, got {pci_cam_size:#x}"
            )));
        }
        let pci_cam = AddressRange::from_start_and_size(pci_cam_start, pci_cam_size).ok_or(
            Error::ConfigurePciCam("PCI CAM region overflowed".to_string()),
        )?;
        if pci_cam.end >= AARCH64_PHYS_MEM_START {
            return Err(Error::ConfigurePciCam(format!(
                "PCI CAM ({pci_cam:?}) must be before start of RAM ({AARCH64_PHYS_MEM_START:#x})"
            )));
        }

        let pflash_window =
            AddressRange::from_start_and_size(AARCH64_PFLASH_BASE, AARCH64_PFLASH_MAX_SIZE)
                .unwrap();
        if pci_cam.overlaps(pflash_window) {
            return Err(Error::ConfigurePciCam(format!(
                "PCI CAM ({pci_cam:?}) overlaps reserved pflash window ({pflash_window:?})"
            )));
        }

        let pci_mem = match components.pci_config.mem {
            Some(MemoryRegionConfig { start, size }) => AddressRange::from_start_and_size(
                start,
                size.unwrap_or(AARCH64_PCI_MEM_SIZE_DEFAULT),
            )
            .ok_or(Error::ConfigurePciMem("region overflowed".to_string()))?,
            None => AddressRange::from_start_and_size(
                AARCH64_PCI_MEM_BASE_DEFAULT,
                AARCH64_PCI_MEM_SIZE_DEFAULT,
            )
            .unwrap(),
        };
        if pci_mem.overlaps(pflash_window) {
            return Err(Error::ConfigurePciMem(format!(
                "PCI MMIO ({pci_mem:?}) overlaps reserved pflash window ({pflash_window:?})"
            )));
        }

        Ok(ArchMemoryLayout { pci_cam, pci_mem })
    }

    /// Returns a Vec of the valid memory addresses.
    /// These should be used to configure the GuestMemory structure for the platform.
    fn guest_memory_layout(
        components: &VmComponents,
        _arch_memory_layout: &Self::ArchMemoryLayout,
        hypervisor: &impl Hypervisor,
    ) -> std::result::Result<Vec<(GuestAddress, u64, MemoryRegionOptions)>, Self::Error> {
        let main_memory_size = main_memory_size(components, hypervisor);
        // Everything below reads this, and several things subtract from it again, so it is checked
        // here rather than where each of them would notice. A VM whose swiotlb, framebuffer and
        // pools add up to more than `--mem` is a configuration mistake in whichever of those was
        // set last, and saying which one it was costs nothing here.
        if main_memory_size < AARCH64_MIN_GUEST_RAM {
            let block = vm_block_size(components);
            return Err(Error::GuestRamTooSmall {
                mem: components.memory_size,
                ram: main_memory_size,
                floor: AARCH64_MIN_GUEST_RAM,
                swiotlb: components.swiotlb.unwrap_or(0),
                simplefb: components
                    .simplefb
                    .as_ref()
                    .map(|sfb| get_simplefb_size(sfb, block, components.swiotlb, hypervisor))
                    .unwrap_or(0),
                pools: sys_ram_pool_bytes(),
            });
        }

        // In a pseudo-unprotected VM the guest's RAM is not lent to it: the region at the bottom
        // holds only the shim and the device tree, and everything above it is a window the host
        // shares after the VM has started and the shim accepts before the payload runs. The
        // handoff page sits between them because the host needs somewhere it can still write to
        // once the boot region has been lent away.
        let mut memory_regions = if components.hv_cfg.protection_type.shares_guest_ram() {
            // The boot region is as small as it can be and still hold the shim and the device
            // tree; DROIDVM_SHIM_BOOT_MB moves it, because "as small as it can be" is a claim
            // about a payload nobody has met yet.
            let boot = std::env::var("DROIDVM_SHIM_BOOT_MB")
                .ok()
                .and_then(|v| v.parse::<u64>().ok())
                .map(|mb| mb << 20)
                .unwrap_or(AARCH64_SHIM_BOOT_REGION_SIZE);
            let handoff = AARCH64_SHIM_HANDOFF_SIZE;
            let window = main_memory_size
                .checked_sub(boot + handoff)
                .ok_or(Error::PseudoUnprotectedTooSmall(main_memory_size))?;
            vec![
                (
                    GuestAddress(AARCH64_PHYS_MEM_START),
                    boot,
                    MemoryRegionOptions::new().align(get_block_size()),
                ),
                (
                    GuestAddress(AARCH64_PHYS_MEM_START + boot),
                    handoff,
                    MemoryRegionOptions::new()
                        .purpose(MemoryRegionPurpose::ShimHandoff)
                        .align(2 << 20),
                ),
                (
                    GuestAddress(AARCH64_PHYS_MEM_START + boot + handoff),
                    window,
                    MemoryRegionOptions::new()
                        .purpose(MemoryRegionPurpose::SharedGuestRam)
                        .align(2 << 20),
                ),
            ]
        } else {
            vec![(
                GuestAddress(AARCH64_PHYS_MEM_START),
                main_memory_size,
                MemoryRegionOptions::new().align(get_block_size()),
            )]
        };

        // Allocate memory for the pVM firmware.
        if components.hv_cfg.protection_type.runs_firmware() {
            memory_regions.push((
                GuestAddress(AARCH64_PROTECTED_VM_FW_START),
                AARCH64_PROTECTED_VM_FW_MAX_SIZE,
                MemoryRegionOptions::new().purpose(MemoryRegionPurpose::ProtectedFirmwareRegion),
            ));
        }

        if let Some(size) = components.swiotlb {
            if let Some(addr) = get_swiotlb_addr(vm_block_size(components), size, hypervisor) {
                memory_regions.push((
                    addr,
                    size,
                    MemoryRegionOptions::new().purpose(MemoryRegionPurpose::StaticSwiotlbRegion),
                ));
            }
        }

        // The DroidVM pre-alloc pools. Each is a swiotlb-style purpose region: GunyahVm::new
        // SHARE-blesses it (lend=false) and hugepage-prepares it, build_vm hands its memfd view
        // to the renderer that owns it, and the DT gets the no-map reserved-memory node the
        // Gunyah RM matches by `reg`. The platform-MMIO and PCI windows stack above end_addr(),
        // so they move up past whatever these take -- no window overlap, no special GPA formula.
        // A guest learns a pool's GPA dynamically (map_blob response), so moving one is
        // transparent to it.
        //
        // What each pool is, how big, and whether it comes out of `--mem`: `pool_specs`.
        // One cursor, above everything `--mem` describes. A pool's window never sits inside the
        // block: the block is only as tall as what the pools charged for, and a growable pool's
        // window is larger than that by the part nothing is backing yet. Putting every window
        // above the block instead is what lets `consume_system_mem` be about accounting alone --
        // it decides how much shorter the block is, never where the pool goes -- so a pool can be
        // growable and come out of `--mem` at the same time, which is the useful combination:
        // it costs its `prealloc` at boot and costs more only when the guest is granted more.
        //
        // The platform-MMIO and PCI windows stack above end_addr(), so they move up past whatever
        // this takes on their own.
        let mut top = AARCH64_PHYS_MEM_START + vm_block_size(components);
        for spec in pool_specs() {
            if spec.gap_before != 0 {
                // A hole of guest-physical address space in FRONT of the pool -- no region, no
                // DT node, no shm vdevice, nothing SHARE'd. The pseudo-unprotected window in
                // miniature: the layout covers it, the guest is never told it exists, and the
                // only way anything appears there is a runtime SHARE plus the guest's own
                // MEM_ACCEPT. Measuring that on the sm8650-era RM is what the flag is for.
                let at = top.next_multiple_of(2 << 20);
                base::info!(
                    "GH-POOL: leaving a {:#x} byte hole at {:#x} before the {} pool",
                    spec.gap_before,
                    at,
                    spec.name,
                );
                top = at + spec.gap_before;
            }
            let base = top.next_multiple_of(2 << 20);
            memory_regions.push((
                GuestAddress(base),
                spec.size,
                MemoryRegionOptions::new()
                    .purpose(spec.purpose)
                    .align(2 << 20)
                    // Written out even where it is the default the builder already produces, so
                    // that turning one of these into a growable pool is a visible edit to its
                    // entry in `pool_specs` rather than an absent field here.
                    .growable_pool(spec.prealloc, spec.step)
                    .max_grants(spec.max_grants),
            ));
            base::info!(
                "GH-POOL: {} pool {:#x}..{:#x} prealloc {:#x} step {:#x} ({} --mem)",
                spec.name,
                base,
                base + spec.size,
                spec.prealloc,
                spec.step,
                if spec.consume_system_mem { "out of" } else { "on top of" },
            );
            top = base + spec.size;
        }

        // Add simplefb region as SharedFramebuffer.
        // For Gunyah (StaticSwiotlbAllocationRequired), the region is placed at
        // end of RAM (before swiotlb) and follows the swiotlb sharing path:
        //   lend=false → set_user_memory_region (host keeps read access)
        //   create_shm_node=true → Gunyah RM creates memparcel (guest gets stage-2 mapping)
        // A reserved-memory node with no-map prevents the guest from using it as
        // regular RAM, while allowing ioremap_wc() from the simplefb driver.
        // For non-Gunyah, the region stays at a fixed MMIO address (0x50000000).
        if let Some(ref sfb) = components.simplefb {
            let fb_addr = get_simplefb_addr(sfb, vm_block_size(components), components.swiotlb, hypervisor);
            let fb_alloc = get_simplefb_size(sfb, vm_block_size(components), components.swiotlb, hypervisor);
            // 2 MiB-aligned like the pools, and for the pool reason: GunyahVm::new folds this
            // region into 2 MiB folios through its own mapping before anything can reference a
            // page, and MADV_COLLAPSE only forms a PMD where the virtual address and the file
            // offset are congruent mod 2 MiB. The offset already is (the region is a 2 MiB-granular
            // slice at the top of the memfd); this is the other half, so the fold is guaranteed
            // rather than dependent on where mmap happened to land the mapping.
            memory_regions.push((
                GuestAddress(fb_addr),
                fb_alloc,
                MemoryRegionOptions::new()
                    .purpose(MemoryRegionPurpose::SharedFramebuffer)
                    .align(2 << 20),
            ));
        } else if components.pci_boot_framebuffer
            && (matches!(components.vm_image, VmImage::Bios(_))
                || (components.initrd_image.is_none()
                    && components.extra_kernel_params.is_empty()))
            && hypervisor.check_capability(HypervisorCap::StaticSwiotlbAllocationRequired)
        {
            // Gunyah with a GPU and without simplefb: reserve a 64 MiB SHARE'd linear boot
            // framebuffer aligned to 64 MiB for virtio-gpu PCI BAR4 (covers up to 4K 3840x2400x4
            // = 36.9 MiB). Exposing GOP FrameBufferBase inside virtio-gpu's BAR4 lets Windows
            // dxgkrnl hand POST display ownership directly to the WDDM driver and tear down
            // BasicDisplay. DroidVM passes edk2-gunyah.fd as a positional kernel image with no
            // initrd or kernel cmdline, so allow both VmImage::Bios and parameter-less kernel
            // firmware images while direct Linux kernel boots (with --params or --initrd) skip
            // it so pci-host-generic does not collide with the no-map reserved-memory region.
            // Headless VMs (pci_boot_framebuffer == false) also skip this allocation.
            const PCI_BOOT_FB_SIZE: u64 = 64 * 1024 * 1024;
            // Must sit at >= 4 GiB so EDK2's FdtPciHostBridgeLib exposes it as PMemAbove4G
            // (PciRootBridgeIo rejects PMemAbove4G.Base < SIZE_4GB and FdtPciHostBridgeLib
            // skips sub-4 GiB MMIO64 ranges when MMIO32 is already present).
            let fb_addr = top.max(1u64 << 32).next_multiple_of(PCI_BOOT_FB_SIZE);
            memory_regions.push((
                GuestAddress(fb_addr),
                PCI_BOOT_FB_SIZE,
                MemoryRegionOptions::new()
                    .purpose(MemoryRegionPurpose::PciBootFramebuffer)
                    .align(2 << 20),
            ));
            base::info!(
                "GH-BOOT-FB: PCI BAR4 linear framebuffer {:#x}..{:#x} (64 MiB)",
                fb_addr,
                fb_addr + PCI_BOOT_FB_SIZE,
            );
        }

        Ok(memory_regions)
    }

    fn get_system_allocator_config<V: Vm>(
        vm: &V,
        arch_memory_layout: &Self::ArchMemoryLayout,
    ) -> SystemAllocatorConfig {
        let guest_phys_end = 1u64 << vm.get_guest_phys_addr_bits();
        // The platform MMIO region is immediately past the end of RAM.
        let plat_mmio_base = vm.get_memory().end_addr().offset();
        let plat_mmio_size = AARCH64_PLATFORM_MMIO_SIZE;

        let (high_mmio_base, high_mmio_size) = if matches!(
            vm.hypervisor_kind(),
            HypervisorKind::Gunyah
        ) {
            // Gunyah only establishes guest stage-2 mappings for IPAs within the VM's IPA
            // layout [base-address, base-address + size-max) declared in gunyah-vm-config
            // (see GunyahVm::create_fdt). base-address is PHYS_MEM_START (it also locates the
            // guest kernel), so the host-visible virtio-gpu BAR must sit ABOVE RAM and below
            // the layout top — not in the normal >4GiB high-MMIO window (outside the layout)
            // nor below PHYS_MEM_START. A BAR outside the layout is accepted by the SHARE
            // ioctl but never gets a working stage-2 entry, so the guest SIGBUSes on access.
            //
            // Place the 64-bit PCI MMIO window immediately above the platform MMIO region
            // (i.e. just above guest RAM). Size the window for a 4 GiB host-visible BAR:
            // PCI requires size-aligned BAR placement, so the window must reach the next
            // 4 GiB boundary above its base plus the BAR itself, plus slack for the other
            // 64-bit BARs. gunyah size-max headroom is raised to match (see
            // hypervisor/src/gunyah/aarch64.rs create_fdt).
            let base = plat_mmio_base + plat_mmio_size;
            let window_top = gunyah_high_mmio_window_top(plat_mmio_base);
            base::warn!(
                "GUNYAH-HIGHMMIO: base={:#x} top={:#x} size={:#x} (plat_mmio_base={:#x})",
                base, window_top, window_top - base, plat_mmio_base
            );
            (base, window_top - base)
        } else if matches!(vm.hypervisor_kind(), HypervisorKind::Geniezone) {
            // No high window, see AARCH64_GENIEZONE_PCI_MEM_BASE. The allocator falls back to the
            // low one, and the FDT describes a single 32-bit window: EDK2 refuses a 64-bit one
            // that starts below 4 GiB.
            (0, 0)
        } else {
            // Place the 64-bit PCI MMIO window above 4GiB so firmware does not see a
            // single aperture that straddles the 32-bit boundary.
            let high_mmio_base = (plat_mmio_base + plat_mmio_size).max(1u64 << 32);
            let high_mmio_size = guest_phys_end
                .checked_sub(high_mmio_base)
                .unwrap_or_else(|| {
                    panic!(
                        "guest_phys_end {:#x} < high_mmio_base {:#x}",
                        guest_phys_end, high_mmio_base,
                    );
                });
            (high_mmio_base, high_mmio_size)
        };
        SystemAllocatorConfig {
            io: None,
            low_mmio: arch_memory_layout.pci_mem,
            high_mmio: AddressRange::from_start_and_size(high_mmio_base, high_mmio_size)
                .expect("invalid high mmio region"),
            platform_mmio: Some(
                AddressRange::from_start_and_size(plat_mmio_base, plat_mmio_size)
                    .expect("invalid platform mmio region"),
            ),
            first_irq: AARCH64_IRQ_BASE,
        }
    }

    fn build_vm<V, Vcpu>(
        mut components: VmComponents,
        arch_memory_layout: &Self::ArchMemoryLayout,
        _vm_evt_wrtube: &SendTube,
        system_allocator: &mut SystemAllocator,
        serial_parameters: &BTreeMap<(SerialHardware, u8), SerialParameters>,
        serial_jail: Option<Minijail>,
        (bat_type, bat_jail): (Option<BatteryType>, Option<Minijail>),
        mut vm: V,
        ramoops_region: Option<arch::pstore::RamoopsRegion>,
        devs: Vec<(Box<dyn BusDeviceObj>, Option<Minijail>)>,
        irq_chip: &mut dyn IrqChipAArch64,
        vcpu_ids: &mut Vec<usize>,
        dump_device_tree_blob: Option<PathBuf>,
        _debugcon_jail: Option<Minijail>,
        #[cfg(feature = "swap")] swap_controller: &mut Option<swap::SwapController>,
        _guest_suspended_cvar: Option<Arc<(Mutex<bool>, Condvar)>>,
        device_tree_overlays: Vec<DtbOverlay>,
        fdt_position: Option<FdtPosition>,
        no_pmu: bool,
    ) -> std::result::Result<RunnableLinuxVm<V, Vcpu>, Self::Error>
    where
        V: VmAArch64,
        Vcpu: VcpuAArch64,
    {
        let has_bios = matches!(components.vm_image, VmImage::Bios(_));
        let mem = vm.get_memory().clone();

        let main_memory_size = main_memory_size(&components, vm.get_hypervisor());
        // Once, here: `components` is consumed field by field further down, and every anchor below
        // needs the same number the layout used.
        let vm_block = vm_block_size(&components);

        // Where the guest's RAM begins. In a pseudo-unprotected VM the bottom of the address
        // space is the shim's, the device tree's and the handoff page's; everything the payload
        // will ever see starts above them.
        let shares_guest_ram = components.hv_cfg.protection_type.shares_guest_ram();
        let window_start = if shares_guest_ram {
            mem.regions()
                .find(|r| r.options.purpose == MemoryRegionPurpose::SharedGuestRam)
                .map(|r| r.guest_addr.offset())
                .ok_or(Error::PseudoUnprotectedTooSmall(main_memory_size))?
        } else {
            AARCH64_PHYS_MEM_START
        };
        // Where the handoff page ended up, read back off the layout for the same reason: one place
        // decides it, everything else asks.
        let handoff_addr = mem
            .regions()
            .find(|r| r.options.purpose == MemoryRegionPurpose::ShimHandoff)
            .map(|r| r.guest_addr);

        let fdt_position = fdt_position.unwrap_or(if has_bios {
            FdtPosition::Start
        } else {
            FdtPosition::End
        });
        // The device tree stays in the lent boot region even in the pseudo-unprotected mode: the
        // resource manager locates the guest's image through the parcel that carries the tree, so
        // it cannot live in a window that does not exist yet. The payload goes to the bottom of
        // the window instead, and the shim is what the hypervisor starts.
        let fdt_position = if shares_guest_ram {
            FdtPosition::Start
        } else {
            fdt_position
        };
        let payload_address = if shares_guest_ram {
            GuestAddress(window_start)
        } else {
            match fdt_position {
                // If FDT is at the start RAM, the payload needs to go somewhere after it.
                FdtPosition::Start => GuestAddress(AARCH64_PHYS_MEM_START + AARCH64_FDT_MAX_SIZE),
                // Otherwise, put the payload at the start of RAM.
                FdtPosition::End | FdtPosition::AfterPayload => {
                    GuestAddress(AARCH64_PHYS_MEM_START)
                }
            }
        };

        // separate out image loading from other setup to get a specific error for
        // image loading
        let mut initrd = None;
        let (payload, payload_end_address) = match components.vm_image {
            VmImage::Bios(ref mut bios) => {
                let image_size = arch::load_image(&mem, bios, payload_address, u64::MAX)
                    .map_err(Error::BiosLoadFailure)?;
                (
                    PayloadType::Bios {
                        entry: payload_address,
                        image_size: image_size as u64,
                    },
                    payload_address
                        .checked_add(image_size.try_into().unwrap())
                        .and_then(|end| end.checked_sub(1))
                        .unwrap(),
                )
            }
            VmImage::Kernel(ref mut kernel_image) => {
                let loaded_kernel = load_kernel(&mem, payload_address, kernel_image)?;
                let kernel_end = loaded_kernel.address_range.end;
                let mut payload_end = GuestAddress(kernel_end);
                initrd = match components.initrd_image {
                    Some(initrd_file) => {
                        let mut initrd_file = initrd_file;
                        let initrd_addr = (kernel_end + 1 + (AARCH64_INITRD_ALIGN - 1))
                            & !(AARCH64_INITRD_ALIGN - 1);
                        // Measured from where the payload actually lives: in the
                        // pseudo-unprotected mode that is the window, which starts above the boot
                        // region rather than at the bottom of the address space.
                        let initrd_max_size =
                            (AARCH64_PHYS_MEM_START + main_memory_size)
                                .saturating_sub(initrd_addr);
                        let initrd_addr = GuestAddress(initrd_addr);
                        let initrd_size =
                            arch::load_image(&mem, &mut initrd_file, initrd_addr, initrd_max_size)
                                .map_err(Error::InitrdLoadFailure)?;
                        payload_end = initrd_addr
                            .checked_add(initrd_size.try_into().unwrap())
                            .and_then(|end| end.checked_sub(1))
                            .unwrap();
                        Some((initrd_addr, initrd_size))
                    }
                    None => None,
                };
                (PayloadType::Kernel(loaded_kernel), payload_end)
            }
        };

        let memory_end = GuestAddress(AARCH64_PHYS_MEM_START + main_memory_size);

        let fdt_address = match fdt_position {
            // In the pseudo-unprotected mode the bottom of the boot region belongs to the shim,
            // and the tree follows it; everywhere else "start" means the very bottom of RAM.
            FdtPosition::Start if shares_guest_ram => {
                GuestAddress(AARCH64_PHYS_MEM_START + AARCH64_SHIM_FDT_OFFSET)
            }
            FdtPosition::Start => GuestAddress(AARCH64_PHYS_MEM_START),
            FdtPosition::End => {
                let addr = memory_end
                    .checked_sub(AARCH64_FDT_MAX_SIZE)
                    .expect("Not enough memory for FDT")
                    .align_down(AARCH64_FDT_ALIGN);
                assert!(addr > payload_end_address, "Not enough memory for FDT");
                addr
            }
            FdtPosition::AfterPayload => payload_end_address
                .checked_add(1)
                .and_then(|addr| addr.align(AARCH64_FDT_ALIGN))
                .expect("Not enough memory for FDT"),
        };

        let mut use_pmu = vm
            .get_hypervisor()
            .check_capability(HypervisorCap::ArmPmuV3);
        use_pmu &= !no_pmu;
        let vcpu_count = components.vcpu_count;
        let mut has_pvtime = true;
        let mut vcpus = Vec::with_capacity(vcpu_count);
        let mut vcpu_init = Vec::with_capacity(vcpu_count);
        for vcpu_id in 0..vcpu_count {
            let vcpu: Vcpu = *vm
                .create_vcpu(vcpu_id)
                .map_err(Error::CreateVcpu)?
                .downcast::<Vcpu>()
                .map_err(|_| Error::DowncastVcpu)?;
            let per_vcpu_init = if vm
                .get_hypervisor()
                .check_capability(HypervisorCap::HypervisorInitializedBootContext)
            {
                // No registers are initialized: VcpuInitAArch64.regs is an empty BTreeMap
                Default::default()
            } else {
                Self::vcpu_init(
                    vcpu_id,
                    &payload,
                    fdt_address,
                    components.hv_cfg.protection_type,
                    components.boot_cpu,
                )
            };
            has_pvtime &= vcpu.has_pvtime_support();
            vcpus.push(vcpu);
            vcpu_ids.push(vcpu_id);
            vcpu_init.push(per_vcpu_init);
        }

        if components.sve_config.auto {
            components.sve_config.enable = vm.check_capability(VmCap::Sve);
        }

        // Initialize Vcpus after all Vcpu objects have been created.
        for (vcpu_id, vcpu) in vcpus.iter().enumerate() {
            let features =
                &Self::vcpu_features(vcpu_id, use_pmu, components.boot_cpu, components.sve_config);
            vcpu.init(features).map_err(Error::VcpuInit)?;
        }

        irq_chip.finalize().map_err(Error::FinalizeIrqChip)?;

        if has_pvtime {
            let pvtime_mem = MemoryMappingBuilder::new(AARCH64_PVTIME_IPA_MAX_SIZE as usize)
                .build()
                .map_err(Error::BuildPvtimeError)?;
            vm.add_memory_region(
                GuestAddress(AARCH64_PVTIME_IPA_START),
                Box::new(pvtime_mem),
                false,
                false,
                MemCacheType::CacheCoherent,
            )
            .map_err(Error::MapPvtimeError)?;
        }

        if components.hv_cfg.protection_type.needs_firmware_loaded() {
            arch::load_image(
                &mem,
                &mut components
                    .pvm_fw
                    .expect("pvmfw must be available if ProtectionType loads it"),
                GuestAddress(AARCH64_PROTECTED_VM_FW_START),
                AARCH64_PROTECTED_VM_FW_MAX_SIZE,
            )
            .map_err(Error::CustomPvmFwLoadFailure)?;
        } else if components.hv_cfg.protection_type.runs_firmware() {
            // Tell the hypervisor to load the pVM firmware.
            vm.load_protected_vm_firmware(
                GuestAddress(AARCH64_PROTECTED_VM_FW_START),
                AARCH64_PROTECTED_VM_FW_MAX_SIZE,
            )
            .map_err(Error::PvmFwLoadFailure)?;
        }

        for (vcpu_id, vcpu) in vcpus.iter().enumerate() {
            use_pmu &= vcpu.init_pmu(AARCH64_PMU_IRQ as u64 + 16).is_ok();
            if has_pvtime {
                vcpu.init_pvtime(AARCH64_PVTIME_IPA_START + (vcpu_id as u64 * AARCH64_PVTIME_SIZE))
                    .map_err(Error::InitPvtimeError)?;
            }
        }

        let mmio_bus = Arc::new(devices::Bus::new(BusType::Mmio));

        // ARM doesn't really use the io bus like x86, so just create an empty bus.
        let io_bus = Arc::new(devices::Bus::new(BusType::Io));

        // Event used by PMDevice to notify crosvm that
        // guest OS is trying to suspend.
        let (suspend_tube_send, suspend_tube_recv) =
            Tube::directional_pair().map_err(Error::CreateTube)?;
        let suspend_tube_send = Arc::new(Mutex::new(suspend_tube_send));

        let (pci_devices, others): (Vec<_>, Vec<_>) = devs
            .into_iter()
            .partition(|(dev, _)| dev.as_pci_device().is_some());

        let pci_devices = pci_devices
            .into_iter()
            .map(|(dev, jail_orig)| (dev.into_pci_device().unwrap(), jail_orig))
            .collect();
        let pci_boot_fb = mem
            .regions()
            .find(|r| r.options.purpose == MemoryRegionPurpose::PciBootFramebuffer)
            .map(|r| (r.guest_addr.offset(), r.size as u64));
        if let Some((fb_gpa, fb_size)) = pci_boot_fb {
            system_allocator.set_pci_boot_framebuffer(fb_gpa, fb_size);
        }

        let (pci, pci_irqs, mut pid_debug_label_map, _amls, _gpe_scope_amls) =
            arch::generate_pci_root(
                pci_devices,
                irq_chip.as_irq_chip_mut(),
                mmio_bus.clone(),
                GuestAddress(arch_memory_layout.pci_cam.start),
                12,
                io_bus.clone(),
                system_allocator,
                &mut vm,
                // Reserve the top two SPIs for the fixed GPIO/VMWDT interrupts
                // (AARCH64_GPIO_IRQ / AARCH64_VMWDT_IRQ) so the dynamically
                // allocated virtio-pci IRQs can't collide with them.
                (devices::AARCH64_GIC_NR_SPIS - AARCH64_IRQ_BASE - 2) as usize,
                None,
                #[cfg(feature = "swap")]
                swap_controller,
            )
            .map_err(Error::CreatePciRoot)?;

        // Alias the boot framebuffer at the reserved end of the existing GPU
        // shared-memory BAR. Keep the FDT reservation on the original RAM range.
        let mut boot_framebuffer_bar = None;
        if matches!(vm.hypervisor_kind(), HypervisorKind::Gunyah)
            && components.simplefb.as_ref().is_some_and(|fb| fb.gpu_boot_in_bar)
        {
            if let Some(region) = mem.regions()
                .find(|region| region.options.purpose == MemoryRegionPurpose::SharedFramebuffer)
            {
                let gpu_bars: Vec<_> = (0..32)
                    .flat_map(|dev| (0..8).map(move |func| PciAddress { bus: 0, dev, func }))
                    .filter(|&address| pci.config_space_read(address, 0) == 0x1050_1af4)
                    .filter_map(|address| {
                        let allocation = resources::Alloc::PciBar {
                            bus: address.bus,
                            dev: address.dev,
                            func: address.func,
                            bar: 2, // VirtIO host-visible shared-memory BAR
                        };
                        system_allocator.mmio_allocator(MmioType::High)
                            .get(&allocation)
                            .map(|(range, _)| *range)
                    })
                    .collect();
                if let [bar] = gpu_bars.as_slice() {
                    let result = (|| -> anyhow::Result<u64> {
                        let aperture_size = bar.end - bar.start + 1;
                        let tail = devices::virtio::gpu_boot_framebuffer_offset(aperture_size, region.size as u64)
                            .ok_or_else(|| anyhow::anyhow!("boot framebuffer would change the BAR size"))?;
                        // The vCPUs have not started, so use the host allocation and
                        // let EDK2 verify that firmware kept it at the same address.
                        let alias = bar.start.checked_add(tail)
                            .ok_or_else(|| anyhow::anyhow!("boot framebuffer address overflow"))?;
                        let end = alias.checked_add(region.size as u64 - 1)
                            .ok_or_else(|| anyhow::anyhow!("boot framebuffer range overflow"))?;
                        anyhow::ensure!(end <= bar.end, "boot framebuffer exceeds GPU BAR2");
                        let (backing, offset) = mem.offset_from_base(region.guest_addr)?;
                        let file = File::from(base::SafeDescriptor::try_from(
                            backing as &dyn base::AsRawDescriptor,
                        )?);
                        let mapping = MemoryMappingBuilder::new(region.size)
                            .from_file(&file)
                            .offset(offset)
                            .align(2 << 20)
                            .build()?;
                        vm.set_boot_framebuffer(GuestAddress(alias), Box::new(mapping))?;
                        Ok(alias)
                    })();
                    match result {
                        Ok(alias) => {
                            base::info!("GPU-BOOT-BAR: queued BAR2 tail at {alias:#x} ({} bytes)", region.size);
                            boot_framebuffer_bar = Some(alias);
                        }
                        Err(error) => base::warn!("GPU-BOOT-BAR: keeping the RAM framebuffer: {error:#}"),
                    }
                } else {
                    base::debug!("GPU-BOOT-BAR: found {} GPU framebuffer apertures", gpu_bars.len());
                }
            }
        }

        let pci_root = Arc::new(Mutex::new(pci));
        let pci_bus = Arc::new(Mutex::new(PciConfigMmio::new(pci_root.clone(), 12)));
        let (platform_devices, others): (Vec<_>, Vec<_>) = others
            .into_iter()
            .partition(|(dev, _)| dev.as_platform_device().is_some());
        let (virtio_mmio_devices, _others): (Vec<_>, Vec<_>) = others
            .into_iter()
            .partition(|(dev, _)| dev.as_virtio_mmio_device().is_some());

        let platform_devices = platform_devices
            .into_iter()
            .map(|(dev, jail_orig)| (*(dev.into_platform_device().unwrap()), jail_orig))
            .collect();
        let (platform_devices, mut platform_pid_debug_label_map, dev_resources) =
            arch::sys::linux::generate_platform_bus(
                platform_devices,
                irq_chip.as_irq_chip_mut(),
                &mmio_bus,
                system_allocator,
                &mut vm,
                #[cfg(feature = "swap")]
                swap_controller,
                components.hv_cfg.protection_type,
            )
            .map_err(Error::CreatePlatformBus)?;
        pid_debug_label_map.append(&mut platform_pid_debug_label_map);

        // virtio-mmio devices: a page each from AARCH64_VIRTIO_MMIO_BASE, a level SPI each (the
        // virtio-pci INTx shape) or, with --virtio-mmio-edge-irq, an edge SPI (Gunyah loses level
        // irqfd interrupts to WFI vCPUs), and their queue-notify ioevents registered with the
        // hypervisor.
        // They live in this process; a jail would need a proxy that only PCI devices get here.
        if virtio_mmio_devices.len() > AARCH64_VIRTIO_MMIO_MAX {
            return Err(Error::VirtioMmioTooMany(virtio_mmio_devices.len()));
        }
        let mut virtio_mmio_fdt = Vec::new();
        for (index, (dev, _jail)) in virtio_mmio_devices.into_iter().enumerate() {
            let mut dev = dev.into_virtio_mmio_device().unwrap();
            let base = AARCH64_VIRTIO_MMIO_BASE + index as u64 * AARCH64_VIRTIO_MMIO_STRIDE;
            dev.set_mmio_base(base);
            let irq = system_allocator.allocate_irq().ok_or(Error::AllocateIrq)?;
            let irq_evt = devices::IrqLevelEvent::new().map_err(Error::CreateEvent)?;
            dev.assign_irq(&irq_evt, irq);
            for (event, addr, datamatch) in dev.ioevents() {
                vm.register_ioevent(event, IoEventAddress::Mmio(addr), datamatch)
                    .map_err(Error::RegisterIoevent)?;
            }
            let source = IrqEventSource {
                device_id: dev.device_id(),
                queue_id: 0,
                device_name: dev.debug_label(),
            };
            let edge = dev.edge_irq();
            if edge {
                // The device writes the level event's trigger; nothing waits on its resample.
                let edge_evt = devices::IrqEdgeEvent::from_event(
                    irq_evt.get_trigger().try_clone().map_err(Error::CloneEvent)?,
                );
                irq_chip
                    .register_edge_irq_event(irq, &edge_evt, source)
                    .map_err(Error::RegisterIrqfd)?;
            } else {
                irq_chip
                    .register_level_irq_event(irq, &irq_evt, source)
                    .map_err(Error::RegisterIrqfd)?;
            }
            base::info!(
                "virtio-mmio: {} at {:#x} irq {} {}",
                dev.debug_label(),
                base,
                irq,
                if edge { "edge" } else { "level" }
            );
            // These devices stay in the VMM after PCI/platform sandbox setup. Forward the
            // same lifecycle callback as the other buses: GPU starts its renderer worker here.
            dev.on_sandboxed();
            mmio_bus
                .insert(
                    Arc::new(Mutex::new(*dev)),
                    base,
                    devices::virtio::VIRTIO_MMIO_REGION_SZ,
                )
                .map_err(Error::RegisterVirtioMmio)?;
            virtio_mmio_fdt.push((base, devices::virtio::VIRTIO_MMIO_REGION_SZ, irq, edge));
        }

        let tpm_crb_enabled = components.tpm2_state_path.is_some();
        let tpm_crb_cfg = components.tpm2_state_path.take().map(|state_path| {
            let shared_buf = mem
                .regions()
                .find(|r| r.options.purpose == MemoryRegionPurpose::ShimHandoff)
                .and_then(|r| {
                    let off = devices::tpm_crb::TPM_CRB_SHARED_OFFSET;
                    if r.size as u64 >= off + AARCH64_TPM_CRB_SIZE {
                        Some((mem.clone(), r.guest_addr.unchecked_add(off)))
                    } else {
                        None
                    }
                });
            (shared_buf, state_path)
        });
        let (vmwdt_host_tube, vmwdt_control_tube) = Tube::pair().map_err(Error::CreateTube)?;
        let pm = Self::add_arch_devs(
            irq_chip.as_irq_chip_mut(),
            &mmio_bus,
            vcpu_count,
            _vm_evt_wrtube,
            vmwdt_control_tube,
            tpm_crb_cfg,
        )?;

        let pflash_cfg = if let Some(pflash_image) = components.pflash_image.take() {
            Some(Self::setup_pflash(
                pflash_image,
                components.pflash_block_size,
                &mmio_bus,
            )?)
        } else {
            None
        };

        let com_evt_1_3 = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
        let com_evt_2_4 = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
        let serial_devices = arch::add_serial_devices(
            components.hv_cfg.protection_type,
            &mmio_bus,
            (AARCH64_SERIAL_1_3_IRQ, com_evt_1_3.get_trigger()),
            (AARCH64_SERIAL_2_4_IRQ, com_evt_2_4.get_trigger()),
            serial_parameters,
            serial_jail,
            #[cfg(feature = "swap")]
            swap_controller,
        )
        .map_err(Error::CreateSerialDevices)?;

        let source = IrqEventSource {
            device_id: Serial::device_id(),
            queue_id: 0,
            device_name: Serial::debug_label(),
        };
        irq_chip
            .register_edge_irq_event(AARCH64_SERIAL_1_3_IRQ, &com_evt_1_3, source.clone())
            .map_err(Error::RegisterIrqfd)?;
        irq_chip
            .register_edge_irq_event(AARCH64_SERIAL_2_4_IRQ, &com_evt_2_4, source)
            .map_err(Error::RegisterIrqfd)?;

        // ARM SBSA UART (optional): added only when the guest config asked for
        // `--serial hardware=sbsa,num=1`. It is a standalone device, separate from
        // the four 16550 COM ports above, with its own MMIO page and a
        // dynamically-allocated SPI. Returns (base, irq, is_console) for the FDT.
        let sbsa_uart_cfg = if let Some(param) =
            serial_parameters.get(&(SerialHardware::Sbsa, 1))
        {
            let sbsa_evt = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
            let sbsa_irq = system_allocator.allocate_irq().ok_or(
                Error::CreateSerialDevices(arch::DeviceRegistrationError::AllocateIrq),
            )?;
            let mut sbsa_keep_rds = Vec::new();
            let sbsa = param
                .create_serial_device::<SbsaUart>(
                    components.hv_cfg.protection_type,
                    sbsa_evt.get_trigger(),
                    &mut sbsa_keep_rds,
                )
                .map_err(|e| {
                    Error::CreateSerialDevices(arch::DeviceRegistrationError::CreateSerialDevice(e))
                })?;
            mmio_bus
                .insert(
                    Arc::new(Mutex::new(sbsa)),
                    AARCH64_SBSA_UART_BASE,
                    AARCH64_SBSA_UART_SIZE,
                )
                .expect("failed to add SBSA UART to MMIO bus");
            irq_chip
                .register_edge_irq_event(
                    sbsa_irq,
                    &sbsa_evt,
                    IrqEventSource {
                        device_id: SbsaUart::device_id(),
                        queue_id: 0,
                        device_name: SbsaUart::debug_label(),
                    },
                )
                .map_err(Error::RegisterIrqfd)?;
            Some((AARCH64_SBSA_UART_BASE, sbsa_irq, param.console))
        } else {
            None
        };

        mmio_bus
            .insert(
                pci_bus,
                arch_memory_layout.pci_cam.start,
                arch_memory_layout.pci_cam.len().unwrap(),
            )
            .map_err(Error::RegisterPci)?;

        let (vcpufreq_host_tube, vcpufreq_control_tube) =
            Tube::pair().map_err(Error::CreateTube)?;
        let vcpufreq_shared_tube = Arc::new(Mutex::new(vcpufreq_control_tube));
        #[cfg(any(target_os = "android", target_os = "linux"))]
        if !components.cpu_frequencies.is_empty() {
            let mut freq_domain_vcpus: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
            let mut freq_domain_perfs: BTreeMap<u32, Arc<AtomicU32>> = BTreeMap::new();
            let mut vcpu_affinities: Vec<u32> = Vec::new();
            for vcpu in 0..vcpu_count {
                let freq_domain = *components.vcpu_domains.get(&vcpu).unwrap_or(&(vcpu as u32));
                freq_domain_vcpus.entry(freq_domain).or_default().push(vcpu);
                let vcpu_affinity = match components.vcpu_affinity.clone() {
                    Some(VcpuAffinity::Global(v)) => v,
                    Some(VcpuAffinity::PerVcpu(mut m)) => m.remove(&vcpu).unwrap_or_default(),
                    None => panic!("vcpu_affinity needs to be set for VirtCpufreq"),
                };
                vcpu_affinities.push(vcpu_affinity[0].try_into().unwrap());
            }
            for domain in freq_domain_vcpus.keys() {
                let domain_perf = Arc::new(AtomicU32::new(0));
                freq_domain_perfs.insert(*domain, domain_perf);
            }
            let largest_vcpu_affinity_idx = *vcpu_affinities.iter().max().unwrap() as usize;
            for (vcpu, vcpu_affinity) in vcpu_affinities.iter().enumerate() {
                let mut virtfreq_size = AARCH64_VIRTFREQ_SIZE;
                if components.virt_cpufreq_v2 {
                    let domain = *components.vcpu_domains.get(&vcpu).unwrap_or(&(vcpu as u32));
                    virtfreq_size = AARCH64_VIRTFREQ_V2_SIZE;
                    let virt_cpufreq = Arc::new(Mutex::new(VirtCpufreqV2::new(
                        vcpu,
                        *vcpu_affinity,
                        components.cpu_frequencies.get(&vcpu).unwrap().clone(),
                        components.vcpu_domain_paths.get(&vcpu).cloned(),
                        domain,
                        *components.normalized_cpu_ipc_ratios.get(&vcpu).unwrap(),
                        largest_vcpu_affinity_idx,
                        vcpufreq_shared_tube.clone(),
                        freq_domain_vcpus.get(&domain).unwrap().clone(),
                        freq_domain_perfs.get(&domain).unwrap().clone(),
                    )));
                    mmio_bus
                        .insert(
                            virt_cpufreq,
                            AARCH64_VIRTFREQ_BASE + (vcpu as u64 * virtfreq_size),
                            virtfreq_size,
                        )
                        .map_err(Error::RegisterVirtCpufreq)?;
                } else {
                    let virt_cpufreq = Arc::new(Mutex::new(VirtCpufreq::new(
                        *vcpu_affinity,
                        *components.cpu_capacity.get(&vcpu).unwrap(),
                        *components
                            .cpu_frequencies
                            .get(&vcpu)
                            .unwrap()
                            .iter()
                            .max()
                            .unwrap(),
                    )));
                    mmio_bus
                        .insert(
                            virt_cpufreq,
                            AARCH64_VIRTFREQ_BASE + (vcpu as u64 * virtfreq_size),
                            virtfreq_size,
                        )
                        .map_err(Error::RegisterVirtCpufreq)?;
                }

                if vcpu as u64 * AARCH64_VIRTFREQ_SIZE + virtfreq_size > AARCH64_VIRTFREQ_MAXSIZE {
                    panic!("Exceeded maximum number of virt cpufreq devices");
                }
            }
        }

        let mut cmdline = Self::get_base_linux_cmdline();
        get_serial_cmdline(&mut cmdline, serial_parameters, "mmio", &serial_devices)
            .map_err(Error::GetSerialCmdline)?;
        for param in components.extra_kernel_params {
            cmdline.insert_str(&param).map_err(Error::Cmdline)?;
        }

        if let Some(ramoops_region) = ramoops_region {
            arch::pstore::add_ramoops_kernel_cmdline(&mut cmdline, &ramoops_region)
                .map_err(Error::Cmdline)?;
        }

        let psci_version = vcpus[0].get_psci_version().map_err(Error::GetPsciVersion)?;

        // Static swiotlb is only allocated when the hypervisor requires it.  GenieZone does not
        // (guest RAM is mapped directly into the host), so even if the launcher still passes
        // `--swiotlb` do not advertise a restricted-dma-pool: create_fdt() would otherwise emit
        // a size-only pool plus a PCI memory-region phandle, and the guest would reserve and
        // bounce through RAM the VMM never set aside.  Gunyah/KVM keep their existing shape.
        let swiotlb_fdt = if matches!(vm.hypervisor_kind(), HypervisorKind::Geniezone) {
            None
        } else {
            components.swiotlb.map(|size| {
                (
                    get_swiotlb_addr(vm_block, size, vm.get_hypervisor()),
                    size,
                )
            })
        };

        let pci_cfg = fdt::PciConfigRegion {
            base: arch_memory_layout.pci_cam.start,
            size: arch_memory_layout.pci_cam.len().unwrap(),
        };

        let mut pci_ranges: Vec<fdt::PciRange> = Vec::new();

        let mut add_pci_ranges = |
            alloc: &AddressAllocator,
            space: fdt::PciAddressSpace,
            prefetchable: bool,
        | {
            pci_ranges.extend(alloc.pools().iter().map(|range| fdt::PciRange {
                space,
                bus_address: range.start,
                cpu_physical_address: range.start,
                size: range.len().unwrap(),
                prefetchable,
            }));
        };

        add_pci_ranges(
            system_allocator.mmio_allocator(MmioType::Low),
            fdt::PciAddressSpace::Memory,
            false,
        );
        add_pci_ranges(
            system_allocator.mmio_allocator(MmioType::High),
            fdt::PciAddressSpace::Memory64,
            pci_boot_fb.is_none(),
        );
        if let Some((fb_gpa, fb_size)) = pci_boot_fb {
            pci_ranges.push(fdt::PciRange {
                space: fdt::PciAddressSpace::Memory64,
                bus_address: fb_gpa,
                cpu_physical_address: fb_gpa,
                size: fb_size,
                prefetchable: true,
            });
        }

        let (bat_control, bat_mmio_base_and_irq) = match bat_type {
            Some(BatteryType::Goldfish) => {
                let bat_irq = AARCH64_BAT_IRQ;

                // a dummy AML buffer. Aarch64 crosvm doesn't use ACPI.
                let mut amls = Vec::new();
                let (control_tube, mmio_base) = arch::sys::linux::add_goldfish_battery(
                    &mut amls,
                    bat_jail,
                    &mmio_bus,
                    irq_chip.as_irq_chip_mut(),
                    bat_irq,
                    Some(AARCH64_BAT_MMIO_ADDR),
                    system_allocator,
                    #[cfg(feature = "swap")]
                    swap_controller,
                )
                .map_err(Error::CreateBatDevices)?;
                (
                    Some(BatControl {
                        type_: BatteryType::Goldfish,
                        control_tube,
                    }),
                    Some((mmio_base, bat_irq)),
                )
            }
            None => (None, None),
        };

        // simplefb memory is mapped via guest_memory_layout() so it goes through
        // the standard hypervisor memory initialisation path.
        // For Gunyah: placed in RAM range, shared via set_user_memory_region + SHM node.
        // A reserved-memory no-map node prevents the kernel from using it as regular RAM.
        if let Some(ref sfb) = components.simplefb {
            let fb_size_aligned = get_simplefb_size(sfb, vm_block, components.swiotlb, vm.get_hypervisor());
            let fb_addr = get_simplefb_addr(sfb, vm_block, components.swiotlb, vm.get_hypervisor());
            let bpp: u32 = match sfb.format.as_str() {
                "a8r8g8b8" | "x8r8g8b8" | "a8b8g8r8" => 4,
                "r8g8b8" => 3,
                "r5g6b5" => 2,
                _ => 4,
            };
            let stride = sfb.width * bpp;
            base::info!(
                "simplefb: {}x{} format={} stride={} size={:#x} guest_addr={:#x}",
                sfb.width,
                sfb.height,
                sfb.format,
                stride,
                fb_size_aligned,
                fb_addr,
            );
        }

        let vmwdt_cfg = fdt::VmWdtConfig {
            base: AARCH64_VMWDT_ADDR,
            size: AARCH64_VMWDT_SIZE,
            clock_hz: VMWDT_DEFAULT_CLOCK_HZ,
            timeout_sec: VMWDT_DEFAULT_TIMEOUT_SEC,
        };

        // GPU pre-alloc pool: a first-class GpuPool guest_mem region (swiotlb-style: appended
        // after RAM in guest_memory_layout, SHARE-blessed + hugepage-prepared by GunyahVm::new
        // before GH_VM_START). Here we only (a) hand its memfd view to the gfxstream renderer via
        // env (GFXSTREAM_POOL_*; the region is a slice of the guest_mem memfd, so both fd and byte
        // offset are exported) and (b) collect the (gpa, size) for the no-map reserved-memory node
        // (gpu_resv) that the Gunyah RM matches by `reg` to bless the range. In gfxstream pre-alloc
        // mode the host-visible blobs sub-allocate from this pool (no runtime SHARE); without
        // NCTX_GFX_POOL_MB they ride the transparent runtime_share/guest-accept path instead (no
        // pool region emitted).
        let mut gpu_guest_resv: Option<(u64, u64, u64, u64)> = None;
        // (base, size, pre_alloc, step) for the growable test pool, read back off the region so
        // the DT node and the region cannot disagree about what the guest was promised.
        let test_pool_resv: Vec<(u64, u64, u64, u64)> = {
            let mut found = Vec::new();
            for region in vm.get_memory().regions() {
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::DynamicTestPool {
                    let size = region.size as u64;
                    found.push((
                        region.guest_addr.offset(),
                        size,
                        region.options.boot_share_len(size),
                        region.options.step_size,
                    ));
                }
            }
            found
        };
        // The handoff page, read back off the layout like every other region the tree describes.
        let shim_handoff_resv: Option<(u64, u64)> = mem
            .regions()
            .find(|r| r.options.purpose == MemoryRegionPurpose::ShimHandoff)
            .map(|r| (r.guest_addr.offset(), r.size as u64));
        let mut drm2kgsl_resv: Option<(u64, u64)> = None;
        let mut venus_resv: Option<(u64, u64)> = None;
        // The virtio-media pools: only (gpa, size), for the two reserved-memory nodes. Neither
        // gets env vars. The host pool's consumer is the media device, which is built here in the
        // VMM (or exec'd from here as a vhost-user helper) and takes the region itself through
        // `vm_memory::MediaPoolHandle::from_guest_memory` -- the env-var handoff exists for the
        // renderer, which is forked before any of this runs and cannot be handed a descriptor.
        // The guest pool has no host-side consumer at all: the guest driver owns it and the host
        // meets it as ordinary guest addresses in a scatter-gather list.
        let mut media_resv: Option<(u64, u64)> = None;
        let mut media_guest_resv: Option<(u64, u64)> = None;
        let gpu_resv: Option<(u64, u64)> = {
            let mut found = None;
            for region in vm.get_memory().regions() {
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::GpuPool {
                    let fd = region.shm.as_raw_descriptor();
                    let gpa = region.guest_addr.offset();
                    // gfxstream consumer (host-visible sub-allocator, when in gfx pre-alloc mode).
                    std::env::set_var("GFXSTREAM_POOL_FD", fd.to_string());
                    std::env::set_var(
                        "GFXSTREAM_POOL_FD_OFFSET",
                        region.shm_offset.to_string(),
                    );
                    std::env::set_var("GFXSTREAM_POOL_GPA", format!("{:#x}", gpa));
                    std::env::set_var(
                        "GFXSTREAM_POOL_SIZE",
                        (region.size as u64).to_string(),
                    );
                    base::warn!(
                        "GPU-POOL: GpuPool region gpa={:#x} size={:#x} fd={} off={:#x} \
                         (blessed by GunyahVm::new)",
                        gpa,
                        region.size,
                        fd,
                        region.shm_offset,
                    );
                    found = Some((gpa, region.size as u64));
                }
                // Guest-alloc pool: only collect its (gpa, size) for the `gpu_guest`
                // no-map node. The host gfxstream HostVisiblePool must NOT see it (no
                // GFXSTREAM_POOL_* env); the guest driver finds it via that DT node and owns the
                // allocator. The host resolves guest-blob mem-entries into it via get_slice_at_addr.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::GpuPoolGuest {
                    let gpa = region.guest_addr.offset();
                    let size = region.size as u64;
                    base::warn!(
                        "GPU-POOL: GpuPoolGuest region gpa={:#x} size={:#x} prealloc={:#x} step={:#x} (blessed, guest-owned)",
                        gpa,
                        size,
                        region.options.boot_share_len(size),
                        region.options.step_size,
                    );
                    gpu_guest_resv = Some((
                        gpa,
                        size,
                        region.options.boot_share_len(size),
                        region.options.step_size,
                    ));
                }
                // drm2kgsl arena: hand virglrenderer's drm2kgsl backend the memfd view. It lives in this
                // process, so the host VA crosvm already mapped is directly usable and saves the
                // backend a second mapping of the same pages; the fd + offset are exported too so
                // it can build per-BO udmabuf windows over the arena.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::Drm2KgslPool {
                    let fd = region.shm.as_raw_descriptor();
                    let gpa = region.guest_addr.offset();
                    std::env::set_var("CROSVM_DRM2KGSL_ARENA_FD", fd.to_string());
                    std::env::set_var(
                        "CROSVM_DRM2KGSL_ARENA_FD_OFFSET",
                        region.shm_offset.to_string(),
                    );
                    std::env::set_var(
                        "CROSVM_DRM2KGSL_ARENA_HOST_VA",
                        (region.host_addr as u64).to_string(),
                    );
                    std::env::set_var("CROSVM_DRM2KGSL_ARENA_GPA", format!("{:#x}", gpa));
                    std::env::set_var("CROSVM_DRM2KGSL_ARENA_SIZE", (region.size as u64).to_string());
                    base::warn!(
                        "GPU-POOL: Drm2KgslPool region gpa={:#x} size={:#x} fd={} off={:#x} \
                         hva={:#x} (blessed by GunyahVm::new)",
                        gpa,
                        region.size,
                        fd,
                        region.shm_offset,
                        region.host_addr,
                    );
                    drm2kgsl_resv = Some((gpa, region.size as u64));
                }
                // venus transport pool (pool merge, landed): hand vkr the memfd view it
                // sub-allocates blob_id==0 shmems from, and announce `venus_host` so the guest
                // maps those ring/CS/reply blobs by pool-relative offset (no runtime SHARE).
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::VenusPool {
                    let fd = region.shm.as_raw_descriptor();
                    let gpa = region.guest_addr.offset();
                    std::env::set_var("VENUS_POOL_FD", fd.to_string());
                    std::env::set_var("VENUS_POOL_FD_OFFSET", region.shm_offset.to_string());
                    std::env::set_var(
                        "VENUS_POOL_HOST_VA",
                        (region.host_addr as u64).to_string(),
                    );
                    std::env::set_var("VENUS_POOL_GPA", format!("{:#x}", gpa));
                    std::env::set_var("VENUS_POOL_SIZE", (region.size as u64).to_string());
                    base::warn!(
                        "GPU-POOL: VenusPool region gpa={:#x} size={:#x} fd={} off={:#x}                          (blessed by GunyahVm::new)",
                        gpa,
                        region.size,
                        fd,
                        region.shm_offset,
                    );
                    venus_resv = Some((gpa, region.size as u64));
                }
                // virtio-media host pool. Logged with the same shape as the pools above -- a
                // missing pool and a pool that was never blessed look identical from the guest,
                // and this line is what tells the two apart in a boot log -- but deliberately
                // exported through no env at all: see the declaration of `media_resv`.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::MediaPool {
                    let gpa = region.guest_addr.offset();
                    base::warn!(
                        "MEDIA-POOL: MediaPool region gpa={:#x} size={:#x} fd={} off={:#x} \
                         hva={:#x} (blessed by GunyahVm::new)",
                        gpa,
                        region.size,
                        region.shm.as_raw_descriptor(),
                        region.shm_offset,
                        region.host_addr,
                    );
                    media_resv = Some((gpa, region.size as u64));
                }
                // virtio-media guest pool: the `media_guest` node and nothing else, exactly like
                // GpuPoolGuest. The guest driver finds it by name and owns the allocator.
                #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
                if region.options.purpose == vm_memory::MemoryRegionPurpose::MediaPoolGuest {
                    let gpa = region.guest_addr.offset();
                    base::warn!(
                        "MEDIA-POOL: MediaPoolGuest region gpa={:#x} size={:#x} \
                         (blessed, guest-owned)",
                        gpa,
                        region.size,
                    );
                    media_guest_resv = Some((gpa, region.size as u64));
                }
            }
            found
        };

        // --mbi-spis: MSI/MSI-X for PCI devices on GIC MBI SPIs. Their lines are registered now,
        // before the hypervisor's part of the tree is written, as Gunyah wants; from here on, an
        // edge event the irq chip is given is an MSI vector it relays to one of them.
        let mbi = if components.mbi_spis > 0 {
            let base_spi = devices::AARCH64_GIC_NR_SPIS;
            for spi in base_spi..base_spi + components.mbi_spis {
                if !system_allocator.reserve_irq(spi) {
                    return Err(Error::AllocateIrq);
                }
            }
            let spis = irq_chip
                .enable_mbi(
                    base_spi,
                    components.mbi_spis,
                    AARCH64_MBI_FRAME_ADDR + devices::MBI_SETSPI_NS,
                )
                .map_err(Error::EnableMbi)?;
            let base_intid = 32 + base_spi;
            mmio_bus
                .insert(
                    Arc::new(Mutex::new(devices::MbiFrame::new(base_intid, spis))),
                    AARCH64_MBI_FRAME_ADDR,
                    AARCH64_MBI_FRAME_SIZE,
                )
                .map_err(Error::RegisterMbiFrame)?;
            base::info!(
                "MBI: INTID {}..{} doorbell {:#x}",
                base_intid,
                base_intid + components.mbi_spis - 1,
                AARCH64_MBI_FRAME_ADDR + devices::MBI_SETSPI_NS
            );
            Some((base_intid, components.mbi_spis, AARCH64_MBI_FRAME_ADDR))
        } else {
            None
        };

        // GenieZone's GICv2m MSI frame: only when there is an MBI doorbell and the hypervisor
        // is GZVM (Gunyah keeps msi-parent on the GIC node and its existing mbi-ranges path).
        let gicv2m = mbi.is_some() && matches!(vm.hypervisor_kind(), HypervisorKind::Geniezone);

        // The tree has a smaller slot in a pseudo-unprotected VM: it shares a 2 MiB lent region
        // with the shim instead of sitting in 2 MiB of its own at the top of RAM.
        let fdt_max_size = if shares_guest_ram {
            AARCH64_SHIM_FDT_MAX_SIZE
        } else {
            AARCH64_FDT_MAX_SIZE
        };
        fdt::create_fdt(
            fdt_max_size as usize,
            &mem,
            pci_irqs,
            pci_cfg,
            &pci_ranges,
            dev_resources,
            vcpu_count as u32,
            &|n| get_vcpu_mpidr_aff(&vcpus, n),
            components.cpu_clusters,
            components.cpu_capacity,
            components.cpu_frequencies,
            fdt_address,
            cmdline
                .as_str_with_max_len(AARCH64_CMDLINE_MAX_SIZE - 1)
                .map_err(Error::Cmdline)?,
            payload.address_range(),
            initrd,
            components.android_fstab,
            irq_chip.get_vgic_version() == DeviceKind::ArmVgicV3,
            use_pmu,
            psci_version,
            swiotlb_fdt,
            gpu_resv,
            gpu_guest_resv,
            venus_resv,
            media_resv,
            media_guest_resv,
            test_pool_resv,
            shim_handoff_resv,
            tpm_crb_enabled,
            drm2kgsl_resv,
            bat_mmio_base_and_irq,
            vmwdt_cfg,
            components.simplefb.as_ref().map(|sfb| {
                let stride = arch::simplefb_stride(sfb.width, &sfb.format);
                let fb_addr = get_simplefb_addr(sfb, vm_block, components.swiotlb, vm.get_hypervisor());
                let fb_alloc = get_simplefb_size(sfb, vm_block, components.swiotlb, vm.get_hypervisor());
                fdt::SimplefbDtConfig {
                    addr: fb_addr,
                    size: fb_alloc,
                    pci_bar: boot_framebuffer_bar,
                    width: sfb.width,
                    height: sfb.height,
                    stride,
                    format: sfb.format.clone(),
                }
            }),
            dump_device_tree_blob,
            &|writer, phandles| vm.create_fdt(writer, phandles),
            components.dynamic_power_coefficient,
            device_tree_overlays,
            &serial_devices,
            components.virt_cpufreq_v2,
            matches!(vm.hypervisor_kind(), HypervisorKind::Kvm),
            &components.smbios,
            pflash_cfg,
            sbsa_uart_cfg,
            &virtio_mmio_fdt,
            mbi,
            gicv2m,
        )
        .map_err(Error::CreateFdt)?;

        // The shim, and the entry point that goes with it.
        //
        // In a pseudo-unprotected VM the hypervisor does not start the payload: it starts the
        // shim, at the base of the lent region, because the payload's memory does not exist yet.
        // The shim is copied in here and its header patched with the two addresses only the host
        // knows -- where the payload is, and where the page they talk through is -- since after
        // this the region is lent and the host cannot write to it again.
        let entry = if shares_guest_ram {
            let handoff_addr = handoff_addr.unwrap_or(GuestAddress(0));
            load_shim(
                &mem,
                GuestAddress(AARCH64_PHYS_MEM_START),
                payload.entry(),
                handoff_addr,
                // DROIDVM_SHIM_PROBE_EXEC (diagnostic): have the shim execute two instructions
                // out of the window before handing over. It is the only place the question can
                // be asked -- the MMU is off there, so a fault is stage 2 and nothing else -- and
                // it is off by default because a VM that dies proving a point is still a VM that
                // died.
                std::env::var_os("DROIDVM_SHIM_PROBE_EXEC").is_some_and(|v| v != "0"),
            )?;
            if handoff_addr.offset() != 0 {
                init_handoff(&mem, handoff_addr)?;
            }
            GuestAddress(AARCH64_PHYS_MEM_START)
        } else {
            payload.entry()
        };

        vm.init_arch(entry, fdt_address, fdt_max_size.try_into().unwrap())
        .map_err(Error::InitVmError)?;

        let vm_request_tubes = vec![vmwdt_host_tube, vcpufreq_host_tube];

        Ok(RunnableLinuxVm {
            vm,
            vcpu_count,
            vcpus: Some(vcpus),
            vcpu_init,
            vcpu_affinity: components.vcpu_affinity,
            no_smt: components.no_smt,
            irq_chip: irq_chip.try_box_clone().map_err(Error::CloneIrqChip)?,
            io_bus,
            mmio_bus,
            pid_debug_label_map,
            suspend_tube: (suspend_tube_send, suspend_tube_recv),
            rt_cpus: components.rt_cpus,
            delay_rt: components.delay_rt,
            bat_control,
            simplefb_shm: None,
            pm: Some(pm),
            resume_notify_devices: Vec::new(),
            root_config: pci_root,
            platform_devices,
            hotplug_bus: BTreeMap::new(),
            devices_thread: None,
            vm_request_tubes,
        })
    }

    fn configure_vcpu<V: Vm>(
        _vm: &V,
        _hypervisor: &dyn Hypervisor,
        _irq_chip: &mut dyn IrqChipAArch64,
        vcpu: &mut dyn VcpuAArch64,
        vcpu_init: VcpuInitAArch64,
        _vcpu_id: usize,
        _num_cpus: usize,
        _cpu_config: Option<CpuConfigAArch64>,
    ) -> std::result::Result<(), Self::Error> {
        for (reg, value) in vcpu_init.regs.iter() {
            vcpu.set_one_reg(*reg, *value).map_err(Error::SetReg)?;
        }
        Ok(())
    }

    fn register_pci_device<V: VmAArch64, Vcpu: VcpuAArch64>(
        _linux: &mut RunnableLinuxVm<V, Vcpu>,
        _device: Box<dyn PciDevice>,
        _minijail: Option<Minijail>,
        _resources: &mut SystemAllocator,
        _tube: &mpsc::Sender<PciRootCommand>,
        #[cfg(feature = "swap")] _swap_controller: &mut Option<swap::SwapController>,
    ) -> std::result::Result<PciAddress, Self::Error> {
        // hotplug function isn't verified on AArch64, so set it unsupported here.
        Err(Error::Unsupported)
    }

    fn get_host_cpu_max_freq_khz() -> std::result::Result<BTreeMap<usize, u32>, Self::Error> {
        Ok(Self::collect_for_each_cpu(base::logical_core_max_freq_khz)
            .map_err(Error::CpuFrequencies)?
            .into_iter()
            .enumerate()
            .collect())
    }

    fn get_host_cpu_frequencies_khz() -> std::result::Result<BTreeMap<usize, Vec<u32>>, Self::Error>
    {
        Ok(
            Self::collect_for_each_cpu(base::logical_core_frequencies_khz)
                .map_err(Error::CpuFrequencies)?
                .into_iter()
                .enumerate()
                .collect(),
        )
    }

    // Returns a (cpu_id -> value) map of the DMIPS/MHz capacities of logical cores
    // in the host system.
    fn get_host_cpu_capacity() -> std::result::Result<BTreeMap<usize, u32>, Self::Error> {
        Ok(Self::collect_for_each_cpu(base::logical_core_capacity)
            .map_err(Error::CpuTopology)?
            .into_iter()
            .enumerate()
            .collect())
    }

    // Creates CPU cluster mask for each CPU in the host system.
    fn get_host_cpu_clusters() -> std::result::Result<Vec<CpuSet>, Self::Error> {
        let cluster_ids = Self::collect_for_each_cpu(base::logical_core_cluster_id)
            .map_err(Error::CpuTopology)?;
        let mut unique_clusters: Vec<CpuSet> = cluster_ids
            .iter()
            .map(|&vcpu_cluster_id| {
                cluster_ids
                    .iter()
                    .enumerate()
                    .filter(|(_, &cpu_cluster_id)| vcpu_cluster_id == cpu_cluster_id)
                    .map(|(cpu_id, _)| cpu_id)
                    .collect()
            })
            .collect();
        unique_clusters.sort_unstable();
        unique_clusters.dedup();
        Ok(unique_clusters)
    }
}

#[cfg(feature = "gdb")]
impl<T: VcpuAArch64> arch::GdbOps<T> for AArch64 {
    type Error = Error;

    fn read_memory(
        _vcpu: &T,
        guest_mem: &GuestMemory,
        vaddr: GuestAddress,
        len: usize,
    ) -> Result<Vec<u8>> {
        let mut buf = vec![0; len];

        guest_mem
            .read_exact_at_addr(&mut buf, vaddr)
            .map_err(Error::ReadGuestMemory)?;

        Ok(buf)
    }

    fn write_memory(
        _vcpu: &T,
        guest_mem: &GuestMemory,
        vaddr: GuestAddress,
        buf: &[u8],
    ) -> Result<()> {
        guest_mem
            .write_all_at_addr(buf, vaddr)
            .map_err(Error::WriteGuestMemory)
    }

    fn read_registers(vcpu: &T) -> Result<<GdbArch as Arch>::Registers> {
        let mut regs: <GdbArch as Arch>::Registers = Default::default();
        assert!(
            regs.x.len() == 31,
            "unexpected number of Xn general purpose registers"
        );
        for (i, reg) in regs.x.iter_mut().enumerate() {
            let n = u8::try_from(i).expect("invalid Xn general purpose register index");
            *reg = vcpu
                .get_one_reg(VcpuRegAArch64::X(n))
                .map_err(Error::ReadReg)?;
        }
        regs.sp = vcpu
            .get_one_reg(VcpuRegAArch64::Sp)
            .map_err(Error::ReadReg)?;
        regs.pc = vcpu
            .get_one_reg(VcpuRegAArch64::Pc)
            .map_err(Error::ReadReg)?;
        // hypervisor API gives a 64-bit value for Pstate, but GDB wants a 32-bit "CPSR".
        regs.cpsr = vcpu
            .get_one_reg(VcpuRegAArch64::Pstate)
            .map_err(Error::ReadReg)? as u32;
        for (i, reg) in regs.v.iter_mut().enumerate() {
            let n = u8::try_from(i).expect("invalid Vn general purpose register index");
            *reg = vcpu.get_vector_reg(n).map_err(Error::ReadReg)?;
        }
        regs.fpcr = vcpu
            .get_one_reg(VcpuRegAArch64::System(AArch64SysRegId::FPCR))
            .map_err(Error::ReadReg)? as u32;
        regs.fpsr = vcpu
            .get_one_reg(VcpuRegAArch64::System(AArch64SysRegId::FPSR))
            .map_err(Error::ReadReg)? as u32;

        Ok(regs)
    }

    fn write_registers(vcpu: &T, regs: &<GdbArch as Arch>::Registers) -> Result<()> {
        assert!(
            regs.x.len() == 31,
            "unexpected number of Xn general purpose registers"
        );
        for (i, reg) in regs.x.iter().enumerate() {
            let n = u8::try_from(i).expect("invalid Xn general purpose register index");
            vcpu.set_one_reg(VcpuRegAArch64::X(n), *reg)
                .map_err(Error::WriteReg)?;
        }
        vcpu.set_one_reg(VcpuRegAArch64::Sp, regs.sp)
            .map_err(Error::WriteReg)?;
        vcpu.set_one_reg(VcpuRegAArch64::Pc, regs.pc)
            .map_err(Error::WriteReg)?;
        // GDB gives a 32-bit value for "CPSR", but hypervisor API wants a 64-bit Pstate.
        let pstate = vcpu
            .get_one_reg(VcpuRegAArch64::Pstate)
            .map_err(Error::ReadReg)?;
        let pstate = (pstate & 0xffff_ffff_0000_0000) | (regs.cpsr as u64);
        vcpu.set_one_reg(VcpuRegAArch64::Pstate, pstate)
            .map_err(Error::WriteReg)?;
        for (i, reg) in regs.v.iter().enumerate() {
            let n = u8::try_from(i).expect("invalid Vn general purpose register index");
            vcpu.set_vector_reg(n, *reg).map_err(Error::WriteReg)?;
        }
        vcpu.set_one_reg(
            VcpuRegAArch64::System(AArch64SysRegId::FPCR),
            u64::from(regs.fpcr),
        )
        .map_err(Error::WriteReg)?;
        vcpu.set_one_reg(
            VcpuRegAArch64::System(AArch64SysRegId::FPSR),
            u64::from(regs.fpsr),
        )
        .map_err(Error::WriteReg)?;

        Ok(())
    }

    fn read_register(vcpu: &T, reg_id: <GdbArch as Arch>::RegId) -> Result<Vec<u8>> {
        let result = match reg_id {
            AArch64RegId::X(n) => vcpu
                .get_one_reg(VcpuRegAArch64::X(n))
                .map(|v| v.to_ne_bytes().to_vec()),
            AArch64RegId::Sp => vcpu
                .get_one_reg(VcpuRegAArch64::Sp)
                .map(|v| v.to_ne_bytes().to_vec()),
            AArch64RegId::Pc => vcpu
                .get_one_reg(VcpuRegAArch64::Pc)
                .map(|v| v.to_ne_bytes().to_vec()),
            AArch64RegId::Pstate => vcpu
                .get_one_reg(VcpuRegAArch64::Pstate)
                .map(|v| (v as u32).to_ne_bytes().to_vec()),
            AArch64RegId::V(n) => vcpu.get_vector_reg(n).map(|v| v.to_ne_bytes().to_vec()),
            AArch64RegId::System(op) => vcpu
                .get_one_reg(VcpuRegAArch64::System(AArch64SysRegId::from_encoded(op)))
                .map(|v| v.to_ne_bytes().to_vec()),
            _ => {
                base::error!("Unexpected AArch64RegId: {:?}", reg_id);
                Err(base::Error::new(libc::EINVAL))
            }
        };

        match result {
            Ok(bytes) => Ok(bytes),
            // ENOENT is returned when KVM is aware of the register but it is unavailable
            Err(e) if e.errno() == libc::ENOENT => Ok(Vec::new()),
            Err(e) => Err(Error::ReadReg(e)),
        }
    }

    fn write_register(vcpu: &T, reg_id: <GdbArch as Arch>::RegId, data: &[u8]) -> Result<()> {
        fn try_into_u32(data: &[u8]) -> Result<u32> {
            let s = data
                .get(..4)
                .ok_or(Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            let a = s
                .try_into()
                .map_err(|_| Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            Ok(u32::from_ne_bytes(a))
        }

        fn try_into_u64(data: &[u8]) -> Result<u64> {
            let s = data
                .get(..8)
                .ok_or(Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            let a = s
                .try_into()
                .map_err(|_| Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            Ok(u64::from_ne_bytes(a))
        }

        fn try_into_u128(data: &[u8]) -> Result<u128> {
            let s = data
                .get(..16)
                .ok_or(Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            let a = s
                .try_into()
                .map_err(|_| Error::WriteReg(base::Error::new(libc::EINVAL)))?;
            Ok(u128::from_ne_bytes(a))
        }

        match reg_id {
            AArch64RegId::X(n) => vcpu.set_one_reg(VcpuRegAArch64::X(n), try_into_u64(data)?),
            AArch64RegId::Sp => vcpu.set_one_reg(VcpuRegAArch64::Sp, try_into_u64(data)?),
            AArch64RegId::Pc => vcpu.set_one_reg(VcpuRegAArch64::Pc, try_into_u64(data)?),
            AArch64RegId::Pstate => {
                vcpu.set_one_reg(VcpuRegAArch64::Pstate, u64::from(try_into_u32(data)?))
            }
            AArch64RegId::V(n) => vcpu.set_vector_reg(n, try_into_u128(data)?),
            AArch64RegId::System(op) => vcpu.set_one_reg(
                VcpuRegAArch64::System(AArch64SysRegId::from_encoded(op)),
                try_into_u64(data)?,
            ),
            _ => {
                base::error!("Unexpected AArch64RegId: {:?}", reg_id);
                Err(base::Error::new(libc::EINVAL))
            }
        }
        .map_err(Error::WriteReg)
    }

    fn enable_singlestep(vcpu: &T) -> Result<()> {
        const SINGLE_STEP: bool = true;
        vcpu.set_guest_debug(&[], SINGLE_STEP)
            .map_err(Error::EnableSinglestep)
    }

    fn get_max_hw_breakpoints(vcpu: &T) -> Result<usize> {
        vcpu.get_max_hw_bps().map_err(Error::GetMaxHwBreakPoint)
    }

    fn set_hw_breakpoints(vcpu: &T, breakpoints: &[GuestAddress]) -> Result<()> {
        const SINGLE_STEP: bool = false;
        vcpu.set_guest_debug(breakpoints, SINGLE_STEP)
            .map_err(Error::SetHwBreakpoint)
    }
}

impl AArch64 {
    /// This returns a base part of the kernel command for this architecture
    fn get_base_linux_cmdline() -> kernel_cmdline::Cmdline {
        let mut cmdline = kernel_cmdline::Cmdline::new();
        cmdline.insert_str("panic=-1").unwrap();
        cmdline
    }

    fn setup_pflash(
        pflash_image: File,
        block_size: u32,
        mmio_bus: &Bus,
    ) -> Result<fdt::PflashDtConfig> {
        let size = pflash_image.metadata().map_err(Error::PflashIo)?.len();
        if size == 0 {
            return Err(Error::PflashEmpty);
        }
        if size > AARCH64_PFLASH_MAX_SIZE {
            return Err(Error::PflashTooLarge(size, AARCH64_PFLASH_MAX_SIZE));
        }

        let pflash = Pflash::new(Box::new(pflash_image), block_size)
            .map_err(Error::PflashSetup)?;
        let base = AARCH64_PFLASH_BASE;

        mmio_bus
            .insert(Arc::new(Mutex::new(pflash)), base, size)
            .map_err(Error::RegisterPflash)?;

        Ok(fdt::PflashDtConfig {
            base,
            size,
            block_size,
        })
    }

    /// This adds any early platform devices for this architecture.
    ///
    /// # Arguments
    ///
    /// * `irq_chip` - The IRQ chip to add irqs to.
    /// * `bus` - The bus to add devices to.
    /// * `vcpu_count` - The number of virtual CPUs for this guest VM
    /// * `vm_evt_wrtube` - The notification channel
    fn add_arch_devs(
        irq_chip: &mut dyn IrqChip,
        bus: &Bus,
        vcpu_count: usize,
        vm_evt_wrtube: &SendTube,
        vmwdt_request_tube: Tube,
        tpm_crb_cfg: Option<(Option<(GuestMemory, GuestAddress)>, std::path::PathBuf)>,
    ) -> Result<Arc<Mutex<devices::pl061::Pl061>>> {
        let rtc_evt = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
        let rtc = devices::pl030::Pl030::new(rtc_evt.try_clone().map_err(Error::CloneEvent)?);
        irq_chip
            .register_edge_irq_event(AARCH64_RTC_IRQ, &rtc_evt, IrqEventSource::from_device(&rtc))
            .map_err(Error::RegisterIrqfd)?;

        bus.insert(
            Arc::new(Mutex::new(rtc)),
            AARCH64_RTC_ADDR,
            AARCH64_RTC_SIZE,
        )
        .expect("failed to add rtc device");

        let vmwdt_evt = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
        let vm_wdt = devices::vmwdt::Vmwdt::new(
            vcpu_count,
            vm_evt_wrtube.try_clone().unwrap(),
            vmwdt_evt.try_clone().map_err(Error::CloneEvent)?,
            vmwdt_request_tube,
        )
        .map_err(Error::CreateVmwdtDevice)?;
        irq_chip
            .register_edge_irq_event(
                AARCH64_VMWDT_IRQ,
                &vmwdt_evt,
                IrqEventSource::from_device(&vm_wdt),
            )
            .map_err(Error::RegisterIrqfd)?;

        bus.insert(
            Arc::new(Mutex::new(vm_wdt)),
            AARCH64_VMWDT_ADDR,
            AARCH64_VMWDT_SIZE,
        )
        .expect("failed to add vmwdt device");

        // PmReset: ACPI reduced-hardware power controller (power-off + reset).
        // Purely MMIO-triggered, so it needs no IRQ. Backs the FADT registers
        // the edk2 ArmFadtGenerator advertises; without it Windows-on-ARM (no
        // PSCI) cannot shut down or reboot the guest.
        let pmreset = devices::PmReset::new(vm_evt_wrtube.try_clone().unwrap());
        bus.insert(
            Arc::new(Mutex::new(pmreset)),
            AARCH64_PMRESET_ADDR,
            AARCH64_PMRESET_SIZE,
        )
        .expect("failed to add pmreset device");

        // TPM 2.0 CRB MMIO / Start Method 8 shared-RAM doorbell device (enabled only when
        // `--tpm2-state-path <PATH>` is passed; backed on Android arm64 by embedded libtpms when
        // compiled with `--features tpm2_crb`).
        if let Some((tpm_shared_buf, state_path)) = tpm_crb_cfg {
            let tpm_crb = devices::TpmCrb::new(AARCH64_TPM_CRB_ADDR, tpm_shared_buf, state_path);
            bus.insert(
                Arc::new(Mutex::new(tpm_crb)),
                AARCH64_TPM_CRB_ADDR,
                AARCH64_TPM_CRB_SIZE,
            )
            .expect("failed to add tpm-crb device");
        }

        // PL061 GPIO controller, used to deliver power/sleep button events to the
        // guest's gpio-keys driver (aarch64 has no ACPI power management block).
        // Uses an edge irqfd like the RTC and vmwdt; the Gunyah irqchip does not
        // properly support level irqfds.
        let gpio_evt = devices::IrqEdgeEvent::new().map_err(Error::CreateEvent)?;
        let gpio = devices::pl061::Pl061::new(gpio_evt.try_clone().map_err(Error::CloneEvent)?)
            .map_err(Error::CreatePl061Device)?;
        let gpio = Arc::new(Mutex::new(gpio));
        irq_chip
            .register_edge_irq_event(
                AARCH64_GPIO_IRQ,
                &gpio_evt,
                IrqEventSource::from_device(&*gpio.lock()),
            )
            .map_err(Error::RegisterIrqfd)?;
        bus.insert(gpio.clone(), AARCH64_GPIO_ADDR, AARCH64_GPIO_SIZE)
            .expect("failed to add gpio device");

        Ok(gpio)
    }

    /// Get ARM-specific features for vcpu with index `vcpu_id`.
    ///
    /// # Arguments
    ///
    /// * `vcpu_id` - The VM's index for `vcpu`.
    /// * `use_pmu` - Should `vcpu` be configured to use the Performance Monitor Unit.
    fn vcpu_features(
        vcpu_id: usize,
        use_pmu: bool,
        boot_cpu: usize,
        sve: SveConfig,
    ) -> Vec<VcpuFeature> {
        let mut features = vec![VcpuFeature::PsciV0_2];
        if use_pmu {
            features.push(VcpuFeature::PmuV3);
        }
        // Non-boot cpus are powered off initially
        if vcpu_id != boot_cpu {
            features.push(VcpuFeature::PowerOff);
        }
        if sve.enable {
            features.push(VcpuFeature::Sve);
        }

        features
    }

    /// Get initial register state for vcpu with index `vcpu_id`.
    ///
    /// # Arguments
    ///
    /// * `vcpu_id` - The VM's index for `vcpu`.
    fn vcpu_init(
        vcpu_id: usize,
        payload: &PayloadType,
        fdt_address: GuestAddress,
        protection_type: ProtectionType,
        boot_cpu: usize,
    ) -> VcpuInitAArch64 {
        let mut regs: BTreeMap<VcpuRegAArch64, u64> = Default::default();

        // All interrupts masked
        let pstate = PSR_D_BIT | PSR_A_BIT | PSR_I_BIT | PSR_F_BIT | PSR_MODE_EL1H;
        regs.insert(VcpuRegAArch64::Pstate, pstate);

        // Other cpus are powered off initially
        if vcpu_id == boot_cpu {
            let entry_addr = if protection_type.needs_firmware_loaded() {
                Some(AARCH64_PROTECTED_VM_FW_START)
            } else if protection_type.runs_firmware() {
                None // Initial PC value is set by the hypervisor
            } else {
                Some(payload.entry().offset())
            };

            /* PC -- entry point */
            if let Some(entry) = entry_addr {
                regs.insert(VcpuRegAArch64::Pc, entry);
            }

            /* X0 -- fdt address */
            regs.insert(VcpuRegAArch64::X(0), fdt_address.offset());

            if protection_type.runs_firmware() {
                /* X1 -- payload entry point */
                regs.insert(VcpuRegAArch64::X(1), payload.entry().offset());

                /* X2 -- image size */
                regs.insert(VcpuRegAArch64::X(2), payload.size());
            }
        }

        VcpuInitAArch64 { regs }
    }

    fn collect_for_each_cpu<F, T>(func: F) -> std::result::Result<Vec<T>, base::Error>
    where
        F: Fn(usize) -> std::result::Result<T, base::Error>,
    {
        (0..base::number_of_logical_cores()?).map(func).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `pool_specs()` lays the pools out in list order, and list order is guest-physical order.
    ///
    /// The media pools go in after the four that were there before and before the test pools, so
    /// the layout reads gfx / gpu_guest / drm2kgsl / venus / media_host / media_guest / test.
    /// That is not cosmetic: the growable pools' `pool_id` is handed to the guest in device-tree
    /// call order and looked up on the host by address rank, and the two agree only while a
    /// pool's position in this list matches its position in `create_fdt` (see `fdt.rs`). Both
    /// media pools are non-growable, so they take no `pool_id` -- but they sit between the one
    /// growable pool that exists and the test pools, which is exactly where inserting them in the
    /// wrong place would have moved the test pools' ids without changing a single test.
    ///
    /// This is the only test in this module that touches the environment, deliberately:
    /// `pool_specs()` reads process-global state, and two tests setting it would race.
    #[test]
    fn pool_specs_orders_the_media_pools_after_the_gpu_pools() {
        for (var, mb) in [
            ("NCTX_GFX_POOL_MB", "16"),
            ("NCTX_GFX_GUEST_POOL_MB", "32"),
            ("NCTX_DRM2KGSL_POOL_MB", "8"),
            ("NCTX_VENUS_POOL_MB", "8"),
            ("NCTX_MEDIA_POOL_MB", "256"),
            ("NCTX_MEDIA_GUEST_POOL_MB", "128"),
            ("DROIDVM_TEST_POOL_MB", "4"),
        ] {
            std::env::set_var(var, mb);
        }

        let specs = pool_specs();
        let names: Vec<&str> = specs.iter().map(|p| p.name).collect();
        assert_eq!(
            names,
            vec![
                "gfx_host",
                "gpu_guest",
                "drm2kgsl_host",
                "venus_host",
                "media_host",
                "media_guest",
                "test",
            ]
        );

        let media_host = specs.iter().find(|p| p.name == "media_host").unwrap();
        assert_eq!(media_host.purpose, MemoryRegionPurpose::MediaPool);
        assert_eq!(media_host.size, 256 << 20);
        // Fully pre-shared: a non-growable pool must have prealloc == size, or the difference is
        // memory the guest was told about and could never obtain (reads there return zeros).
        assert_eq!(media_host.prealloc, media_host.size);
        assert_eq!(media_host.step, 0);
        // Host-owned, so it comes out of `--mem` like the other three host pools.
        assert!(media_host.consume_system_mem);

        let media_guest = specs.iter().find(|p| p.name == "media_guest").unwrap();
        assert_eq!(media_guest.purpose, MemoryRegionPurpose::MediaPoolGuest);
        assert_eq!(media_guest.size, 128 << 20);
        assert_eq!(media_guest.prealloc, media_guest.size);
        assert_eq!(media_guest.step, 0);
        // Guest-owned, so it is additive to `--mem`, like gpu_guest.
        assert!(!media_guest.consume_system_mem);

        // The host pool is inside `--mem`; the guest pool is not. Rounded to the 2 MiB folio the
        // share path backs a pool in, which both of these already are.
        let expected_host_bytes = (16 + 8 + 8 + 256) << 20;
        assert_eq!(sys_ram_pool_bytes(), expected_host_bytes);

        // A pool whose knob is absent is not created at all.
        for var in [
            "NCTX_MEDIA_POOL_MB",
            "NCTX_MEDIA_GUEST_POOL_MB",
            "NCTX_GFX_POOL_MB",
            "NCTX_GFX_GUEST_POOL_MB",
            "NCTX_DRM2KGSL_POOL_MB",
            "NCTX_VENUS_POOL_MB",
            "DROIDVM_TEST_POOL_MB",
        ] {
            std::env::remove_var(var);
        }
        assert!(pool_specs().is_empty());
        assert_eq!(sys_ram_pool_bytes(), 0);
    }

    #[test]
    fn vcpu_init_unprotected_kernel() {
        let payload = PayloadType::Kernel(LoadedKernel {
            address_range: AddressRange::from_start_and_size(0x8080_0000, 0x1000).unwrap(),
            size: 0x1000,
            entry: GuestAddress(0x8080_0000),
        });
        assert_eq!(
            payload.address_range(),
            AddressRange {
                start: 0x8080_0000,
                end: 0x8080_0fff
            }
        );
        let fdt_address = GuestAddress(0x1234);
        let prot = ProtectionType::Unprotected;

        let vcpu_init = AArch64::vcpu_init(0, &payload, fdt_address, prot, 0);

        // PC: kernel image entry point
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::Pc), Some(&0x8080_0000));

        // X0: fdt_offset
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::X(0)), Some(&0x1234));
    }

    #[test]
    fn vcpu_init_unprotected_bios() {
        let payload = PayloadType::Bios {
            entry: GuestAddress(0x8020_0000),
            image_size: 0x1000,
        };
        assert_eq!(
            payload.address_range(),
            AddressRange {
                start: 0x8020_0000,
                end: 0x8020_0fff
            }
        );
        let fdt_address = GuestAddress(0x1234);
        let prot = ProtectionType::Unprotected;

        let vcpu_init = AArch64::vcpu_init(0, &payload, fdt_address, prot, 0);

        // PC: bios image entry point
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::Pc), Some(&0x8020_0000));

        // X0: fdt_offset
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::X(0)), Some(&0x1234));
    }

    /// The GenieZone PCI window clashes with nothing fixed below RAM, and a 256 MiB BAR, the
    /// largest the launcher allows, still finds a place after the small ones.
    #[test]
    fn geniezone_pci_window() {
        const BAR: u64 = 256 << 20;
        let window = AddressRange::from_start_and_size(
            AARCH64_GENIEZONE_PCI_MEM_BASE,
            AARCH64_GENIEZONE_PCI_MEM_SIZE,
        )
        .unwrap();
        let framebuffer_8k =
            AddressRange::from_start_and_size(AARCH64_SIMPLEFB_FIXED_ADDR, 7680 * 4320 * 4)
                .unwrap();
        assert!(!window.overlaps(framebuffer_8k));
        assert!(window.end < AARCH64_PROTECTED_VM_FW_START);

        let mut allocator = AddressAllocator::new(window, Some(0x1000), None).unwrap();
        let small = allocator
            .allocate_with_align(1 << 20, resources::Alloc::Anon(0), "small".to_string(), 1 << 20)
            .unwrap();
        assert_eq!(small, window.start);
        let bar = allocator
            .allocate_with_align(BAR, resources::Alloc::Anon(1), "bar".to_string(), BAR)
            .unwrap();
        assert_eq!(bar % BAR, 0);
        assert!(bar + BAR - 1 <= window.end);
    }

    #[test]
    fn vcpu_init_protected_kernel() {
        let payload = PayloadType::Kernel(LoadedKernel {
            address_range: AddressRange::from_start_and_size(0x8080_0000, 0x1000).unwrap(),
            size: 0x1000,
            entry: GuestAddress(0x8080_0000),
        });
        assert_eq!(
            payload.address_range(),
            AddressRange {
                start: 0x8080_0000,
                end: 0x8080_0fff
            }
        );
        let fdt_address = GuestAddress(0x1234);
        let prot = ProtectionType::Protected;

        let vcpu_init = AArch64::vcpu_init(0, &payload, fdt_address, prot, 0);

        // The hypervisor provides the initial value of PC, so PC should not be present in the
        // vcpu_init register map.
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::Pc), None);

        // X0: fdt_offset
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::X(0)), Some(&0x1234));

        // X1: kernel image entry point
        assert_eq!(
            vcpu_init.regs.get(&VcpuRegAArch64::X(1)),
            Some(&0x8080_0000)
        );

        // X2: image size
        assert_eq!(vcpu_init.regs.get(&VcpuRegAArch64::X(2)), Some(&0x1000));
    }

    struct StubGunyahHypervisor;

    impl Hypervisor for StubGunyahHypervisor {
        fn try_clone(&self) -> base::Result<Self> {
            Ok(StubGunyahHypervisor)
        }

        fn check_capability(&self, cap: HypervisorCap) -> bool {
            matches!(cap, HypervisorCap::StaticSwiotlbAllocationRequired)
        }
    }

    fn test_vm_components(vm_image: VmImage, memory_size: u64) -> VmComponents {
        VmComponents {
            #[cfg(all(target_arch = "x86_64", unix))]
            ac_adapter: false,
            acpi_sdts: Vec::new(),
            android_fstab: None,
            boot_cpu: 0,
            bootorder_fw_cfg_blob: Vec::new(),
            #[cfg(target_arch = "x86_64")]
            break_linux_pci_config_io: false,
            cpu_capacity: BTreeMap::new(),
            cpu_clusters: Vec::new(),
            #[cfg(all(
                any(target_arch = "arm", target_arch = "aarch64"),
                any(target_os = "android", target_os = "linux")
            ))]
            cpu_frequencies: BTreeMap::new(),
            delay_rt: false,
            dynamic_power_coefficient: BTreeMap::new(),
            extra_kernel_params: Vec::new(),
            #[cfg(target_arch = "x86_64")]
            force_s2idle: false,
            fw_cfg_enable: false,
            fw_cfg_parameters: Vec::new(),
            host_cpu_topology: false,
            hugepages: false,
            hv_cfg: hypervisor::Config::default(),
            initrd_image: None,
            itmt: false,
            mbi_spis: 0,
            memory_size,
            no_i8042: false,
            no_rtc: false,
            no_smt: false,
            #[cfg(all(
                any(target_arch = "arm", target_arch = "aarch64"),
                any(target_os = "android", target_os = "linux")
            ))]
            normalized_cpu_ipc_ratios: BTreeMap::new(),
            pci_boot_framebuffer: true,
            pci_config: Default::default(),
            pflash_block_size: 0,
            pflash_image: None,
            pstore: None,
            pvm_fw: None,
            rt_cpus: Default::default(),
            simplefb: None,
            smbios: Default::default(),
            #[cfg(any(target_arch = "arm", target_arch = "aarch64"))]
            sve_config: Default::default(),
            swiotlb: Some(64 << 20),
            tpm2_state_path: None,
            vcpu_affinity: None,
            vcpu_count: 1,
            #[cfg(all(
                any(target_arch = "arm", target_arch = "aarch64"),
                any(target_os = "android", target_os = "linux")
            ))]
            vcpu_domain_paths: BTreeMap::new(),
            #[cfg(all(
                any(target_arch = "arm", target_arch = "aarch64"),
                any(target_os = "android", target_os = "linux")
            ))]
            vcpu_domains: BTreeMap::new(),
            #[cfg(all(
                any(target_arch = "arm", target_arch = "aarch64"),
                any(target_os = "android", target_os = "linux")
            ))]
            virt_cpufreq_v2: false,
            vm_image,
        }
    }

    #[test]
    fn guest_memory_layout_allocates_pci_boot_fb_for_bios() {
        let bios = std::fs::File::open("/dev/null").unwrap();
        let components = test_vm_components(VmImage::Bios(bios), 512 << 20);
        let arch_memory_layout =
            <AArch64 as arch::LinuxArch>::arch_memory_layout(&components).unwrap();
        let regions = <AArch64 as arch::LinuxArch>::guest_memory_layout(
            &components,
            &arch_memory_layout,
            &StubGunyahHypervisor,
        )
        .unwrap();
        let fb = regions
            .iter()
            .find(|(_, _, opts)| opts.purpose == MemoryRegionPurpose::PciBootFramebuffer)
            .expect("VmImage::Bios with pci_boot_framebuffer must allocate PciBootFramebuffer");
        assert_eq!(fb.1, 64 << 20);
        assert!(fb.0.offset() >= (1u64 << 32));
        assert_eq!(fb.0.offset() % (64 << 20), 0);
    }

    #[test]
    fn guest_memory_layout_allocates_pci_boot_fb_for_kernel_loaded_uefi() {
        let firmware = std::fs::File::open("/dev/null").unwrap();
        let components = test_vm_components(VmImage::Kernel(firmware), 4096 << 20);
        let arch_memory_layout =
            <AArch64 as arch::LinuxArch>::arch_memory_layout(&components).unwrap();
        let regions = <AArch64 as arch::LinuxArch>::guest_memory_layout(
            &components,
            &arch_memory_layout,
            &StubGunyahHypervisor,
        )
        .unwrap();
        let fb = regions
            .iter()
            .find(|(_, _, opts)| opts.purpose == MemoryRegionPurpose::PciBootFramebuffer)
            .expect("Kernel-loaded UEFI firmware (no initrd/params) must allocate PciBootFramebuffer");
        assert_eq!(fb.1, 64 << 20);
        assert!(fb.0.offset() >= (1u64 << 32));
        assert_eq!(fb.0.offset() % (64 << 20), 0);
    }

    #[test]
    fn guest_memory_layout_skips_pci_boot_fb_for_direct_kernel() {
        let kernel = std::fs::File::open("/dev/null").unwrap();
        let mut components = test_vm_components(VmImage::Kernel(kernel), 4096 << 20);
        components.extra_kernel_params.push("console=ttyS0".to_string());
        let arch_memory_layout =
            <AArch64 as arch::LinuxArch>::arch_memory_layout(&components).unwrap();
        let regions = <AArch64 as arch::LinuxArch>::guest_memory_layout(
            &components,
            &arch_memory_layout,
            &StubGunyahHypervisor,
        )
        .unwrap();
        assert!(
            regions
                .iter()
                .all(|(_, _, opts)| opts.purpose != MemoryRegionPurpose::PciBootFramebuffer),
            "Direct Linux kernel boot (with --params) must not allocate PciBootFramebuffer"
        );
    }
}
