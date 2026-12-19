// Copyright 2023 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

use std::sync::Arc;

use base::error;
use base::warn;
use base::Error;
use base::Event;
use base::Result;
use hypervisor::geniezone::geniezone_sys::*;
use hypervisor::geniezone::GeniezoneVcpu;
use hypervisor::geniezone::GeniezoneVm;
use hypervisor::DeviceKind;
use hypervisor::IrqRoute;
use hypervisor::IrqSource;
use hypervisor::MPState;
use hypervisor::Vcpu;
use hypervisor::Vm;
use resources::SystemAllocator;
use sync::Mutex;

use crate::Bus;
use crate::IrqChip;
use crate::IrqChipAArch64;
use crate::IrqChipCap;
use crate::IrqEdgeEvent;
use crate::IrqEventIndex;
use crate::IrqEventSource;
use crate::IrqLevelEvent;
use crate::VcpuRunState;

/// Default ARM routing table.  AARCH64_GIC_NR_SPIS pins go to VGIC.
fn default_irq_routing_table() -> Vec<IrqRoute> {
    let mut routes: Vec<IrqRoute> = Vec::new();

    for i in 0..AARCH64_GIC_NR_SPIS {
        routes.push(IrqRoute::gic_irq_route(i));
    }

    routes
}

/// GICv3 message-based interrupts (`--mbi-spis`, enabled by default on GenieZone).
///
/// GZVM registers a VM's irqfds when the VM runs, and an MSI-X vector the guest enables at run
/// time is a plain event: the irq handler thread waits on it (`service_irq_event`) and raises the
/// SPI its route names; or, when the route is added, the device is handed that SPI's line
/// directly (`mbi_route_event`). The SPIs themselves are registered with irqfds up front, before
/// any device runs, exactly as Gunyah does in `devices/src/irqchip/gunyah.rs`.
///
/// GZVM's distributor does not advertise GICD_TYPER.MBIS, so Linux cannot use the GICv3 MBI
/// protocol itself; the FDT additionally exposes an `arm,gic-v2m-frame` child whose doorbell is
/// this same `MbiFrame` (see aarch64/src/fdt.rs), which is what Linux and the Windows firmware
/// consume.
struct Mbi {
    base_spi: u32,
    doorbell: u64,
    /// The line of each MBI SPI.
    spis: Vec<Event>,
    /// MSI vectors, indexed by the `IrqEventIndex` handed out for them: (gsi, event, SPI offset).
    vectors: Vec<Option<(u32, Event, Option<usize>)>>,
}

/// IrqChip implementation where the entire IrqChip is emulated by GZVM.
///
/// This implementation will use the GZVM API to create and configure the in-kernel irqchip.
pub struct GeniezoneKernelIrqChip {
    pub(super) vm: GeniezoneVm,
    pub(super) vcpus: Arc<Mutex<Vec<Option<GeniezoneVcpu>>>>,
    device_kind: DeviceKind,
    pub(super) routes: Arc<Mutex<Vec<IrqRoute>>>,
    mbi: Arc<Mutex<Option<Mbi>>>,
}

// These constants indicate the address space used by the ARM vGIC.
const AARCH64_GIC_DIST_SIZE: u64 = 0x10000;

// These constants indicate the placement of the GIC registers in the physical
// address space.
const AARCH64_GIC_DIST_BASE: u64 = 0x40000000 - AARCH64_GIC_DIST_SIZE;
const AARCH64_GIC_REDIST_SIZE: u64 = 0x20000;

// This is the minimum number of SPI interrupts aligned to 32 + 32 for the
// PPI (16) and GSI (16).
// pub const AARCH64_GIC_NR_IRQS: u32 = 64;
// Number of SPIs (32), which is the NR_IRQS (64) minus the number of PPIs (16) and GSIs (16)
pub const AARCH64_GIC_NR_SPIS: u32 = 32;

impl GeniezoneKernelIrqChip {
    /// Construct a new GzvmKernelIrqchip.
    pub fn new(vm: GeniezoneVm, num_vcpus: usize) -> Result<GeniezoneKernelIrqChip> {
        let dist_if_addr: u64 = AARCH64_GIC_DIST_BASE;
        let redist_addr: u64 = dist_if_addr - (AARCH64_GIC_REDIST_SIZE * num_vcpus as u64);
        let device_kind = DeviceKind::ArmVgicV3;

        // prepare gzvm_create_device and call ioctl
        let device_dis = gzvm_create_device {
            dev_type: gzvm_device_type_GZVM_DEV_TYPE_ARM_VGIC_V3_DIST,
            id: 0,
            flags: 0,
            dev_addr: dist_if_addr,
            dev_reg_size: AARCH64_GIC_DIST_SIZE,
            attr_addr: 0_u64,
            attr_size: 0_u64,
        };

        match vm.create_geniezone_device(device_dis) {
            Ok(()) => {}
            Err(e) => {
                error!("failed to create geniezone device with err: {}", e);
                return Err(e);
            }
        };

        let device_redis = gzvm_create_device {
            dev_type: gzvm_device_type_GZVM_DEV_TYPE_ARM_VGIC_V3_REDIST,
            id: 0,
            flags: 0,
            dev_addr: redist_addr,
            dev_reg_size: AARCH64_GIC_REDIST_SIZE,
            attr_addr: 0_u64,
            attr_size: 0_u64,
        };

        match vm.create_geniezone_device(device_redis) {
            Ok(()) => {}
            Err(e) => {
                error!("failed to create geniezone device with err: {}", e);
                return Err(e);
            }
        };

        Ok(GeniezoneKernelIrqChip {
            vm,
            vcpus: Arc::new(Mutex::new((0..num_vcpus).map(|_| None).collect())),
            device_kind,
            routes: Arc::new(Mutex::new(default_irq_routing_table())),
            mbi: Arc::new(Mutex::new(None)),
        })
    }
    /// Attempt to create a shallow clone of this aarch64 GzvmKernelIrqChip instance.
    pub(super) fn arch_try_clone(&self) -> Result<Self> {
        Ok(GeniezoneKernelIrqChip {
            vm: self.vm.try_clone()?,
            vcpus: self.vcpus.clone(),
            device_kind: self.device_kind,
            routes: self.routes.clone(),
            mbi: self.mbi.clone(),
        })
    }

    /// Point the MSI vector for `route.gsi` at the MBI SPI its message names, if any.
    ///
    /// GZVM has no GICv3 ITS: a MSI/MSI-X message is a GICv2m-style doorbell write
    /// (`address == doorbell`, `data == INTID`). Anything else is not ours to deliver and the
    /// vector keeps its own event (the caller then falls back to the vector's event).
    fn note_msi_route(&self, route: &IrqRoute) {
        let mut mbi = self.mbi.lock();
        let Some(mbi) = mbi.as_mut() else {
            return;
        };
        let IrqSource::Msi { address, data } = route.source else {
            return;
        };
        let spi = data.checked_sub(32 + mbi.base_spi).map(|spi| spi as usize);
        let spi = match spi {
            Some(spi) if address == mbi.doorbell && spi < mbi.spis.len() => Some(spi),
            _ => {
                warn!(
                    "MBI: gsi {} message {:#x}/{:#x} is not an MBI SPI, dropped",
                    route.gsi, address, data
                );
                None
            }
        };
        for (gsi, _, target) in mbi.vectors.iter_mut().flatten() {
            if *gsi == route.gsi {
                *target = spi;
            }
        }
    }
}

impl IrqChipAArch64 for GeniezoneKernelIrqChip {
    fn try_box_clone(&self) -> Result<Box<dyn IrqChipAArch64>> {
        Ok(Box::new(self.try_clone()?))
    }

    fn as_irq_chip(&self) -> &dyn IrqChip {
        self
    }

    fn as_irq_chip_mut(&mut self) -> &mut dyn IrqChip {
        self
    }

    fn get_vgic_version(&self) -> DeviceKind {
        self.device_kind
    }

    fn finalize(&self) -> Result<()> {
        Ok(())
    }

    /// Register the MBI SPIs' lines with GZVM now, before any device runs, and return the frame's
    /// lines for `devices::MbiFrame`. From here on, every edge event the irq chip is given is an
    /// MSI vector (see `register_edge_irq_event`).
    fn enable_mbi(&mut self, base_spi: u32, count: u32, doorbell: u64) -> Result<Vec<Event>> {
        let mut spis = Vec::new();
        for spi in base_spi..base_spi + count {
            let event = Event::new()?;
            self.vm.register_irqfd(spi, &event, None)?;
            spis.push(event);
        }
        let frame = spis.iter().map(Event::try_clone).collect::<Result<Vec<_>>>()?;
        *self.mbi.lock() = Some(Mbi {
            base_spi,
            doorbell,
            spis,
            vectors: Vec::new(),
        });
        Ok(frame)
    }

    fn mbi_route_event(&self, gsi: u32) -> Option<Event> {
        let mbi = self.mbi.lock();
        let mbi = mbi.as_ref()?;
        let spi = mbi
            .vectors
            .iter()
            .flatten()
            .find(|(g, _, _)| *g == gsi)?
            .2?;
        mbi.spis[spi].try_clone().ok()
    }
}

/// This IrqChip only works with Geniezone so we only implement it for GeniezoneVcpu.
impl IrqChip for GeniezoneKernelIrqChip {
    /// Add a vcpu to the irq chip.
    fn add_vcpu(&mut self, vcpu_id: usize, vcpu: &dyn Vcpu) -> Result<()> {
        let vcpu: &GeniezoneVcpu = vcpu
            .downcast_ref()
            .expect("GeniezoneKernelIrqChip::add_vcpu called with non-GeniezoneVcpu");
        self.vcpus.lock()[vcpu_id] = Some(vcpu.try_clone()?);
        Ok(())
    }

    /// Register an event with edge-trigger semantic that can trigger an interrupt
    /// for a particular GSI.
    fn register_edge_irq_event(
        &mut self,
        irq: u32,
        irq_event: &IrqEdgeEvent,
        _source: IrqEventSource,
    ) -> Result<Option<IrqEventIndex>> {
        if let Some(mbi) = self.mbi.lock().as_mut() {
            // An MSI vector: the irq handler thread waits on it and relays it to its route's SPI.
            let vector = Some((irq, irq_event.get_trigger().try_clone()?, None));
            let index = match mbi.vectors.iter().position(Option::is_none) {
                Some(index) => {
                    mbi.vectors[index] = vector;
                    index
                }
                None => {
                    mbi.vectors.push(vector);
                    mbi.vectors.len() - 1
                }
            };
            return Ok(Some(index));
        }
        self.vm.register_irqfd(irq, irq_event.get_trigger(), None)?;
        Ok(None)
    }

    /// Unregister an event with edge-trigger semantic for a particular GSI.
    fn unregister_edge_irq_event(&mut self, irq: u32, irq_event: &IrqEdgeEvent) -> Result<()> {
        if let Some(mbi) = self.mbi.lock().as_mut() {
            for vector in mbi.vectors.iter_mut() {
                if matches!(vector, Some((gsi, _, _)) if *gsi == irq) {
                    *vector = None;
                    return Ok(());
                }
            }
        }
        self.vm.unregister_irqfd(irq, irq_event.get_trigger())
    }

    /// Register an event with level-trigger semantic that can trigger an interrupt
    /// for a particular GSI.
    fn register_level_irq_event(
        &mut self,
        irq: u32,
        irq_event: &IrqLevelEvent,
        _source: IrqEventSource,
    ) -> Result<Option<IrqEventIndex>> {
        self.vm
            .register_irqfd(irq, irq_event.get_trigger(), Some(irq_event.get_resample()))?;
        Ok(None)
    }

    /// Unregister an event with level-trigger semantic for a particular GSI.
    fn unregister_level_irq_event(&mut self, irq: u32, irq_event: &IrqLevelEvent) -> Result<()> {
        self.vm.unregister_irqfd(irq, irq_event.get_trigger())
    }

    /// Route an IRQ line to an interrupt controller, or to a particular MSI vector.
    fn route_irq(&mut self, route: IrqRoute) -> Result<()> {
        {
            let mut routes = self.routes.lock();
            routes.retain(|r| r.gsi != route.gsi);
            routes.push(route);
        }
        // MBI: remember which SPI the guest's MSI message names for this vector.
        self.note_msi_route(&route);
        Ok(())
    }

    /// Replace all irq routes with the supplied routes
    fn set_irq_routes(&mut self, routes: &[IrqRoute]) -> Result<()> {
        *self.routes.lock() = routes.to_vec();
        for route in routes {
            self.note_msi_route(route);
        }
        Ok(())
    }

    /// Return a vector of all registered irq numbers and their associated events and event
    /// indices. These should be used by the main thread to wait for irq events.
    /// For the GeniezoneKernelIrqChip, the kernel handles listening to irq events being triggered
    /// by devices, so this function always returns an empty Vec.
    fn irq_event_tokens(&self) -> Result<Vec<(IrqEventIndex, IrqEventSource, Event)>> {
        Ok(Vec::new())
    }

    /// Either assert or deassert an IRQ line.  Sends to either an interrupt controller, or does
    /// a send_msi if the irq is associated with an MSI.
    /// For the GeniezoneKernelIrqChip this simply calls the GZVM_SET_IRQ_LINE ioctl.
    fn service_irq(&mut self, irq: u32, level: bool) -> Result<()> {
        self.vm.set_irq_line(irq, level)
    }

    /// Service an IRQ event by asserting then deasserting an IRQ line. The associated Event
    /// that triggered the irq event will be read from. If the irq is associated with a resample
    /// Event, then the deassert will only happen after an EOI is broadcast for a vector
    /// associated with the irq line.
    /// On GenieZone this is an MBI MSI vector: relay it to the SPI its message named.
    fn service_irq_event(&mut self, event_index: IrqEventIndex) -> Result<()> {
        let mbi = self.mbi.lock();
        let Some(mbi) = mbi.as_ref() else {
            return Ok(());
        };
        if let Some(Some((_, event, target))) = mbi.vectors.get(event_index) {
            event.wait()?;
            if let Some(spi) = target {
                mbi.spis[*spi].signal()?;
            }
        }
        Ok(())
    }

    /// Broadcast an end of interrupt.
    /// This should never be called on a GeniezoneKernelIrqChip because a Geniezone vcpu should
    /// never exit with the GZVM_EXIT_EOI_BROADCAST reason when an in-kernel irqchip exists.
    fn broadcast_eoi(&self, _vector: u8) -> Result<()> {
        error!("broadcast_eoi should never be called for GeniezoneKernelIrqChip");
        Ok(())
    }

    /// Injects any pending interrupts for `vcpu`.
    /// For GeniezoneKernelIrqChip this is a no-op because Geniezone is responsible for injecting
    /// all interrupts.
    fn inject_interrupts(&self, _vcpu: &dyn Vcpu) -> Result<()> {
        Ok(())
    }

    /// Notifies the irq chip that the specified VCPU has executed a halt instruction.
    /// For GeniezoneKernelIrqChip this is a no-op because Geniezone handles VCPU blocking.
    fn halted(&self, _vcpu_id: usize) {}

    /// Blocks until `vcpu` is in a runnable state or until interrupted by
    /// `IrqChip::kick_halted_vcpus`.  Returns `VcpuRunState::Runnable if vcpu is runnable, or
    /// `VcpuRunState::Interrupted` if the wait was interrupted.
    /// For GeniezoneKernelIrqChip this is a no-op and always returns Runnable because Geniezone
    /// handles VCPU blocking.
    fn wait_until_runnable(&self, _vcpu: &dyn Vcpu) -> Result<VcpuRunState> {
        Ok(VcpuRunState::Runnable)
    }

    /// Makes unrunnable VCPUs return immediately from `wait_until_runnable`.
    /// For GeniezoneKernelIrqChip this is a no-op because Geniezone handles VCPU blocking.
    fn kick_halted_vcpus(&self) {}

    /// Get the current MP state of the specified VCPU.
    fn get_mp_state(&self, _vcpu_id: usize) -> Result<MPState> {
        Err(Error::new(libc::ENOENT))
    }

    /// Set the current MP state of the specified VCPU.
    fn set_mp_state(&mut self, _vcpu_id: usize, _state: &MPState) -> Result<()> {
        Err(Error::new(libc::ENOENT))
    }

    /// Attempt to clone this IrqChip instance.
    fn try_clone(&self) -> Result<Self> {
        // Because the GeniezoneKernelIrqChip struct contains arch-specific fields we leave the
        // cloning to arch-specific implementations
        self.arch_try_clone()
    }

    /// Finalize irqchip setup. Should be called once all devices have registered irq events and
    /// been added to the io_bus and mmio_bus.
    /// GeniezoneKernelIrqChip does not need to do anything here.
    fn finalize_devices(
        &mut self,
        _resources: &mut SystemAllocator,
        _io_bus: &Bus,
        _mmio_bus: &Bus,
    ) -> Result<()> {
        Ok(())
    }

    /// The GeniezoneKernelIrqChip doesn't process irq events itself so this function does nothing.
    fn process_delayed_irq_events(&mut self) -> Result<()> {
        Ok(())
    }

    fn irq_delayed_event_token(&self) -> Result<Option<Event>> {
        Ok(None)
    }

    fn check_capability(&self, _c: IrqChipCap) -> bool {
        false
    }
}
