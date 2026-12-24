// Copyright 2022 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

use std::io;
use std::io::Read;
use std::io::Write;
use std::result;

use base::error;
use base::warn;
use base::EventType;
use base::ReadNotifier;
use base::WaitContext;
use net_util::TapT;
use virtio_sys::virtio_net;
use virtio_sys::virtio_net::virtio_net_hdr_v1;

use super::super::super::net::NetError;
use super::super::super::net::Token;
use super::super::super::net::Worker;
use super::super::super::DescriptorChain;
use super::super::super::Queue;

const VIRTIO_NET_HDR_SIZE: usize = std::mem::size_of::<virtio_net_hdr_v1>();
// Offset of `num_buffers: __virtio16` inside `struct virtio_net_hdr_v1`.
const VIRTIO_NET_HDR_NUM_BUFFERS_OFF: usize = 10;

// Ensure that the tap interface has the correct flags and sets the offload and VNET header size
// to the appropriate values.
pub fn validate_and_configure_tap<T: TapT>(tap: &T, vq_pairs: u16) -> Result<(), NetError> {
    let flags = tap.if_flags();
    let mut required_flags = vec![
        (net_sys::IFF_TAP, "IFF_TAP"),
        (net_sys::IFF_NO_PI, "IFF_NO_PI"),
        (net_sys::IFF_VNET_HDR, "IFF_VNET_HDR"),
    ];
    if vq_pairs > 1 {
        required_flags.push((net_sys::IFF_MULTI_QUEUE, "IFF_MULTI_QUEUE"));
    }
    let missing_flags = required_flags
        .iter()
        .filter_map(
            |(value, name)| {
                if value & flags == 0 {
                    Some(name)
                } else {
                    None
                }
            },
        )
        .collect::<Vec<_>>();

    if !missing_flags.is_empty() {
        return Err(NetError::TapValidate(format!(
            "Missing flags: {:?}",
            missing_flags
        )));
    }

    let vnet_hdr_size = std::mem::size_of::<virtio_net_hdr_v1>();
    tap.set_vnet_hdr_size(vnet_hdr_size)
        .map_err(NetError::TapSetVnetHdrSize)?;

    Ok(())
}

/// Converts virtio-net feature bits to tap's offload bits.
pub fn virtio_features_to_tap_offload(features: u64) -> u32 {
    let mut tap_offloads: u32 = 0;
    if features & (1 << virtio_net::VIRTIO_NET_F_GUEST_CSUM) != 0 {
        tap_offloads |= net_sys::TUN_F_CSUM;
    }
    if features & (1 << virtio_net::VIRTIO_NET_F_GUEST_TSO4) != 0 {
        tap_offloads |= net_sys::TUN_F_TSO4;
    }
    if features & (1 << virtio_net::VIRTIO_NET_F_GUEST_TSO6) != 0 {
        tap_offloads |= net_sys::TUN_F_TSO6;
    }
    if features & (1 << virtio_net::VIRTIO_NET_F_GUEST_ECN) != 0 {
        tap_offloads |= net_sys::TUN_F_TSO_ECN;
    }
    if features & (1 << virtio_net::VIRTIO_NET_F_GUEST_UFO) != 0 {
        tap_offloads |= net_sys::TUN_F_UFO;
    }

    tap_offloads
}

pub fn process_rx<T: TapT>(rx_queue: &mut Queue, mut tap: &mut T) -> result::Result<(), NetError> {
    let mut needs_interrupt = false;
    let mut exhausted_queue = false;

    // Read as many frames as possible.
    loop {
        let mut desc_chain = match rx_queue.peek() {
            Some(desc) => desc,
            None => {
                exhausted_queue = true;
                break;
            }
        };

        let writer = &mut desc_chain.writer;

        match writer.write_from(&mut tap, writer.available_bytes()) {
            Ok(_) => {}
            Err(ref e) if e.kind() == io::ErrorKind::WriteZero => {
                warn!("net: rx: buffer is too small to hold frame");
                break;
            }
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => {
                // No more to read from the tap.
                break;
            }
            Err(e) => {
                warn!("net: rx: failed to write slice: {}", e);
                return Err(NetError::WriteBuffer(e));
            }
        };

        let bytes_written = writer.bytes_written() as u32;
        cros_tracing::trace_simple_print!("{bytes_written} bytes read from tap");

        if bytes_written > 0 {
            let desc_chain = desc_chain.pop();
            rx_queue.add_used(desc_chain, bytes_written);
            needs_interrupt = true;
        }
    }

    if needs_interrupt {
        rx_queue.trigger_interrupt();
    }

    if exhausted_queue {
        Err(NetError::RxDescriptorsExhausted)
    } else {
        Ok(())
    }
}

fn process_rx_mrg<T: TapT>(
    rx_queue: &mut Queue,
    tap: &mut T,
    rx_buf: &mut [u8],
    pending_rx_len: &mut usize,
    pending_rx_cap: &mut usize,
    pending_rx_chains: &mut Vec<DescriptorChain>,
) -> result::Result<(), NetError> {
    let mut needs_interrupt = false;
    let mut exhausted_queue = false;

    loop {
        if *pending_rx_len == 0 {
            if rx_queue.peek().is_none() {
                exhausted_queue = true;
                break;
            }

            match tap.read(rx_buf) {
                Ok(0) => break,
                Ok(n) if n < VIRTIO_NET_HDR_SIZE => {
                    warn!("net: rx: ignoring runt tap frame ({n} bytes)");
                    continue;
                }
                Ok(n) => {
                    *pending_rx_len = n;
                    *pending_rx_cap = 0;
                    pending_rx_chains.clear();
                }
                Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) => {
                    warn!("net: rx: failed to read tap: {}", e);
                    if needs_interrupt {
                        rx_queue.trigger_interrupt();
                    }
                    return Err(NetError::WriteBuffer(e));
                }
            }
        }

        while *pending_rx_cap < *pending_rx_len {
            match rx_queue.pop() {
                Some(chain) => {
                    let cap = chain.writer.available_bytes();
                    if cap == 0 {
                        rx_queue.add_used(chain, 0);
                        needs_interrupt = true;
                        continue;
                    }
                    *pending_rx_cap = pending_rx_cap.saturating_add(cap);
                    pending_rx_chains.push(chain);
                }
                None => {
                    exhausted_queue = true;
                    break;
                }
            }
        }

        if *pending_rx_cap < *pending_rx_len {
            // Keep the buffered frame and popped chains until the guest refills rx_queue.
            break;
        }

        let frame_len = *pending_rx_len;
        let num_buffers = pending_rx_chains.len();
        if num_buffers > u16::MAX as usize {
            warn!("net: rx: frame required {num_buffers} buffers (> u16::MAX), dropping");
            for chain in pending_rx_chains.drain(..) {
                rx_queue.add_used(chain, 0);
            }
            *pending_rx_len = 0;
            *pending_rx_cap = 0;
            needs_interrupt = true;
            continue;
        }

        // VirtIO 1.2 §5.1.6.3: set num_buffers in the first buffer's virtio_net_hdr_v1.
        let num_bufs_le = (num_buffers as u16).to_le_bytes();
        rx_buf[VIRTIO_NET_HDR_NUM_BUFFERS_OFF..VIRTIO_NET_HDR_NUM_BUFFERS_OFF + 2]
            .copy_from_slice(&num_bufs_le);

        let mut offset = 0usize;
        let mut write_err: Option<io::Error> = None;
        for mut chain in pending_rx_chains.drain(..) {
            if write_err.is_none() && offset < frame_len {
                let to_write = (frame_len - offset).min(chain.writer.available_bytes());
                if let Err(e) = chain.writer.write_all(&rx_buf[offset..offset + to_write]) {
                    warn!("net: rx: failed to write mrg slice: {}", e);
                    write_err = Some(e);
                } else {
                    offset += to_write;
                }
            }
            let written = chain.writer.bytes_written() as u32;
            rx_queue.add_used(chain, written);
        }

        *pending_rx_len = 0;
        *pending_rx_cap = 0;
        needs_interrupt = true;
        cros_tracing::trace_simple_print!("{frame_len} bytes read from tap ({num_buffers} bufs)");

        if let Some(e) = write_err {
            if needs_interrupt {
                rx_queue.trigger_interrupt();
            }
            return Err(NetError::WriteBuffer(e));
        }
    }

    if needs_interrupt {
        rx_queue.trigger_interrupt();
    }

    if exhausted_queue {
        Err(NetError::RxDescriptorsExhausted)
    } else {
        Ok(())
    }
}

pub fn process_tx<T: TapT>(tx_queue: &mut Queue, mut tap: &mut T) {
    let mut needs_interrupt = false;
    while let Some(mut desc_chain) = tx_queue.pop() {
        let reader = &mut desc_chain.reader;
        let expected_count = reader.available_bytes();
        match reader.read_to(&mut tap, expected_count) {
            Ok(count) => {
                // Tap writes must be done in one call. If the entire frame was not
                // written, it's an error.
                if count != expected_count {
                    error!(
                        "net: tx: wrote only {} bytes of {} byte frame",
                        count, expected_count
                    );
                }
                cros_tracing::trace_simple_print!("{count} bytes write to tap");
            }
            Err(e) => error!("net: tx: failed to write frame to tap: {}", e),
        }

        tx_queue.add_used(desc_chain, 0);
        needs_interrupt = true;
    }

    if needs_interrupt {
        tx_queue.trigger_interrupt();
    }
}

impl<T> Worker<T>
where
    T: TapT + ReadNotifier,
{
    pub(in crate::virtio) fn handle_rx_token(
        &mut self,
        wait_ctx: &WaitContext<Token>,
        tap_polling_enabled: &mut bool,
    ) -> result::Result<(), NetError> {
        match self.process_rx() {
            Ok(()) => Ok(()),
            Err(NetError::RxDescriptorsExhausted) => {
                if *tap_polling_enabled {
                    wait_ctx
                        .modify(&self.tap, EventType::None, Token::RxTap)
                        .map_err(NetError::WaitContextDisableTap)?;
                    *tap_polling_enabled = false;
                }
                Ok(())
            }
            Err(e) => Err(e),
        }
    }
    pub(in crate::virtio) fn handle_rx_queue(
        &mut self,
        wait_ctx: &WaitContext<Token>,
        tap_polling_enabled: &mut bool,
    ) -> result::Result<(), NetError> {
        if self.pending_rx_len > 0 {
            match self.process_rx() {
                Ok(()) => {}
                Err(NetError::RxDescriptorsExhausted) => {
                    if *tap_polling_enabled {
                        wait_ctx
                            .modify(&self.tap, EventType::None, Token::RxTap)
                            .map_err(NetError::WaitContextDisableTap)?;
                        *tap_polling_enabled = false;
                    }
                    return Ok(());
                }
                Err(e) => return Err(e),
            }
        }
        if !*tap_polling_enabled {
            wait_ctx
                .modify(&self.tap, EventType::Read, Token::RxTap)
                .map_err(NetError::WaitContextEnableTap)?;
            *tap_polling_enabled = true;
        }
        Ok(())
    }
    pub(super) fn process_rx(&mut self) -> result::Result<(), NetError> {
        if self.acked_features & (1 << virtio_net::VIRTIO_NET_F_MRG_RXBUF) != 0 {
            process_rx_mrg(
                &mut self.rx_queue,
                &mut self.tap,
                &mut self.rx_buf,
                &mut self.pending_rx_len,
                &mut self.pending_rx_cap,
                &mut self.pending_rx_chains,
            )
        } else {
            process_rx(&mut self.rx_queue, &mut self.tap)
        }
    }
}
