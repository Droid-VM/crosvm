// Copyright 2024 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//! Virtio console device control queue handling.

use std::collections::VecDeque;
use std::io::Write;

use anyhow::anyhow;
use anyhow::Context;
use base::debug;
use base::error;
use zerocopy::IntoBytes;

use crate::virtio::console::worker::WorkerPort;
use crate::virtio::device_constants::console::virtio_console_control;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_CONSOLE_PORT;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_DEVICE_ADD;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_DEVICE_READY;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_PORT_NAME;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_PORT_OPEN;
use crate::virtio::device_constants::console::VIRTIO_CONSOLE_PORT_READY;
use crate::virtio::Queue;
use crate::virtio::Reader;

pub type ControlMsgBytes = Box<[u8]>;

fn control_msg(id: u32, event: u16, value: u16, extra_bytes: &[u8]) -> ControlMsgBytes {
    virtio_console_control {
        id: id.into(),
        event: event.into(),
        value: value.into(),
    }
    .as_bytes()
    .iter()
    .chain(extra_bytes.iter())
    .copied()
    .collect()
}

fn process_control_msg(
    reader: &mut Reader,
    ports: &[WorkerPort],
    pending_receive_control_msgs: &mut VecDeque<ControlMsgBytes>,
) -> anyhow::Result<()> {
    let ctrl_msg: virtio_console_control =
        reader.read_obj().context("failed to read from reader")?;
    let id = ctrl_msg.id.to_native();
    let event = ctrl_msg.event.to_native();
    let value = ctrl_msg.value.to_native();

    match event {
        VIRTIO_CONSOLE_DEVICE_READY => {
            // value of 1 indicates success, and 0 indicates failure
            if value != 1 {
                return Err(anyhow!("console device ready failure ({value})"));
            }

            for port_id in 0..ports.len() as u32 {
                // TODO(dverkamp): cap the size of `pending_receive_control_msgs` somehow
                pending_receive_control_msgs.push_back(control_msg(
                    port_id,
                    VIRTIO_CONSOLE_DEVICE_ADD,
                    0,
                    &[],
                ));
            }
            Ok(())
        }
        VIRTIO_CONSOLE_PORT_READY => {
            // value of 1 indicates success, and 0 indicates failure
            if value != 1 {
                return Err(anyhow!("console port{id} ready failure ({value})"));
            }

            let port = ports
                .get(id as usize)
                .with_context(|| format!("invalid port id {id}"))?;

            // Not together with DEVICE_ADD: the Windows driver creates the port asynchronously and
            // drops the name of a port it does not have yet.
            if let Some(name) = port.name() {
                pending_receive_control_msgs.push_back(control_msg(
                    id,
                    VIRTIO_CONSOLE_PORT_NAME,
                    0,
                    name.as_bytes(),
                ));
            }

            pending_receive_control_msgs.push_back(control_msg(
                id,
                VIRTIO_CONSOLE_PORT_OPEN,
                1,
                &[],
            ));

            if port.is_console() {
                pending_receive_control_msgs.push_back(control_msg(
                    id,
                    VIRTIO_CONSOLE_CONSOLE_PORT,
                    1,
                    &[],
                ));
            }
            Ok(())
        }
        VIRTIO_CONSOLE_PORT_OPEN => {
            // The host side of a port is always open. The guest's side only matters to a port
            // gated on it (`ConsolePort::gate_input_on_guest_open`); the rest just log it.
            let port = ports.get(id as usize);
            match value {
                0 => debug!("console port{id} close"),
                1 => debug!("console port{id} open"),
                _ => {
                    error!("console port{id} unknown value {value}");
                    return Ok(());
                }
            }
            if let Some(port) = port {
                port.set_guest_open(value == 1);
            }
            Ok(())
        }
        _ => Err(anyhow!("unexpected control event {}", event)),
    }
}

pub fn process_control_transmit_queue(
    queue: &mut Queue,
    ports: &[WorkerPort],
    pending_receive_control_msgs: &mut VecDeque<ControlMsgBytes>,
) {
    let mut needs_interrupt = false;

    while let Some(mut avail_desc) = queue.pop() {
        if let Err(e) =
            process_control_msg(&mut avail_desc.reader, ports, pending_receive_control_msgs)
        {
            error!("failed to handle control msg: {:#}", e);
        }

        queue.add_used(avail_desc, 0);
        needs_interrupt = true;
    }

    if needs_interrupt {
        queue.trigger_interrupt();
    }
}

pub fn process_control_receive_queue(
    queue: &mut Queue,
    pending_receive_control_msgs: &mut VecDeque<ControlMsgBytes>,
) {
    let mut needs_interrupt = false;

    while !pending_receive_control_msgs.is_empty() {
        let Some(mut avail_desc) = queue.pop() else {
            break;
        };

        // Get a reply to copy into `avail_desc`. This should never fail since we check that
        // `pending_receive_control_msgs` is not empty in the loop condition.
        let reply = pending_receive_control_msgs
            .pop_front()
            .expect("missing reply");

        let len = match avail_desc.writer.write_all(&reply) {
            Ok(()) => avail_desc.writer.bytes_written() as u32,
            Err(e) => {
                error!("failed to write control receiveq reply: {}", e);
                0
            }
        };

        queue.add_used(avail_desc, len);
        needs_interrupt = true;
    }

    if needs_interrupt {
        queue.trigger_interrupt();
    }
}

#[cfg(test)]
mod tests {
    use vm_memory::GuestAddress;
    use vm_memory::GuestMemory;
    use zerocopy::FromBytes;

    use super::*;
    use crate::virtio::console::port::ConsolePort;
    use crate::virtio::console::port::ConsolePortInfo;
    use crate::virtio::create_descriptor_chain;
    use crate::virtio::DescriptorType;

    /// What the device answers to one control message about port 0, as (event, text) pairs.
    fn answers(ports: &[WorkerPort], event: u16) -> Vec<(u16, Vec<u8>)> {
        let memory = GuestMemory::new(&[(GuestAddress(0), 0x10000)]).unwrap();
        let size = size_of::<virtio_console_control>();
        let mut chain = create_descriptor_chain(
            &memory,
            GuestAddress(0),
            GuestAddress(0x100),
            vec![(DescriptorType::Readable, size as u32)],
            0,
        )
        .unwrap();
        memory
            .write_all_at_addr(&control_msg(0, event, 1, &[]), GuestAddress(0x100))
            .unwrap();
        let mut pending = VecDeque::new();
        process_control_msg(&mut chain.reader, ports, &mut pending).unwrap();
        pending
            .iter()
            .map(|message| {
                let (header, text) = virtio_console_control::read_from_prefix(message).unwrap();
                (header.event.to_native(), text.to_vec())
            })
            .collect()
    }

    #[test]
    fn names_a_port_once_the_guest_has_it() {
        let info = ConsolePortInfo {
            console: false,
            name: Some("org.example.0".to_string()),
        };
        let mut port = ConsolePort::new(None, None, Some(info), Vec::new());
        let ports = [WorkerPort::from_console_port(&mut port)];

        assert_eq!(
            answers(&ports, VIRTIO_CONSOLE_DEVICE_READY),
            [(VIRTIO_CONSOLE_DEVICE_ADD, vec![])]
        );
        assert_eq!(
            answers(&ports, VIRTIO_CONSOLE_PORT_READY),
            [
                (VIRTIO_CONSOLE_PORT_NAME, b"org.example.0".to_vec()),
                (VIRTIO_CONSOLE_PORT_OPEN, vec![]),
            ]
        );
    }
}
