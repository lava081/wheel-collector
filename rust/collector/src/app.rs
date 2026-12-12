//! APP_A single-owner foreground collector: HELLO, POWER_SAMPLE, WHEEL_SAMPLE, and BOOT_ENTER.
use crate::{
    power::Power,
    runtime::{self, ActiveTx, Completion, TxFrame, TxQueue},
    wheel::Wheel,
};
use wheel_contract::{
    NOMINAL_CDC_BAUD, TICK_HZ,
    power::{PowerRaw, PowerStartError},
    runtime::BootEnter,
    wheel::{PulseEvent, WheelSide},
};
use wheel_proto::{
    self as pb, BootNonce, Bytes, Message, WireMessage,
    envelope::{self, Stream},
};

pub const FIRMWARE_VERSION: &str = env!("CARGO_PKG_VERSION");

const BUILD: &[u8] = match option_env!("WHEEL_BUILD") {
    Some(build) => build.as_bytes(),
    None => concat!("wheel-collector-", env!("CARGO_PKG_VERSION")).as_bytes(),
};

const _: () = {
    assert!(
        !BUILD.is_empty() && BUILD.len() <= 63,
        "WHEEL_BUILD must contain 1..63 printable ASCII bytes"
    );
    let mut i = 0;
    while i < BUILD.len() {
        assert!(
            BUILD[i] >= 32 && BUILD[i] <= 126,
            "WHEEL_BUILD must contain printable ASCII"
        );
        i += 1;
    }
};

/// bit0=host_rx, bit1=collector_only, bit2=on_demand_power(kind 20), bit3=on_demand_wheel(kind 22), bit4=on_demand_hello(kind 24).
pub const CAPABILITIES: u32 = 0x1F;

#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub boot_nonce: Option<BootNonce>,
    pub device_uid: [u8; 12],
}

#[derive(Clone, Copy, Debug)]
pub enum Input {
    Host,
    Wheel,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub rx_rejected: u32,
    pub rx_overrun: u32,
    pub payload_rejected: u32,
    pub report_invalid: u32,
    pub host_unknown: u32,
}

enum HostCommand {
    Hello(envelope::Header, pb::HelloReq),
    Power(envelope::Header, pb::PowerSampleReq),
    Wheel(envelope::Header, pb::WheelSampleReq),
    Boot(envelope::Header, pb::BootEnterReq),
    Unknown,
}

impl HostCommand {
    fn decode(header: envelope::Header, payload: &[u8]) -> Result<Self, pb::Error> {
        Ok(match header.kind {
            pb::HelloReq::KIND => Self::Hello(header, pb::HelloReq::decode(payload)?),
            pb::PowerSampleReq::KIND => Self::Power(header, pb::PowerSampleReq::decode(payload)?),
            pb::WheelSampleReq::KIND => Self::Wheel(header, pb::WheelSampleReq::decode(payload)?),
            pb::BootEnterReq::KIND => Self::Boot(header, pb::BootEnterReq::decode(payload)?),
            _ => Self::Unknown,
        })
    }
}

pub struct Collector {
    identity: Identity,
    counter_epoch: u32,
    host_rx: Stream,
    tx: TxQueue,
    boot: BootEnter,
    next_boot_attempt_us: u64,
    hello_pending: bool,
    hello_seq: u32,
    power_seq: u32,
    wheel_seq: u32,
    power: Power,
    wheel: Wheel,
    pub stats: Stats,
}

impl Collector {
    pub fn new(identity: Identity, now_us: u64) -> Self {
        let boot_bytes = identity
            .boot_nonce
            .map(BootNonce::into_bytes)
            .unwrap_or([0; 16]);
        Self {
            identity,
            counter_epoch: 1,
            host_rx: Stream::default(),
            tx: TxQueue::new(),
            boot: BootEnter::new(boot_bytes),
            next_boot_attempt_us: now_us,
            hello_pending: false,
            hello_seq: 0,
            power_seq: 0,
            wheel_seq: 0,
            power: Power::new(),
            wheel: Wheel::new(),
            stats: Stats::default(),
        }
    }

    pub fn boot_id(&self) -> [u8; 16] {
        self.identity
            .boot_nonce
            .map(BootNonce::into_bytes)
            .unwrap_or([0; 16])
    }

    pub fn boot_valid(&self) -> bool {
        self.identity.boot_nonce.is_some()
    }

    pub fn feed_wheel_pulse(&mut self, side: WheelSide, event: PulseEvent) {
        self.wheel.feed_pulse(side, event);
    }

    pub fn discontinuity(&mut self, input: Input, now_us: u64) {
        self.stats.rx_overrun = self.stats.rx_overrun.wrapping_add(1);
        match input {
            Input::Host => {
                self.host_rx.discontinuity();
                if let Some(Completion::Boot(ack)) = self.tx.clear() {
                    self.boot.completed(ack, (now_us / 1000) as u32, false);
                }
            }
            Input::Wheel => self.wheel.discontinuity(),
        }
    }

    pub fn feed_host(&mut self, byte: u8, now_us: u64) {
        match self.host_rx.feed(byte) {
            Ok(Some(frame)) => match HostCommand::decode(frame.header, frame.payload) {
                Ok(cmd) => self.consume_host(cmd, now_us),
                Err(_) => {
                    self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1);
                }
            },
            Ok(None) => {}
            Err(_) => {
                self.stats.rx_rejected = self.stats.rx_rejected.wrapping_add(1);
            }
        }
    }

    fn consume_host(&mut self, cmd: HostCommand, now_us: u64) {
        match cmd {
            HostCommand::Hello(_header, _req) => {
                self.hello_pending = true;
            }
            HostCommand::Power(_header, req) => {
                if let Some(immediate) = self.power.request(req.request_nonce, now_us) {
                    let _ = self.queue_power(&immediate, now_us);
                }
            }
            HostCommand::Wheel(_header, req) => {
                if let Some(immediate) =
                    self.wheel
                        .request(req.request_nonce, self.counter_epoch, now_us)
                {
                    let _ = self.queue_wheel(&immediate, now_us);
                }
            }
            HostCommand::Boot(header, req) => {
                if !self.boot.accept(
                    header.attempt_sequence,
                    header.boot_id,
                    req.request_nonce,
                    (now_us / 1000) as u32,
                ) {
                    self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1);
                }
            }
            HostCommand::Unknown => {
                self.stats.host_unknown = self.stats.host_unknown.wrapping_add(1);
            }
        }
    }

    pub fn take_power_request(&mut self) -> bool {
        self.power.take_request()
    }

    pub fn power_started(&mut self, result: Result<(), PowerStartError>, now_us: u64) {
        self.power.start_result(result, now_us);
    }

    pub fn power_completed(&mut self, raw: PowerRaw, now_us: u64) {
        self.power.complete(raw, now_us);
    }

    pub fn poll(&mut self, now_us: u64, host_connected: bool) {
        let now_ms = (now_us / 1000) as u32;
        if now_us >= self.next_boot_attempt_us
            && let Some(ack) = self.boot.pending_ack(now_ms)
        {
            let msg = pb::BootEnterAck {
                request_nonce: ack.nonce,
                status: 0,
            };
            if host_connected
                && self
                    .enqueue_msg(ack.transaction_id, now_us, &msg, Completion::Boot(ack))
                    .is_ok()
            {
                self.boot.mark_queued();
            } else {
                self.next_boot_attempt_us = now_us.saturating_add(5_000);
            }
        }
        if let Some(reply) = self.wheel.response(now_us) {
            let accepted = host_connected && self.queue_wheel(&reply, now_us).is_ok();
            self.wheel.response_queued(now_us, accepted);
        }
        if let Some(reply) = self.power.response(now_us) {
            let accepted = host_connected && self.queue_power(&reply, now_us).is_ok();
            self.power.response_queued(now_us, accepted);
        }
        if self.hello_pending && host_connected {
            let Ok(build) = Bytes::new(BUILD) else {
                self.hello_pending = false;
                self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
                return;
            };
            let hello = pb::Hello {
                boot_valid: self.boot_valid(),
                device_uid: self.identity.device_uid,
                build,
                uart_baud: NOMINAL_CDC_BAUD,
                tick_hz: TICK_HZ,
                capabilities: CAPABILITIES,
                clock_provenance: 1,
                init_status: 0,
            };
            self.hello_seq = self.hello_seq.wrapping_add(1);
            match self.enqueue_msg(self.hello_seq, now_us, &hello, Completion::Ordinary) {
                Ok(()) => self.hello_pending = false,
                Err(runtime::Error::Payload(_) | runtime::Error::Wire(_)) => {
                    self.hello_pending = false;
                    self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
                }
                Err(_) => {}
            }
        }
    }

    pub fn service_tx(&mut self, now_us: u64, step: impl FnMut(&mut ActiveTx) -> Option<bool>) {
        if let Some((Completion::Boot(ack), ok)) = self.tx.service(now_us, step) {
            self.boot.completed(ack, (now_us / 1000) as u32, ok);
        }
    }

    pub fn take_reset(&mut self) -> bool {
        self.boot.take_reset()
    }

    fn queue_power(&mut self, msg: &pb::PowerSample, now_us: u64) -> Result<(), runtime::Error> {
        self.power_seq = self.power_seq.wrapping_add(1);
        let res = self.enqueue_msg(self.power_seq, now_us, msg, Completion::Ordinary);
        if matches!(
            res,
            Err(runtime::Error::Payload(_) | runtime::Error::Wire(_))
        ) {
            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
        }
        res
    }

    fn queue_wheel(&mut self, msg: &pb::WheelSample, now_us: u64) -> Result<(), runtime::Error> {
        self.wheel_seq = self.wheel_seq.wrapping_add(1);
        let res = self.enqueue_msg(self.wheel_seq, now_us, msg, Completion::Ordinary);
        if matches!(
            res,
            Err(runtime::Error::Payload(_) | runtime::Error::Wire(_))
        ) {
            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
        }
        res
    }

    fn enqueue_msg<M: WireMessage>(
        &mut self,
        seq: u32,
        now_us: u64,
        msg: &M,
        completion: Completion,
    ) -> Result<(), runtime::Error> {
        let frame = TxFrame::message(self.boot_id(), seq, now_us, msg, completion)?;
        self.tx.enqueue(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wheel_contract::power::PowerStatus;

    fn send_req<M: WireMessage>(
        collector: &mut Collector,
        boot_id: [u8; 16],
        seq: u32,
        msg: &M,
        now: u64,
    ) {
        let frame = TxFrame::message(boot_id, seq, now, msg, Completion::Ordinary).unwrap();
        for &b in frame.bytes() {
            collector.feed_host(b, now);
        }
    }

    fn drain_one_frame(
        collector: &mut Collector,
        now: u64,
    ) -> Option<(envelope::Header, [u8; 256], usize)> {
        let mut captured = [0u8; 260];
        let mut cap_len = 0usize;
        collector.service_tx(now, |active| {
            while let Some(pkt) = active.next_packet(64) {
                let n = pkt.len();
                captured[cap_len..cap_len + n].copy_from_slice(pkt);
                cap_len += n;
                active.advance(n, 64);
                if n == 0 {
                    break;
                }
            }
            Some(true)
        });
        if cap_len == 0 {
            return None;
        }
        assert_eq!(captured[cap_len - 1], 0);
        let mut raw = [0u8; 256];
        let frame = envelope::decode(&captured[..cap_len - 1], &mut raw).unwrap();
        let plen = frame.payload.len();
        let header = frame.header;
        let mut payload = [0u8; 256];
        payload[..plen].copy_from_slice(frame.payload);
        Some((header, payload, plen))
    }

    #[test]
    fn sliding_window_wheel_power_and_boot_handoff() {
        let boot = [0xAA; 16];
        let id = Identity {
            boot_nonce: BootNonce::new(boot),
            device_uid: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12],
        };
        let mut c = Collector::new(id, 1_000);
        // Zero unsolicited broadcast when host sends nothing
        c.poll(1_000, true);
        c.poll(5_000_000, true);
        assert!(drain_one_frame(&mut c, 5_000_000).is_none());

        // Auth-free HELLO_REQ (all-zero boot_id) returns HELLO with version & capabilities
        let no_auth_boot = [0u8; 16];
        send_req(
            &mut c,
            no_auth_boot,
            1,
            &pb::HelloReq {
                request_nonce: [0x01; 16],
            },
            5_001_000,
        );
        c.poll(5_001_000, true);
        let (hhdr, hbuf, hn) = drain_one_frame(&mut c, 5_001_000).unwrap();
        assert_eq!(hhdr.kind, pb::Hello::KIND);
        let hello = pb::Hello::decode(&hbuf[..hn]).unwrap();
        assert!(hello.boot_valid);
        assert_eq!(hello.capabilities, CAPABILITIES);
        assert!(
            hello
                .build
                .as_slice()
                .starts_with(concat!("wheel-collector-", env!("CARGO_PKG_VERSION")).as_bytes())
        );

        for i in 0..11 {
            let t = 10_000 + i * 10_000;
            c.feed_wheel_pulse(
                WheelSide::Left,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 90,
                },
            );
            c.feed_wheel_pulse(
                WheelSide::Right,
                PulseEvent {
                    rising_tick_us: t,
                    high_width_us: 180,
                },
            );
        }

        let nonce_w = [0x11; 16];
        send_req(
            &mut c,
            no_auth_boot,
            1,
            &pb::WheelSampleReq {
                request_nonce: nonce_w,
            },
            112_000,
        );
        c.poll(112_000, true);
        let (hdr, buf, n) = drain_one_frame(&mut c, 112_000).unwrap();
        assert_eq!(hdr.kind, pb::WheelSample::KIND);
        let ws = pb::WheelSample::decode(&buf[..n]).unwrap();
        assert_eq!(ws.echo_nonce, nonce_w);
        assert!(ws.left_valid && ws.right_valid && !ws.direction_mismatch);
        assert!((ws.left_mps - 1.276272).abs() < 1e-4);
        assert!((ws.right_mps - 1.276272).abs() < 1e-4);

        let nonce_p = [0x22; 16];
        send_req(
            &mut c,
            no_auth_boot,
            2,
            &pb::PowerSampleReq {
                request_nonce: nonce_p,
            },
            120_000,
        );
        assert!(c.take_power_request());
        c.power_completed(
            PowerRaw {
                status: PowerStatus::Ok,
                sample_tick_us: 120_050,
                raw_vin: 1354,
                raw_ref: 1489,
            },
            120_100,
        );
        c.poll(120_100, true);
        let (_, pbuf, pn) = drain_one_frame(&mut c, 120_100).unwrap();
        let ps = pb::PowerSample::decode(&pbuf[..pn]).unwrap();
        assert!((ps.input_voltage_v - 12.0).abs() < 0.05);

        // Boot handoff triggers reset only after ACK physical completion
        let nonce_b = [0x33; 16];
        send_req(
            &mut c,
            no_auth_boot,
            7,
            &pb::BootEnterReq {
                request_nonce: nonce_b,
            },
            130_000,
        );
        c.poll(130_000, true);
        assert!(!c.take_reset());
        let (bhdr, bbuf, bn) = drain_one_frame(&mut c, 130_100).unwrap();
        assert_eq!(bhdr.kind, pb::BootEnterAck::KIND);
        assert_eq!(bhdr.attempt_sequence, 7);
        let ack = pb::BootEnterAck::decode(&bbuf[..bn]).unwrap();
        assert_eq!(ack.request_nonce, nonce_b);
        assert!(c.take_reset());
    }
}
