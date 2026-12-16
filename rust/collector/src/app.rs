//! APP_A single-owner foreground collector: compact wire_v2 on-demand HELLO, POWER, WHEEL, and BOOT_ENTER.
use crate::{
    power::Power,
    runtime::{self, ActiveTx, Completion, TxFrame, TxQueue},
    ultrasonic::Ultrasonic,
    wheel::Wheel,
};
use wheel_contract::{
    power::{PowerRaw, PowerStartError},
    runtime::BootEnter,
    ultrasonic::UltrasonicSide,
    wheel::{PulseEvent, WheelSide},
};
use wheel_proto::{
    self as pb, Bytes, Message, WireMessage,
    envelope::{self, Stream},
};

pub const FIRMWARE_VERSION: &str = env!("CARGO_PKG_VERSION");

const VERSION_BYTES: &[u8] = env!("CARGO_PKG_VERSION").as_bytes();

const _: () = {
    assert!(
        !VERSION_BYTES.is_empty() && VERSION_BYTES.len() <= 15,
        "CARGO_PKG_VERSION must contain 1..15 printable ASCII bytes"
    );
    let mut i = 0;
    while i < VERSION_BYTES.len() {
        assert!(
            VERSION_BYTES[i] >= 32 && VERSION_BYTES[i] <= 126,
            "CARGO_PKG_VERSION must contain printable ASCII"
        );
        i += 1;
    }
};

/// bit0=host_rx, bit1=collector_only, bit2=on_demand_power(kind 20),
/// bit3=periodic_wheel_100hz(kind 23, on-demand kind 22 compatible),
/// bit4=on_demand_hello(kind 24), bit5=ultrasonic_dual_rear(kinds 25..27).
pub const CAPABILITIES: u32 = 0x3F;

#[derive(Clone, Copy, Debug)]
pub enum Input {
    Host,
    Wheel(WheelSide),
    Ultrasonic(UltrasonicSide),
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
    Hello(envelope::Header),
    Power(envelope::Header),
    Wheel(envelope::Header),
    UltrasonicCtrl(envelope::Header, pb::UltrasonicCtrlReq),
    Boot(envelope::Header),
    Unknown,
}

impl HostCommand {
    fn decode(header: envelope::Header, payload: &[u8]) -> Result<Self, pb::Error> {
        Ok(match header.kind {
            pb::HelloReq::KIND => {
                let _ = pb::HelloReq::decode(payload)?;
                Self::Hello(header)
            }
            pb::PowerSampleReq::KIND => {
                let _ = pb::PowerSampleReq::decode(payload)?;
                Self::Power(header)
            }
            pb::WheelSampleReq::KIND => {
                let _ = pb::WheelSampleReq::decode(payload)?;
                Self::Wheel(header)
            }
            pb::UltrasonicCtrlReq::KIND => {
                let req = pb::UltrasonicCtrlReq::decode(payload)?;
                Self::UltrasonicCtrl(header, req)
            }
            pb::BootEnterReq::KIND => {
                let _ = pb::BootEnterReq::decode(payload)?;
                Self::Boot(header)
            }
            _ => Self::Unknown,
        })
    }
}

pub struct Collector {
    host_rx: Stream,
    tx: TxQueue,
    boot: BootEnter,
    next_boot_attempt_us: u64,
    pending_hello_seq: Option<u16>,
    power: Power,
    wheel: Wheel,
    ultrasonic: Ultrasonic,
    pub stats: Stats,
}

impl Collector {
    pub fn new(now_us: u64) -> Self {
        Self {
            host_rx: Stream::default(),
            tx: TxQueue::new(),
            boot: BootEnter::new(),
            next_boot_attempt_us: now_us,
            pending_hello_seq: None,
            power: Power::new(),
            wheel: Wheel::new(),
            ultrasonic: Ultrasonic::new(now_us),
            stats: Stats::default(),
        }
    }

    pub fn feed_wheel_pulse(&mut self, side: WheelSide, event: PulseEvent) {
        self.wheel.feed_pulse(side, event);
    }

    pub fn feed_ultrasonic(&mut self, side: UltrasonicSide, byte: u8, now_us: u64) {
        self.ultrasonic.feed_byte(side, byte, now_us);
    }

    pub fn take_ultrasonic_trigger(&mut self, now_us: u64) -> Option<UltrasonicSide> {
        self.ultrasonic.take_trigger(now_us)
    }

    pub fn discontinuity(&mut self, input: Input, now_us: u64) {
        self.stats.rx_overrun = self.stats.rx_overrun.wrapping_add(1);
        match input {
            Input::Host => {
                self.host_rx.discontinuity();
                self.wheel.reset_stream();
                self.ultrasonic.reset_stream();
                if let Some(Completion::Boot(ack)) = self.tx.clear() {
                    self.boot.completed(ack, (now_us / 1000) as u32, false);
                }
            }
            Input::Wheel(side) => self.wheel.discontinuity(side),
            Input::Ultrasonic(side) => self.ultrasonic.discontinuity(side),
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
            HostCommand::Hello(header) => {
                self.pending_hello_seq = Some(header.seq);
            }
            HostCommand::Power(header) => {
                if let Some((seq, immediate)) = self.power.request(header.seq, now_us) {
                    let _ = self.queue_power(seq, &immediate);
                }
            }
            HostCommand::Wheel(header) => {
                if let Some((seq, immediate)) = self.wheel.request(header.seq, now_us) {
                    let _ = self.queue_wheel(seq, &immediate);
                }
            }
            HostCommand::UltrasonicCtrl(header, req) => {
                self.ultrasonic
                    .set_control(header.seq, req.enabled != 0, req.period_ms, now_us);
            }
            HostCommand::Boot(header) => {
                if !self.boot.accept(header.seq, (now_us / 1000) as u32) {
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
            let msg = pb::BootEnterAck { status: 0 };
            if host_connected
                && self
                    .enqueue_msg(ack.seq, &msg, Completion::Boot(ack))
                    .is_ok()
            {
                self.boot.mark_queued();
            } else {
                self.next_boot_attempt_us = now_us.saturating_add(5_000);
            }
        }
        if let Some((seq, reply)) = self.wheel.response(now_us) {
            let accepted = host_connected && self.queue_wheel(seq, &reply).is_ok();
            self.wheel.response_queued(now_us, accepted);
        }
        if let Some((seq, reply)) = self.power.response(now_us) {
            let accepted = host_connected && self.queue_power(seq, &reply).is_ok();
            self.power.response_queued(now_us, accepted);
        }
        if let Some(seq) = self.pending_hello_seq
            && host_connected
        {
            let Ok(version) = Bytes::new(VERSION_BYTES) else {
                self.pending_hello_seq = None;
                self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
                return;
            };
            let hello = pb::Hello {
                version,
                capabilities: CAPABILITIES,
            };
            match self.enqueue_msg(seq, &hello, Completion::Ordinary) {
                Ok(()) => self.pending_hello_seq = None,
                Err(runtime::Error::Payload(_) | runtime::Error::Wire(_)) => {
                    self.pending_hello_seq = None;
                    self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
                }
                Err(runtime::Error::Full) => {}
            }
        }
        if let Some((seq, ack)) = self.ultrasonic.take_ack() {
            if host_connected {
                match self.enqueue_msg(seq, &ack, Completion::Ordinary) {
                    Ok(()) => {}
                    Err(runtime::Error::Full) => self.ultrasonic.restore_ack(seq, ack),
                    Err(runtime::Error::Payload(_) | runtime::Error::Wire(_)) => {
                        self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
                    }
                }
            } else {
                self.ultrasonic.restore_ack(seq, ack);
            }
        }
        if !host_connected {
            self.wheel.reset_stream();
            self.ultrasonic.reset_stream();
        } else {
            if self.tx.has_spare_for_stream()
                && let Some((seq, sample)) = self.wheel.periodic_sample(now_us, true)
            {
                let _ = self.queue_wheel(seq, &sample);
            }
            if self.tx.has_spare_for_stream()
                && let Some((seq, sample)) = self.ultrasonic.periodic_sample(now_us, true)
            {
                let _ = self.queue_ultrasonic(seq, &sample);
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

    fn queue_power(&mut self, seq: u16, msg: &pb::PowerSample) -> Result<(), runtime::Error> {
        let res = self.enqueue_msg(seq, msg, Completion::Ordinary);
        if matches!(
            res,
            Err(runtime::Error::Payload(_) | runtime::Error::Wire(_))
        ) {
            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
        }
        res
    }

    fn queue_wheel(&mut self, seq: u16, msg: &pb::WheelSample) -> Result<(), runtime::Error> {
        let res = self.enqueue_msg(seq, msg, Completion::Ordinary);
        if matches!(
            res,
            Err(runtime::Error::Payload(_) | runtime::Error::Wire(_))
        ) {
            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
        }
        res
    }

    fn queue_ultrasonic(
        &mut self,
        seq: u16,
        msg: &pb::UltrasonicSample,
    ) -> Result<(), runtime::Error> {
        let res = self.enqueue_msg(seq, msg, Completion::Ordinary);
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
        seq: u16,
        msg: &M,
        completion: Completion,
    ) -> Result<(), runtime::Error> {
        let frame = TxFrame::message(seq, msg, completion)?;
        self.tx.enqueue(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wheel::{FLAG_LEFT_VALID, FLAG_RIGHT_VALID};
    use wheel_contract::power::PowerStatus;

    fn send_req<M: WireMessage>(collector: &mut Collector, seq: u16, msg: &M, now: u64) -> usize {
        let frame = TxFrame::message(seq, msg, Completion::Ordinary).unwrap();
        let len = frame.bytes().len();
        for &b in frame.bytes() {
            collector.feed_host(b, now);
        }
        len
    }

    fn drain_one_frame(
        collector: &mut Collector,
        now: u64,
    ) -> Option<(envelope::Header, [u8; 128], usize, usize)> {
        let mut captured = [0u8; 132];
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
        let mut raw = [0u8; 128];
        let frame = envelope::decode(&captured[..cap_len - 1], &mut raw).unwrap();
        let plen = frame.payload.len();
        let header = frame.header;
        let mut payload = [0u8; 128];
        payload[..plen].copy_from_slice(frame.payload);
        Some((header, payload, plen, cap_len))
    }

    #[test]
    fn compact_wire_v2_single_packet_roundtrip_and_seq_wrap() {
        let mut c = Collector::new(1_000);
        // Zero unsolicited traffic while host is disconnected
        c.poll(1_000, false);
        c.poll(5_000_000, false);
        assert!(drain_one_frame(&mut c, 5_000_000).is_none());

        // Connecting starts 100 Hz periodic WHEEL_SAMPLE push
        c.poll(5_000_000, true);
        let (shdr, _sbuf, _sn, swire) = drain_one_frame(&mut c, 5_000_000).unwrap();
        assert_eq!(shdr.kind, pb::WheelSample::KIND);
        assert_eq!(shdr.seq, 0);
        assert!(swire <= 64);

        // HELLO_REQ at seq=65535 -> HELLO <= 64 B (within 10 ms stream period -> only HELLO)
        assert_eq!(send_req(&mut c, 65535, &pb::HelloReq {}, 5_001_000), 10);
        c.poll(5_001_000, true);
        let (hhdr, hbuf, hn, hwire) = drain_one_frame(&mut c, 5_001_000).unwrap();
        assert_eq!(hhdr.kind, pb::Hello::KIND);
        assert_eq!(hhdr.seq, 65535);
        assert!(hwire <= 64);
        let hello = pb::Hello::decode(&hbuf[..hn]).unwrap();
        assert_eq!(hello.capabilities, CAPABILITIES);
        assert_eq!(
            hello.version.as_slice(),
            env!("CARGO_PKG_VERSION").as_bytes()
        );

        for i in 0..11 {
            let t = 5_010_000 + i * 10_000;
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

        // seq wraps 65535 -> 0 cleanly for WHEEL_SAMPLE_REQ -> WHEEL_SAMPLE <= 64 B
        assert_eq!(send_req(&mut c, 0, &pb::WheelSampleReq {}, 5_112_000), 10);
        c.poll(5_112_000, true);
        let (hdr, buf, n, wwire) = drain_one_frame(&mut c, 5_112_000).unwrap();
        assert_eq!(hdr.kind, pb::WheelSample::KIND);
        assert_eq!(hdr.seq, 0);
        assert!(wwire <= 64);
        let ws = pb::WheelSample::decode(&buf[..n]).unwrap();
        assert_eq!(ws.flags, FLAG_LEFT_VALID | FLAG_RIGHT_VALID);
        assert!((ws.left_mps - 1.276272).abs() < 1e-4);
        assert!((ws.right_mps - 1.276272).abs() < 1e-4);
        // Drain periodic wheel frame also queued at 5_112_000
        let _ = drain_one_frame(&mut c, 5_112_000);

        // POWER_SAMPLE_REQ -> POWER_SAMPLE <= 64 B (within 10 ms of 5_112_000 -> no periodic frame)
        assert_eq!(send_req(&mut c, 1, &pb::PowerSampleReq {}, 5_115_000), 10);
        assert!(c.take_power_request());
        c.power_completed(
            PowerRaw {
                status: PowerStatus::Ok,
                sample_tick_us: 5_115_050,
                raw_vin: 1354,
                raw_ref: 1489,
            },
            5_115_100,
        );
        c.poll(5_115_100, true);
        let (phdr, pbuf, pn, pwire) = drain_one_frame(&mut c, 5_115_100).unwrap();
        assert_eq!(phdr.kind, pb::PowerSample::KIND);
        assert_eq!(phdr.seq, 1);
        assert!(pwire <= 64);
        let ps = pb::PowerSample::decode(&pbuf[..pn]).unwrap();
        assert!((ps.input_voltage_v - 12.0).abs() < 0.05);

        // BOOT_ENTER_REQ -> BOOT_ENTER_ACK <= 64 B, resets only after physical completion
        assert_eq!(send_req(&mut c, 2, &pb::BootEnterReq {}, 5_118_000), 10);
        c.poll(5_118_000, true);
        assert!(!c.take_reset());
        let (bhdr, bbuf, bn, bwire) = drain_one_frame(&mut c, 5_118_100).unwrap();
        assert_eq!(bhdr.kind, pb::BootEnterAck::KIND);
        assert_eq!(bhdr.seq, 2);
        assert!(bwire <= 64);
        let ack = pb::BootEnterAck::decode(&bbuf[..bn]).unwrap();
        assert_eq!(ack.status, 0);
        assert!(c.take_reset());
    }
}
