#![no_std]
#![forbid(unsafe_code)]
#![no_main]

use cortex_m_rt::entry;
use wheel_collector::{Collector, Input};
use wheel_contract::{ultrasonic::UltrasonicSide, wheel::WheelSide};
use wheel_platform::{board::reset_to_boot, runtime::Board};

#[entry]
fn main() -> ! {
    let mut board = match Board::init() {
        Ok(v) => v,
        Err(_) => reset_to_boot(),
    };
    let mut collector = Collector::new(board.now_us());

    loop {
        board.cdc.poll();

        let now = board.now_us();
        if board.cdc.take_disconnect_event() {
            collector.discontinuity(Input::Host, now);
        }
        for _ in 0..128 {
            match board.cdc.read_byte() {
                Some(Ok(b)) => collector.feed_host(b, board.now_us()),
                Some(Err(_)) => {
                    collector.discontinuity(Input::Host, board.now_us());
                    break;
                }
                None => break,
            }
        }

        if board.take_left_discontinuity() {
            collector.discontinuity(Input::Wheel(WheelSide::Left), board.now_us());
        }
        if board.take_right_discontinuity() {
            collector.discontinuity(Input::Wheel(WheelSide::Right), board.now_us());
        }
        for _ in 0..32 {
            let mut any = false;
            if let Some(ev) = board.pop_left_pulse() {
                collector.feed_wheel_pulse(WheelSide::Left, ev);
                any = true;
            }
            if let Some(ev) = board.pop_right_pulse() {
                collector.feed_wheel_pulse(WheelSide::Right, ev);
                any = true;
            }
            if !any {
                break;
            }
        }

        let now = board.now_us();
        for side in [UltrasonicSide::Left, UltrasonicSide::Right] {
            for _ in 0..16 {
                match board.read_ultrasonic_byte(side) {
                    Some(Ok(b)) => collector.feed_ultrasonic(side, b, board.now_us()),
                    Some(Err(())) => {
                        collector.discontinuity(Input::Ultrasonic(side), board.now_us());
                    }
                    None => break,
                }
            }
        }
        if let Some(side) = collector.take_ultrasonic_trigger(now) {
            board.send_ultrasonic_trigger(side);
        }

        if let Some(sample) = board.poll_power_sample(now) {
            collector.power_completed(sample, board.now_us());
        }
        if collector.take_power_request() {
            let res = board.start_power_sample(board.now_us());
            collector.power_started(res, board.now_us());
        }

        let connected = board.cdc.is_connected();
        board.set_led_active(connected);
        let now = board.now_us();
        collector.poll(now, connected);

        collector.service_tx(now, |active| {
            if let Some(pkt) = active.next_packet(64) {
                let pkt_len = pkt.len();
                match board.cdc.try_write_packet(pkt) {
                    Ok(true) => active.advance(pkt_len, 64),
                    Ok(false) => {}
                    Err(_) => {
                        board.cdc.abort_in();
                        return Some(false);
                    }
                }
            }
            if active.all_submitted() && board.cdc.all_in_flushed() {
                Some(true)
            } else if active.timed_out(board.now_us()) {
                board.cdc.abort_in();
                Some(false)
            } else {
                None
            }
        });

        if collector.take_reset() {
            board.reset_to_boot();
        }

        board.feed_watchdog();
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}
