//! Jumperly patch J72: an interrupt the TWAI controller raises while it samples a bit (a frame received, a
//! bus error) reaches the CPU with that bit. A program without a periodic tick, like the embassy
//! executor of esp-rtos, has nothing else that would have the interrupt lines looked at again.
use emu_core::Bus;
use esp_soc::SocBus as _;

const TWAI: u32 = 0x6002_b000;
const RECEIVE: u32 = 1 << 0;
const BUS_ERROR: u32 = 1 << 7;
const SELF_TEST: u32 = 1 << 2;
const SINGLE_FILTER: u32 = 1 << 3;
const TX_REQUEST: u32 = 1 << 0;
const SELF_RECEPTION: u32 = 1 << 4;

#[test]
fn what_a_sampled_bit_raises_asks_for_the_interrupt_lines_at_once() {
    for (enabled, mode, command) in [
        (RECEIVE, SELF_TEST | SINGLE_FILTER, SELF_RECEPTION),
        // No RX pin is routed, so the first dominant bit reads back recessive.
        (BUS_ERROR, SINGLE_FILTER, TX_REQUEST),
    ] {
        let mut b = esp32s3::bus::SocBus::new(1024, 0, [0; 6]);
        // 8 MHz time quanta, 500 kbit/s; a base frame 0x123 with one byte, for any acceptance mask
        for (register, value) in [
            (0x18, 0x4004), (0x1c, 0x3a), (0x50, 0xff), (0x54, 0xff), (0x58, 0xff), (0x5c, 0xff),
            (0x10, enabled), (0x00, mode), (0x40, 1), (0x44, 0x24), (0x48, 0x60), (0x4c, 0x5a), (0x04, command),
        ] {
            b.write32(TWAI + register, value).unwrap();
        }
        b.refresh_irq();
        b.irq_dirty = false;
        let raised = (0..4000).find(|_| {
            b.tick(16);
            b.periph.twai.irq() || b.irq_dirty
        });
        assert!(raised.is_some(), "interrupt {enabled:#x} has come");
        assert!(b.periph.twai.irq() && b.irq_dirty, "interrupt {enabled:#x}: raised {}, told {}", b.periph.twai.irq(), b.irq_dirty);
    }
}
