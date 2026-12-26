use esp32s3::periph::{Peripherals, SRC_TG0_T1, SRC_TG1_T1};

#[test]
fn both_timer_one_alarms_reach_the_s3_interrupt_matrix() {
    let mut peripherals = Peripherals::new([0; 6]);
    for (base, source) in [(0x6001_f000, SRC_TG0_T1), (0x6002_0000, SRC_TG1_T1)] {
        peripherals.write32(base + 0x24, (1 << 31) | (1 << 30) | (2 << 13) | (1 << 10));
        peripherals.write32(base + 0x34, 5);
        peripherals.write32(base + 0x70, 2);
        peripherals.tick(30); // 10 APB ticks at the S3's 240 MHz CPU clock
        let bit = 1 << (source % 32);
        assert_ne!(peripherals.source_status()[source / 32] & bit, 0);
        // CORE0_INTR_STATUS_REG_1 is refreshed from the device source table.
        assert_ne!(peripherals.read32(0x600c_2190) & bit, 0);
        peripherals.write32(base + 0x7c, 2);
        assert_eq!(peripherals.source_status()[source / 32] & bit, 0);
    }
}

/// Jumperly patch J64: TIMG_Tn_USE_XTAL, bit 9 of TnCONFIG, puts a timer on the 40 MHz crystal, as esp-hal does; at 0
/// it counts the 80 MHz APB clock, as ESP-IDF's gptimer (IDF v5.5.5 soc/esp32s3/register/soc/timer_group_reg.h:18-25).
#[test]
fn a_timer_counts_the_clock_its_use_xtal_bit_selects() {
    // 100 us of the CPU's 240 MHz; the alarm at 200 us, whose deadline is short by a device tick at most.
    for (use_xtal, per_us) in [(0, 80 / 4), (1 << 9, 40 / 4)] {
        for timer in [0x6001_f000, 0x6001_f024, 0x6002_0000, 0x6002_0024] {
            let mut p = Peripherals::new([0; 6]);
            p.write32(timer + 0x10, 200 * per_us);
            p.write32(timer, 1 << 31 | 1 << 30 | 4 << 13 | 1 << 10 | use_xtal);   // EN, INCREASE, DIVIDER 4, ALARM_EN
            let deadline = p.cycles_until_timer();
            assert!((200 * 240 - 8..=200 * 240).contains(&deadline), "{timer:#x} {use_xtal:#x}: {deadline}");
            p.tick(100 * 240);
            p.write32(timer + 0xc, 1);
            assert_eq!(p.read32(timer + 4), 100 * per_us, "{timer:#x} {use_xtal:#x}");
        }
    }
}

/// q256: a busy round is one device tick, so a TIMG alarm inside it must not drop the steps after it.
/// TIMG0 T0 at divider 2 on the 80 MHz APB (CPU/3): 256 cycles are 85 APB ticks, 42 steps. The
/// register read must match at quantum 64 (the alarm lands on a round boundary) and 256.
#[test]
fn timg_steps_after_an_alarm_survive_a_long_round() {
    use emu_core::{Bus, Core};
    use esp_soc::{SocBus, Stop};
    // (increase, autoreload, start, load, alarm, count after 42 steps)
    for (inc, auto, start, load, alarm, want) in [
        (true, true, 0, 0, 32, 10),       // one crossing: 42 - 32
        (true, true, 0, 0, 5, 2),         // eight crossings: 42 % 5
        (false, true, 40, 40, 30, 38),    // counting down, four crossings: 40 - 42 % 10
        (true, false, 0, 0, 32, 42),      // one-shot: the alarm disarms, counting goes on
    ] {
        for q in [64, 256] {
            let mut m = esp32s3::machine([0; 6]);
            m.quantum = q;
            m.vq_max = 1;
            m.bb_max = 1;
            for c in &mut m.cores { c.set_jit(false); }
            SocBus::load_bytes(&mut m.bus, 0x4037_0000, &[0x06, 0xff, 0xff]).unwrap();
            m.cores[0].pc = 0x4037_0000;
            m.cores[0].ps = 0;
            let t = 0x6001_f000;
            m.bus.write32(t + 0x18, start).unwrap();
            m.bus.write32(t + 0x20, 1).unwrap();
            m.bus.write32(t + 0x18, load).unwrap();
            m.bus.write32(t + 0x10, alarm).unwrap();
            m.bus.write32(t, (1 << 31) | u32::from(inc) << 30 | u32::from(auto) << 29 | (2 << 13) | (1 << 10)).unwrap();
            assert!(matches!(m.run(256), Stop::MaxInsns));
            assert_eq!(m.bus.cycles, 256);
            m.bus.write32(t + 0xc, 1).unwrap();
            let label = format!("q={q} inc={inc} auto={auto} load={load} alarm={alarm}");
            assert_eq!(m.bus.read32(t + 4).unwrap(), want, "{label}");
            assert_eq!(m.bus.read32(t + 0x74).unwrap() & 1, 1, "{label}: alarm raised");
        }
    }
}
