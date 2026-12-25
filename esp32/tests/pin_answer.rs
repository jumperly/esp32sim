/// The program on the Xtensa cores, and how to put a core to it.
mod chip {
    pub use esp32::jumperly::{state, PinWatch};
    pub use esp32::{Machine, Esp32 as Chip};
    use emu_core::Bus;
    use esp_soc::Stop;

    pub const GPIO: u32 = 0x3ff4_4000;
    /// Instruction RAM and data RAM.
    const CODE: u32 = 0x4008_0000;
    pub const DATA: u32 = 0x3ffb_0000;
    /// The APP CPU's reset vector.
    const RESET: u32 = 0x4000_0400;
    const SPIN: [u8; 3] = [0x06, 0xff, 0xff];   // j .
    /// a2 = GPIO, a3 = the driven pin's bit, a9 = where the reads go.
    fn program(pause: usize) -> Vec<u8> {
        let pause = [0x3d, 0xf0].repeat(pause);         // nop.n
        let mut code = vec![
            0x39, 0x22,                                 // s32i.n a3, a2, 8     GPIO_OUT_W1TS
            0x48, 0xf2,                                 // l32i.n a4, a2, 60    GPIO_IN
            0x49, 0x09,                                 // s32i.n a4, a9, 0
        ];
        code.extend(&pause);
        code.extend([
            0x39, 0x32,                                 // s32i.n a3, a2, 12    GPIO_OUT_W1TC
            0x48, 0xf2,                                 // l32i.n a4, a2, 60
            0x49, 0x19,                                 // s32i.n a4, a9, 4
        ]);
        code.extend(&pause);
        code.extend([0x8b, 0x99]);                      // addi.n a9, a9, 8
        let back = -(code.len() as i32 + 4);
        code.extend(&(back << 6 | 6).to_le_bytes()[..3]);   // j: back to the first
        code
    }

    pub fn machine() -> Machine {
        let mut m = esp32::machine([0; 6], 0);
        // 240 MHz, so a CPU cycle is one of the machine's: RTC_CNTL_CLK_CONF.SOC_CLK_SEL = PLL,
        // DPORT_CPU_PER_CONF = 2 (IDF v5.5.4 register/soc/rtc_cntl_reg.h, dport_reg.h)
        m.bus.write32(0x3ff4_8070, 1 << 27).unwrap();
        m.bus.write32(0x3ff0_003c, 2).unwrap();
        // the pads the program reads, GPIO5 and GPIO7: the GPIO function, the input on (io_mux_reg.h)
        for mux in [0x3ff4_906c, 0x3ff4_9064] { m.bus.write32(mux, 2 << 12 | 1 << 9).unwrap(); }
        m
    }

    /// Both cores out of reset, `core` in the program, the other one asleep or in a loop.
    pub fn start(m: &mut Machine, core: usize, peer_busy: bool, pause: usize) {
        esp_soc::SocBus::load_bytes(&mut m.bus, CODE, &SPIN).unwrap();
        esp_soc::SocBus::load_bytes(&mut m.bus, RESET, &SPIN).unwrap();
        esp_soc::SocBus::load_bytes(&mut m.bus, CODE + 0x100, &program(pause)).unwrap();
        m.cores[0].pc = CODE;
        m.cores[0].ps = 0;
        // DPORT_APPCPU_CTRL_B: the clock on; CTRL_A: out of reset (register/soc/dport_reg.h)
        m.bus.write32(0x3ff0_0030, 1).unwrap();
        m.bus.write32(0x3ff0_002c, 0).unwrap();
        m.quantum = 64;
        assert!(matches!(m.run(64), Stop::MaxInsns));
        drive(m, core, super::DRIVEN, DATA);
        let peer = 1 - core;
        m.cores[peer].pc = CODE;
        m.cores[peer].ps = 0;
        m.cores[peer].waiting = !peer_busy;
    }
    /// `core` at the start of the program on `pin`, with its reads at `data`.
    pub fn drive(m: &mut Machine, core: usize, pin: u8, data: u32) {
        let c = &mut m.cores[core];
        (c.pc, c.ps, c.waiting) = (CODE + 0x100, 0, false);
        c.set_ar(2, GPIO);
        c.set_ar(3, 1 << pin);
        c.set_ar(9, data);
    }
    pub fn clock(m: &Machine, core: usize) -> u64 { u64::from(m.cores[core].ccount) }
    pub fn sleep(m: &mut Machine, core: usize) { m.cores[core].waiting = true; }

    /// `core`, asleep, gets its CCOMPARE0 interrupt in `after` cycles; the handler keeps the time and goes
    /// back to sleep. The core's clock now.
    pub fn arm_timer(m: &mut Machine, core: usize, after: u64) -> u64 {
        use xtensa_lx7::state::{sr, vec, TIMER_INTERRUPT};
        let vectors = CODE + 0x1000;
        esp_soc::SocBus::load_bytes(&mut m.bus, vectors + vec::KERNEL, &[0x20, 0xea, 0x03, 0x00, 0x7f, 0x00]).unwrap();   // rsr a2, ccount; waiti 15
        let c = &mut m.cores[core];
        c.vecbase = vectors;
        c.write_sr(sr::CCOMPARE0, c.ccount.wrapping_add(after as u32));
        c.intenable = 1 << TIMER_INTERRUPT[0];
        c.waiting = true;
        clock(m, core)
    }
    pub fn timer_taken(m: &Machine, core: usize) -> u64 { u64::from(m.cores[core].get_ar(2)) }
}
include!("../../tests/pin_answer.rs");
