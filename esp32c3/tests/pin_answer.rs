/// The program on the RISC-V core, and how to put it there.
mod chip {
    pub use esp32c3::jumperly::{state, PinWatch};
    pub use esp32c3::{Machine, C3 as Chip};

    pub const GPIO: u32 = 0x6000_4000;
    /// Instruction RAM and data RAM.
    const CODE: u32 = 0x4038_0000;
    pub const DATA: u32 = 0x3fc9_0000;
    /// a0 = GPIO, a1 = the driven pin's bit, a3 = where the reads go.
    fn program(pause: usize) -> Vec<u8> {
        let pause = [0x0000_0013].repeat(pause);        // nop
        let mut code = vec![
            0x00b5_2423,                                // sw a1, 8(a0)         GPIO_OUT_W1TS
            0x03c5_2603,                                // lw a2, 60(a0)        GPIO_IN
            0x00c6_a023,                                // sw a2, 0(a3)
        ];
        code.extend(&pause);
        code.extend([
            0x00b5_2623,                                // sw a1, 12(a0)        GPIO_OUT_W1TC
            0x03c5_2603,                                // lw a2, 60(a0)
            0x00c6_a223,                                // sw a2, 4(a3)
        ]);
        code.extend(&pause);
        code.push(0x0086_8693);                         // addi a3, a3, 8
        let back = -4 * code.len() as i32;
        let jal = (back >> 20 & 1) << 31 | (back >> 1 & 0x3ff) << 21 | (back >> 11 & 1) << 20 | (back >> 12 & 0xff) << 12 | 0x6f;
        code.push(jal as u32);                          // j: back to the first
        code.iter().flat_map(|i: &u32| i.to_le_bytes()).collect()
    }

    pub fn machine() -> Machine { esp32c3::machine([0; 6], 4 << 20) }
    pub fn start(m: &mut Machine, core: usize, _peer_busy: bool, pause: usize) {
        esp_soc::SocBus::load_bytes(&mut m.bus, CODE, &program(pause)).unwrap();
        drive(m, core, super::DRIVEN, DATA);
    }
    /// The core at the start of the program on `pin`, with its reads at `data`.
    pub fn drive(m: &mut Machine, core: usize, pin: u8, data: u32) {
        let c = &mut m.cores[core];
        c.pc = CODE;
        (c.x[10], c.x[11], c.x[13]) = (GPIO, 1 << pin, data);
    }
    pub fn clock(m: &Machine, core: usize) -> u64 { m.cores[core].cycles() }
    pub fn sleep(m: &mut Machine, core: usize) { m.cores[core].waiting = true; }
    /// For chips with a second core only.
    pub fn arm_timer(_: &mut Machine, _: usize, _: u64) -> u64 { unreachable!() }
    pub fn timer_taken(_: &Machine, _: usize) -> u64 { unreachable!() }
}
include!("../../tests/pin_answer.rs");
