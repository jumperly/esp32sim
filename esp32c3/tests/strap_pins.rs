mod chip {
    pub use esp32c3::jumperly::{pin_state, state, PinWatch};
    pub use esp32c3::Machine;
    pub fn machine() -> Machine { esp32c3::machine([0; 6], 4 << 20) }
    pub const STRAP: u32 = 0x6000_4038;
    pub const IO_MUX: u32 = 0x6000_9000;
    pub const VALID: u64 = esp_soc::pins::ChipPins::C3.valid;
    pub const BOOT: u8 = 9;
    /// hw/c3-hello-world-real.txt: `boot:0xd (SPI_FAST_FLASH_BOOT)`.
    pub const REAL: u32 = 0x0d;
    pub const PADS: &[(u8, u32)] = &[(2, 0), (3, 1), (8, 2), (9, 3)];
    pub const PULLS: &[(u8, bool)] = &[(9, true)];
}
include!("../../tests/strap_pins.rs");
