mod chip {
    pub use esp32c6::jumperly::{pin_state, state, PinWatch};
    pub use esp32c6::Machine;
    pub fn machine() -> Machine { esp32c6::machine([0; 6], 4 << 20) }
    pub const STRAP: u32 = 0x6009_1038;
    pub const IO_MUX: u32 = 0x6009_0000;
    pub const VALID: u64 = esp_soc::pins::ChipPins::C6.valid;
    pub const BOOT: u8 = 9;
    /// hw/c6-hello-world-real.txt: `boot:0x6e (SPI_FAST_FLASH_BOOT)`.
    pub const REAL: u32 = 0x6e;
    pub const PADS: &[(u8, u32)] = &[(8, 2), (9, 3), (15, 4), (4, 5), (5, 6)];
    pub const PULLS: &[(u8, bool)] = &[(9, true)];
}
include!("../../tests/strap_pins.rs");
