mod chip {
    pub use esp32s3::jumperly::{pin_state, state, PinWatch};
    pub use esp32s3::Machine;
    pub fn machine() -> Machine { esp32s3::machine([0; 6]) }
    pub const STRAP: u32 = 0x6000_4038;
    pub const IO_MUX: u32 = 0x6000_9000;
    pub const VALID: u64 = esp_soc::pins::ChipPins::S3.valid;
    pub const BOOT: u8 = 0;
    /// docs/evidence/ccount-reset/s3-hello-reboot.txt: `boot:0x8 (SPI_FAST_FLASH_BOOT)`.
    pub const REAL: u32 = 0x08;
    pub const PADS: &[(u8, u32)] = &[(2, 0), (1, 1), (46, 2), (0, 3), (45, 4), (3, 5)];
    pub const PULLS: &[(u8, bool)] = &[(0, true), (45, false), (46, false)];
}
include!("../../tests/strap_pins.rs");
