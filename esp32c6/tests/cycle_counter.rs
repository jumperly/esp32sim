const ENTRY: u32 = esp32c6::bus::SRAM_LOW;
macro_rules! machine {
    () => {
        esp32c6::machine([0; 6], 4 << 20)
    };
}
include!("../../tests/cycle_counter.rs");
