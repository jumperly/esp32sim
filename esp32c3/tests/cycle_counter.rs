const ENTRY: u32 = 0x4038_0000;
macro_rules! machine {
    () => {
        esp32c3::machine([0; 6], 4 << 20)
    };
}
include!("../../tests/cycle_counter.rs");
