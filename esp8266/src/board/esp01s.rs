//! The Ai-Thinker ESP-01S: an ESP8266EX with a 26 MHz crystal, 1 MB of SPI flash and a PCB
//! antenna on a 14.4 x 24.7 mm board with a 2x4 pin header (Ai-Thinker ESP-01S specification
//! V1.1; the schematic with values is revision 1.0 of 2016).
//!
//! The header carries GND, GPIO2, GPIO0, RXD, TXD, EN, RST and VCC. On the board: 12 k pull-ups
//! on RST (with 1 uF to GND), EN and GPIO0, 12 k from GPIO15 to GND, and a blue LED from VCC
//! through 1 k to GPIO2, lit while the pin is low (the Arduino core's `led=2`). GPIO15 has no
//! pin and reads low here as a floating pad does, which is what its pull-down gives. The pull-ups
//! and the reset RC are the host's circuit: `SocBus::gpio_set_input`, `request_reset`.
use esp_soc::BoardModel;

/// The module's LED: GPIO2, lit while low.
pub const PIN_LED: u8 = 2;
/// The module's SPI flash: 8 Mbit.
pub const FLASH_BYTES: usize = 1 << 20;

/// The Ai-Thinker ESP-01S module.
pub struct Esp01s;

impl BoardModel for Esp01s {
    fn name(&self) -> &'static str { "esp01s" }
    fn named_pin(&self, name: &str) -> Option<u8> { (name == "led").then_some(PIN_LED) }
}
