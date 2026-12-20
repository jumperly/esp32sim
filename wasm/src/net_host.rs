//! Jumperly patches J13 to J15: the fork's side of the station's network behind the virtual access
//! point. The NAT carried by the page is upstream's (`nat.rs`: `esp32sim_nat_relay`,
//! `esp32sim_nat_take`, `esp32sim_nat_ptr`, `esp32sim_nat_event`); here are the numbers about it
//! (`esp32sim_wifi_stat`) and the LAN between the boards of one network (J14).
//!
//! Jumperly patch J15 rides upstream's exports. `esp32sim_nat_event` also takes kind 10 INCOMING:
//! the host opens TCP flow `id` to the guest's port `arg`; data = the real peer's IPv4[4] + port
//! u16 little-endian, for the log: the guest sees 10.0.2.2 and a port of the NAT's. `id` is the
//! host's choice, nonzero and not a live flow's (high ids, e.g. bit 31 set, never meet the guest's,
//! which grow from 1); 0 when the id is taken, the port is 0, the data is short or 16 TCP flows are
//! open. The host may send TCP_DATA, TCP_EOF and TX_CREDIT at once; the guest's side sends it up to
//! 64 KiB before its first TX_CREDIT. `esp32sim_nat_take` answers with one record 9
//! INCOMING_RESULT (`id` = the host's flow, flags bit 0 = the guest accepted it; port 0, no data):
//! accepted, the flow runs like an outbound one; refused, it is gone (no TCP_CLOSE). TCP_RESET or
//! FAILED before the answer gives it up: the guest is reset, no record follows.
use super::{bytes, log, Emu};
use esp_soc::wifi::{StaState, StationLink, WpaState};

/// The station's link (S3, C3, the classic ESP32 and, Jumperly patch J37, the C6; none on the
/// ESP8266, J29), with the bus's
/// deferred device time delivered first.
pub(crate) fn link(e: &mut Emu) -> Option<&mut StationLink> {
    let c = e.m.chip_mut()?;   // Jumperly patch J28
    c.flush_ticks();
    c.wifi_link()
}

/// One number about the station's network: 0 associated with the access point (keys installed on
/// a WPA2 network) 1/0, 1 DHCP lease given 1/0, 2 TCP flows through the page's relay
/// (`esp32sim_nat_relay`) open, 3 bytes to the page, 4 bytes from the page, 5 TCP flows the page
/// could not open, 6 DNS answers from the page,
/// 7 LAN packets sent to other boards, 8 LAN packets received from them. 0 for anything unknown.
/// (Named `wifi_stat`: `esp32sim_net_stat` is the 802.15.4 network's.)
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_wifi_stat(e: *mut Emu, which: u32) -> f64 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    let host = e.nat.as_ref().map(|h| (h.stats(), h.tcp_open()));
    let Some(link) = link(e) else { return 0.0 };
    let joined = link.ap().is_some_and(|ap| ap.state == StaState::Associated && (ap.cfg.psk.is_none() || ap.wpa.state == WpaState::Installed));
    let net = link.net();
    let (stats, open) = host.unwrap_or_default();
    match which {
        0 => f64::from(u8::from(joined)),
        1 => f64::from(u8::from(net.is_some_and(|n| n.dhcp_acks > 0))),
        2 => open as f64,
        3 => stats.bytes_to_host as f64,
        4 => stats.bytes_to_guest as f64,
        5 => stats.tcp_failed as f64,
        6 => stats.dns_answers as f64,
        7 => net.and_then(|n| n.lan.as_ref()).map_or(0.0, |l| l.sent as f64),
        8 => net.and_then(|n| n.lan.as_ref()).map_or(0.0, |l| l.received as f64),
        _ => 0.0,
    }
}

// ------------------------------------------------------------------ Jumperly patch J14: the station and the LAN

/// Jumperly patch J14: the station's MAC (efuse BLK1 and the machine's), so boards of one network
/// differ. Before boot only; S3, C3, (J28) the classic ESP32 (eFuse BLK0 with its CRC8) and (J37)
/// the C6 (the C3's BLOCK1 layout). Returns 1 otherwise.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access; `mac` must be
/// readable for 6 bytes throughout this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_set_mac(e: *mut Emu, mac: *const u8) -> u32 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    if e.booted || mac.is_null() { return 1; }
    // SAFETY: the caller provides six readable bytes.
    let mac: [u8; 6] = unsafe { bytes(mac, 6) }.try_into().unwrap();
    // Jumperly patch J28: the chip writes it (`chip::write_efuse_mac` on the S3, the C3 and, J37,
    // the C6, `ClassicEfuse::new` on the classic)
    if !e.m.chip_mut().is_some_and(|c| c.set_mac(mac)) { log("[emu] set mac: ESP32-S3, ESP32-C3, ESP32-C6, ESP32 and ESP8266 only"); return 1; }
    0
}

/// Jumperly patch J14: the IPv4 address DHCP gives the station (default 10.0.2.15), so boards of
/// one network differ. After `esp32sim_wifi_ap`, before boot. Returns 1 otherwise.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access; `ip` must be
/// readable for 4 bytes throughout this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_net_station(e: *mut Emu, ip: *const u8) -> u32 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    if e.booted || ip.is_null() { return 1; }
    // SAFETY: the caller provides four readable bytes.
    let ip: [u8; 4] = unsafe { bytes(ip, 4) }.try_into().unwrap();
    let Some(net) = link(e).and_then(StationLink::net_mut) else { log("[emu] net station: attach the access point first"); return 1 };
    net.sta_ip = ip;
    0
}

/// Jumperly patch J14: the other boards of the station's network (`count` × IPv4[4]). Packets for
/// them, and UDP broadcasts and multicasts other than DHCP, leave through `esp32sim_lan_take`
/// instead of the gateway. `count` 0 turns the LAN off. After `esp32sim_wifi_ap` (a new access
/// point drops it), before or after boot. Returns 1 without an access point.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access. For nonzero
/// `count`, `ptr` must be readable for `count * 4` bytes throughout this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_lan_peers(e: *mut Emu, ptr: *const u8, count: u32) -> u32 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    // SAFETY: the caller provides `count * 4` readable bytes.
    let data = unsafe { bytes(ptr, count as usize * 4) };
    let Some(net) = link(e).and_then(StationLink::net_mut) else { log("[emu] lan peers: attach the access point first"); return 1 };
    let peers: Vec<[u8; 4]> = data.as_chunks::<4>().0.to_vec();
    match (&mut net.lan, peers.is_empty()) {
        (_, true) => net.lan = None,
        (Some(lan), false) => lan.peers = peers,
        (None, false) => net.lan = Some(esp_soc::net::Lan::new(peers)),
    }
    0
}

/// Jumperly patch J14: take the packets the station sent to other boards since the last call:
/// their count; the buffer holds, per packet, `f64` device time in µs (the emulated cycles over
/// the CPU clock in MHz, as the station sent it), `u32` length, then the IPv4 packet padded to a
/// multiple of 4 bytes. At most 256 wait; more are dropped.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_lan_take(e: *mut Emu) -> u32 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    let packets = match link(e).and_then(StationLink::net_mut).and_then(|n| n.lan.as_mut()) {
        Some(lan) => std::mem::take(&mut lan.out),
        None => Vec::new(),
    };
    e.buf.clear();
    for (t_us, packet) in &packets {
        e.buf.extend_from_slice(&(*t_us as f64).to_le_bytes());
        e.buf.extend_from_slice(&(packet.len() as u32).to_le_bytes());
        e.buf.extend_from_slice(packet);
        e.buf.resize(e.buf.len().next_multiple_of(4), 0);
    }
    packets.len() as u32
}

/// Jumperly patch J14: an IPv4 packet from another board for the station, delivered at once (the
/// host calls it when the packet is due by the station's device time). Returns 0 when accepted;
/// 1 without a LAN, before the station sent its first frame, or for a packet that is malformed,
/// longer than 1500 bytes, or not for the station's address, a broadcast or a multicast.
///
/// # Safety
/// `e` must point to a live emulator to which the caller has exclusive access. For nonzero `len`,
/// `ptr` must be non-null and readable for `len` bytes throughout this call.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_lan_receive(e: *mut Emu, ptr: *const u8, len: usize) -> u32 {
    // SAFETY: the caller provides exclusive access to a live emulator.
    let e = unsafe { &mut *e };
    // SAFETY: the caller provides a readable buffer for this call.
    let packet = unsafe { bytes(ptr, len) };
    let Some(link) = link(e) else { return 1 };
    u32::from(link.receive_lan_packet(packet).is_err())
}

// Jumperly patch J47: a guest SoftAP is separate from the gateway on 10.0.2.0/24.
// No host socket is opened. Only requests to the guest on its own DHCP network are carried.
const SOFTAP_IP: [u8; 4] = [192, 168, 4, 1];

/// Join an open network of the S3 with the built-in virtual station. Reusing the same
/// name keeps the association. The caller must finish its flows before changing networks.
/// # Safety
/// `e` is live and exclusive, and `ssid` readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_softap_join(e: *mut Emu, ssid: *const u8, len: usize) -> u32 {
    use esp_soc::{SocBus, nat::{Nat, QueueTransport}, wifi::sta::StaConfig};
    if !(1..=32).contains(&len) { return 1; }
    // SAFETY: the caller supplies the input and exclusive emulator access.
    let (e, raw) = unsafe { (&mut *e, bytes(ssid, len)) };
    let Ok(name) = std::str::from_utf8(raw) else { return 1 };
    if name.contains('\0') { return 1; }
    let Some(m) = e.m.s3_mut() else { return 1 };
    let link = &m.bus.periph.wifi.link;
    if link.net().is_none() { return 1; }
    if e.softap.is_some() && link.station().is_some_and(|s| s.cfg.ssid == name) { return 0; }
    let cfg = StaConfig { ssid: name.to_string(), psk: None, mac: [0x02, 0x53, 0x54, 0x41, 0, 1] };
    if m.bus.attach_wifi_station(cfg).is_err() { return 1; }
    let (transport, handle) = QueueTransport::new();
    let mut nat = Nat::with_transport(false, Box::new(transport));
    nat.set_station_ip(SOFTAP_IP);
    if m.bus.attach_nat(Some(nat), false).is_err() { return 1; }
    e.softap = Some(handle);
    0
}

/// Has the simulated guest assigned this station a lease on the supported network?
/// # Safety
/// `e` is a live emulator with exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_softap_ready(e: *mut Emu) -> u32 {
    // SAFETY: the caller provides exclusive access.
    let e = unsafe { &mut *e };
    u32::from(e.softap.is_some() && link(e).and_then(|l| l.station()).and_then(|s| s.peer()).is_some_and(|p| p.server == SOFTAP_IP))
}

/// Read the station's queue into the shared esp32sim_nat_ptr buffer. Copy before either next take.
/// # Safety
/// `e` is a live emulator with exclusive access.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_softap_take(e: *mut Emu) -> usize {
    // SAFETY: the caller provides exclusive access.
    let e = unsafe { &mut *e };
    let Some(handle) = &e.softap else { return 0 };
    handle.take_ops(&mut e.nat_out);
    e.nat_out.len()
}

/// Only incoming TCP flows, their data and their lifetime events. Never dispatch to the gateway.
/// # Safety
/// `e` is live and exclusive, and `ptr` readable for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn esp32sim_softap_event(e: *mut Emu, kind: u32, id: u32, arg: u32, ptr: *const u8, len: usize) -> u32 {
    if !matches!(kind, 3..=6 | 10) || id < 0xc000_0000 { return 0; }
    // SAFETY: the caller provides exclusive access and a readable input.
    let (e, data) = unsafe { (&mut *e, bytes(ptr, len)) };
    if kind == 10 && !link(e).and_then(|l| l.station()).and_then(|s| s.peer()).is_some_and(|p| p.server == SOFTAP_IP) { return 0; }
    let (Some(h), Some(ev)) = (&e.softap, esp_soc::nat::HostEvent::from_abi(kind, id, arg, data)) else { return 0 };
    h.event(ev)
}

#[cfg(test)]
mod softap_tests {
    use crate::*;

    #[test]
    fn separate_station_needs_a_simulated_ap_and_a_dhcp_lease() {
        let board = b"none";
        let home = b"Jumperly";
        let name = b"Cocktail";
        // SAFETY: all inputs outlive their calls, and this test owns the emulator until deletion.
        unsafe {
            let e = esp32sim_new(board.as_ptr(), board.len(), 4, 0);
            assert!(!e.is_null());
            let join = |ssid: &[u8]| esp32sim_softap_join(e, ssid.as_ptr(), ssid.len());
            assert_eq!(join(name), 1);
            assert_eq!(esp32sim_wifi_ap(e, home.as_ptr(), home.len(), home.as_ptr(), 0, 1), 0);
            assert_eq!(esp32sim_nat_relay(e, 7), 0);
            for bad in [b"".as_slice(), b"a\0b", &[b'a'; 33], &[0xff]] {
                assert_eq!(join(bad), 1);
            }
            assert_eq!(join(name), 0);
            assert_eq!(join(name), 0);
            assert!((*e).nat.is_some() && (*e).softap.is_some());
            assert_eq!(esp32sim_softap_ready(e), 0);
            // No beacon and no lease. Neither a station flow nor a new connection can enter.
            let from = [127u8, 0, 0, 1];
            for id in [0x8000_0000, 0xc000_0000] {
                assert_eq!(esp32sim_softap_event(e, 10, id, 80, from.as_ptr(), 4), 0);
            }
            assert_eq!(esp32sim_softap_take(e), 0);
            assert_eq!(esp32sim_nat_take(e), 0);
            assert_eq!(join(b"Other"), 0);
            esp32sim_delete(e);
        }
    }
}
