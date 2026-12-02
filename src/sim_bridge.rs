//! Zero-dependency UDP Sim Telemetry Bridge for driving WaveForm live from racing sims.
//!
//! Automatically detects and parses:
//! 1. **BeamNG.drive / Live for Speed OutGauge** binary UDP packets (92 or 96 bytes,
//!    default port `4444` — enable in BeamNG: *Options → Other → OutGauge Support*).
//! 2. **Generic JSON or `key=value` UTF-8 UDP packets** (for SimHub, Assetto Corsa relays,
//!    or custom Python/Lua scripts), e.g.:
//!    `{"rpm":5400,"throttle":0.85,"gear":3,"speed":124.0,"turbo":1.1}`
//!    or `rpm=5400 throttle=0.85 gear=3 speed=124`.
//!
//! Runs exclusively on a lightweight background thread polled by the UI thread —
//! the real-time audio callback never touches sockets or locks.

use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Default UDP port for BeamNG.drive OutGauge telemetry.
pub const DEFAULT_SIM_BRIDGE_PORT: u16 = 4444;

/// Detected telemetry wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimProtocol {
    None,
    OutGauge,
    GenericText,
}

impl SimProtocol {
    #[inline]
    pub const fn label(self) -> &'static str {
        match self {
            SimProtocol::None => "Waiting…",
            SimProtocol::OutGauge => "BeamNG OutGauge",
            SimProtocol::GenericText => "JSON / Text UDP",
        }
    }
}

/// Decoded live telemetry frame received from an external driving simulator.
#[derive(Debug, Clone, Copy)]
pub struct SimTelemetryPacket {
    pub protocol: SimProtocol,
    pub rpm: f32,
    /// Accelerator pedal (`0.0..=1.0`).
    pub throttle: f32,
    pub brake: f32,
    pub clutch: f32,
    /// Forward gear (`0` = Neutral/Reverse, `1..=9` = 1st..9th).
    pub gear: u8,
    /// Raw OutGauge gear label (`R`, `N`, `1`..`9`).
    pub gear_char: char,
    /// Road speed in km/h.
    pub speed_kmh: f32,
    /// Sim-reported turbo gauge pressure (bar).
    pub turbo_bar: f32,
    /// Engine coolant temperature (°C).
    pub eng_temp_c: f32,
    /// 4-byte vehicle identifier (e.g. `"beam"`).
    pub car_tag: [u8; 4],
}

impl Default for SimTelemetryPacket {
    fn default() -> Self {
        Self {
            protocol: SimProtocol::None,
            rpm: 0.0,
            throttle: 0.0,
            brake: 0.0,
            clutch: 0.0,
            gear: 0,
            gear_char: 'N',
            speed_kmh: 0.0,
            turbo_bar: 0.0,
            eng_temp_c: 85.0,
            car_tag: *b"----",
        }
    }
}

impl SimTelemetryPacket {
    pub fn car_tag_str(&self) -> String {
        let s: String = self
            .car_tag
            .iter()
            .copied()
            .take_while(|&b| b != 0)
            .filter(|b| b.is_ascii_graphic())
            .map(|b| b as char)
            .collect();
        if s.is_empty() {
            "SIM".to_string()
        } else {
            s
        }
    }
}

/// Thread-safe snapshot read by the UI thread at 60 Hz.
#[derive(Debug, Clone, Copy)]
pub struct SimBridgeSnapshot {
    pub latest: SimTelemetryPacket,
    pub packet_count: u64,
    pub connected: bool,
    pub age_ms: u32,
}

impl Default for SimBridgeSnapshot {
    fn default() -> Self {
        Self {
            latest: SimTelemetryPacket::default(),
            packet_count: 0,
            connected: false,
            age_ms: u32::MAX,
        }
    }
}

struct SharedBridgeState {
    latest: SimTelemetryPacket,
    packet_count: u64,
    last_rx: Option<Instant>,
}

/// Active background UDP listener for BeamNG OutGauge and generic telemetry packets.
pub struct SimBridgeReceiver {
    port: u16,
    stop: Arc<AtomicBool>,
    state: Arc<Mutex<SharedBridgeState>>,
    thread: Option<JoinHandle<()>>,
}

impl SimBridgeReceiver {
    /// Binds a non-blocking loopback UDP listener on `127.0.0.1:<port>` and spawns the decoder thread.
    pub fn start(port: u16) -> Result<Self, String> {
        let socket = UdpSocket::bind(("127.0.0.1", port))
            .map_err(|e| format!("Failed to bind UDP 127.0.0.1:{port}: {e}"))?;
        let bound_port = socket.local_addr().map(|a| a.port()).unwrap_or(port);
        socket
            .set_read_timeout(Some(Duration::from_millis(40)))
            .map_err(|e| format!("Failed to configure UDP socket timeout: {e}"))?;

        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new(SharedBridgeState {
            latest: SimTelemetryPacket::default(),
            packet_count: 0,
            last_rx: None,
        }));

        let stop_bg = Arc::clone(&stop);
        let state_bg = Arc::clone(&state);

        let handle = thread::Builder::new()
            .name(format!("waveform-sim-udp-{port}"))
            .spawn(move || {
                let mut buf = [0u8; 1024];
                while !stop_bg.load(Ordering::Relaxed) {
                    match socket.recv(&mut buf) {
                        Ok(n) if n > 0 => {
                            if let Some(pkt) = decode_udp_packet(&buf[..n]) {
                                if let Ok(mut st) = state_bg.lock() {
                                    st.latest = pkt;
                                    st.packet_count = st.packet_count.saturating_add(1);
                                    st.last_rx = Some(Instant::now());
                                }
                            }
                        }
                        Ok(_) => {}
                        Err(ref e)
                            if e.kind() == std::io::ErrorKind::WouldBlock
                                || e.kind() == std::io::ErrorKind::TimedOut => {}
                        Err(_) => {
                            thread::sleep(Duration::from_millis(10));
                        }
                    }
                }
            })
            .map_err(|e| format!("Failed to spawn UDP bridge thread: {e}"))?;

        Ok(Self {
            port: bound_port,
            stop,
            state,
            thread: Some(handle),
        })
    }

    #[inline]
    pub fn port(&self) -> u16 {
        self.port
    }

    /// Reads the most recent telemetry snapshot (connection drops if silent for >1.5 s).
    pub fn snapshot(&self) -> SimBridgeSnapshot {
        let Ok(st) = self.state.lock() else {
            return SimBridgeSnapshot::default();
        };
        let (connected, age_ms) = match st.last_rx {
            Some(t) => {
                let ms = t.elapsed().as_millis().min(u32::MAX as u128) as u32;
                (ms < 1_500, ms)
            }
            None => (false, u32::MAX),
        };
        SimBridgeSnapshot {
            latest: st.latest,
            packet_count: st.packet_count,
            connected,
            age_ms,
        }
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

impl Drop for SimBridgeReceiver {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Auto-detects and decodes either a BeamNG/LFS OutGauge binary packet (92 or 96 bytes)
/// or a UTF-8 JSON / `key=value` telemetry packet.
pub fn decode_udp_packet(bytes: &[u8]) -> Option<SimTelemetryPacket> {
    // Reject empty or suspiciously huge payloads (fixed 1024 B stack buffer caps input too)
    if bytes.is_empty() {
        return None;
    }
    // Check explicit JSON payloads before length-based binary OutGauge detection
    // so an exactly 92- or 96-byte JSON object is never misinterpreted as binary floats.
    if bytes[0] == b'{' {
        if let Ok(text) = std::str::from_utf8(bytes) {
            return decode_text_packet(text);
        }
    }
    if bytes.len() == 92 || bytes.len() == 96 {
        if let Some(pkt) = decode_outgauge_packet(bytes) {
            return Some(pkt);
        }
    }
    if let Ok(text) = std::str::from_utf8(bytes) {
        return decode_text_packet(text);
    }
    None
}

/// Decodes a standard 92-byte or 96-byte BeamNG.drive / Live for Speed OutGauge binary struct.
pub fn decode_outgauge_packet(bytes: &[u8]) -> Option<SimTelemetryPacket> {
    if bytes.len() < 92 {
        return None;
    }
    let read_f32_checked = |off: usize| -> Option<f32> {
        let v = f32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]);
        v.is_finite().then_some(v)
    };

    let raw_gear = bytes[10];
    if raw_gear > 12 {
        return None;
    }
    let speed_mps = read_f32_checked(12)?;
    let rpm = read_f32_checked(16)?;
    let throttle = read_f32_checked(48)?;
    // Reject obvious non-OutGauge binary noise
    if !(-1.0..=30_000.0).contains(&rpm)
        || !(-0.1..=1.1).contains(&throttle)
        || !(-20.0..=300.0).contains(&speed_mps)
    {
        return None;
    }
    let turbo_bar = read_f32_checked(20).unwrap_or(0.0).clamp(-1.0, 5.0);
    let eng_temp_c = read_f32_checked(24).unwrap_or(85.0).clamp(-40.0, 200.0);
    let brake = read_f32_checked(52).unwrap_or(0.0).clamp(0.0, 1.0);
    let clutch = read_f32_checked(56).unwrap_or(0.0).clamp(0.0, 1.0);

    let mut car_tag = [0u8; 4];
    car_tag.copy_from_slice(&bytes[4..8]);
    let (gear, gear_char) = match raw_gear {
        0 => (0, 'R'),
        1 => (0, 'N'),
        g @ 2..=10 => (g - 1, char::from(b'0' + (g - 1))),
        _ => (0, 'N'),
    };

    Some(SimTelemetryPacket {
        protocol: SimProtocol::OutGauge,
        rpm: rpm.clamp(0.0, 24_000.0),
        throttle: throttle.clamp(0.0, 1.0),
        brake,
        clutch,
        gear,
        gear_char,
        speed_kmh: (speed_mps.max(0.0) * 3.6).clamp(0.0, 600.0),
        turbo_bar,
        eng_temp_c,
        car_tag,
    })
}

/// Encodes a valid 92-byte BeamNG OutGauge packet (used for local loopback self-tests).
pub fn encode_outgauge_packet(
    rpm: f32,
    throttle: f32,
    gear: u8,
    speed_kmh: f32,
    turbo_bar: f32,
) -> [u8; 92] {
    let mut pkt = [0u8; 92];
    pkt[4..8].copy_from_slice(b"beam");
    pkt[10] = if gear == 0 {
        1
    } else {
        gear.saturating_add(1).min(10)
    };
    pkt[12..16].copy_from_slice(&(speed_kmh / 3.6).to_le_bytes());
    pkt[16..20].copy_from_slice(&rpm.to_le_bytes());
    pkt[20..24].copy_from_slice(&turbo_bar.to_le_bytes());
    pkt[24..28].copy_from_slice(&90.0_f32.to_le_bytes());
    pkt[48..52].copy_from_slice(&throttle.clamp(0.0, 1.0).to_le_bytes());
    pkt
}

/// Sends a single loopback OutGauge test packet to `127.0.0.1:<port>`.
pub fn send_test_outgauge_packet(
    port: u16,
    rpm: f32,
    throttle: f32,
    gear: u8,
    speed_kmh: f32,
) -> Result<(), String> {
    let sock = UdpSocket::bind("127.0.0.1:0")
        .map_err(|e| format!("Failed to open test UDP socket: {e}"))?;
    let pkt = encode_outgauge_packet(rpm, throttle, gear, speed_kmh, 0.65);
    sock.send_to(&pkt, ("127.0.0.1", port))
        .map_err(|e| format!("Failed to send test packet to 127.0.0.1:{port}: {e}"))?;
    Ok(())
}

/// Lightweight parser for JSON (`{"rpm":4200,"throttle":0.8,"gear":3}`) or
/// `key=value` (`rpm=4200 throttle=0.8 gear=3`) UDP telemetry strings.
pub fn decode_text_packet(text: &str) -> Option<SimTelemetryPacket> {
    let mut pkt = SimTelemetryPacket {
        protocol: SimProtocol::GenericText,
        car_tag: *b"UDP ",
        ..Default::default()
    };
    let mut saw_rpm = false;

    // Zero-allocation bounded token scan (at most 32 tokens per packet)
    for token in text.split([',', '\n', '\r', ' ', '\t', '{', '}']).take(32) {
        let token = token.trim();
        if token.is_empty() {
            continue;
        }
        let Some((raw_k, raw_v)) = token.split_once(':').or_else(|| token.split_once('=')) else {
            continue;
        };
        let k = raw_k.trim().trim_matches('"');
        let v_str = raw_v.trim().trim_matches('"');
        if k.eq_ignore_ascii_case("rpm") {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    pkt.rpm = v.clamp(0.0, 24_000.0);
                    saw_rpm = true;
                }
            }
        } else if k.eq_ignore_ascii_case("throttle")
            || k.eq_ignore_ascii_case("gas")
            || k.eq_ignore_ascii_case("pedal")
        {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    let norm = if v > 1.5 { v * 0.01 } else { v };
                    pkt.throttle = norm.clamp(0.0, 1.0);
                }
            }
        } else if k.eq_ignore_ascii_case("brake") {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    pkt.brake = v.clamp(0.0, 1.0);
                }
            }
        } else if k.eq_ignore_ascii_case("clutch") {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    pkt.clutch = v.clamp(0.0, 1.0);
                }
            }
        } else if k.eq_ignore_ascii_case("gear") {
            if let Ok(g) = v_str.parse::<i32>() {
                if g < 0 {
                    pkt.gear = 0;
                    pkt.gear_char = 'R';
                } else if g == 0 {
                    pkt.gear = 0;
                    pkt.gear_char = 'N';
                } else {
                    let g_u8 = g.min(9) as u8;
                    pkt.gear = g_u8;
                    pkt.gear_char = char::from(b'0' + g_u8);
                }
            }
        } else if k.eq_ignore_ascii_case("speed")
            || k.eq_ignore_ascii_case("speed_kmh")
            || k.eq_ignore_ascii_case("kmh")
        {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    pkt.speed_kmh = v.clamp(0.0, 600.0);
                }
            }
        } else if k.eq_ignore_ascii_case("turbo") || k.eq_ignore_ascii_case("boost") {
            if let Ok(v) = v_str.parse::<f32>() {
                if v.is_finite() {
                    pkt.turbo_bar = v.clamp(-1.0, 5.0);
                }
            }
        }
    }

    if saw_rpm {
        Some(pkt)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn outgauge_encode_decode_round_trip() {
        let raw = encode_outgauge_packet(6_450.0, 0.88, 3, 142.5, 1.25);
        let pkt = decode_udp_packet(&raw).expect("valid OutGauge packet");
        assert_eq!(pkt.protocol, SimProtocol::OutGauge);
        assert_eq!(pkt.car_tag_str(), "beam");
        assert!((pkt.rpm - 6_450.0).abs() < 0.01);
        assert!((pkt.throttle - 0.88).abs() < 0.001);
        assert_eq!(pkt.gear, 3);
        assert_eq!(pkt.gear_char, '3');
        assert!((pkt.speed_kmh - 142.5).abs() < 0.05);
        assert!((pkt.turbo_bar - 1.25).abs() < 0.01);
    }

    #[test]
    fn text_and_json_udp_packets_decode_cleanly() {
        let json = br#"{"rpm":7820,"throttle":0.95,"gear":4,"speed":188.2,"turbo":0.9}"#;
        let p1 = decode_udp_packet(json).expect("valid JSON packet");
        assert_eq!(p1.protocol, SimProtocol::GenericText);
        assert!((p1.rpm - 7820.0).abs() < 0.1);
        assert!((p1.throttle - 0.95).abs() < 0.001);
        assert_eq!(p1.gear, 4);
        assert!((p1.speed_kmh - 188.2).abs() < 0.1);

        let kv = b"rpm=3200 throttle=45 gear=-1 speed=14";
        let p2 = decode_udp_packet(kv).expect("valid key=value packet");
        assert!((p2.rpm - 3200.0).abs() < 0.1);
        assert!((p2.throttle - 0.45).abs() < 0.001);
        assert_eq!(p2.gear, 0);
        assert_eq!(p2.gear_char, 'R');

        // Gear truncation guard (256 must clamp to 9, not wrap to 0) & NaN/garbage rejection
        let p3 = decode_udp_packet(b"rpm=4000 gear=256 throttle=NaN").expect("valid rpm");
        assert_eq!(p3.gear, 9);
        assert_eq!(p3.gear_char, '9');
        assert_eq!(p3.throttle, 0.0);

        let junk = [0xFFu8; 92];
        assert!(decode_udp_packet(&junk).is_none());

        // Exactly 92-byte JSON must decode as JSON, not binary OutGauge
        let json_92 = format!(
            "{{\"rpm\":4500,\"throttle\":0.5,\"gear\":2,{:55}}}",
            "\"x\":1"
        );
        assert_eq!(json_92.len(), 92);
        let p4 = decode_udp_packet(json_92.as_bytes()).expect("92-byte JSON");
        assert_eq!(p4.protocol, SimProtocol::GenericText);
        assert!((p4.rpm - 4500.0).abs() < 0.1);
    }

    #[test]
    fn udp_listener_receives_live_outgauge_loopback_packet() {
        let mut rx = SimBridgeReceiver::start(0).expect("bind ephemeral UDP port");
        let port = rx.port();
        assert!(port > 0);
        send_test_outgauge_packet(port, 5_120.0, 0.72, 4, 155.0).expect("send loopback packet");

        let mut snap = SimBridgeSnapshot::default();
        for _ in 0..30 {
            snap = rx.snapshot();
            if snap.packet_count > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(15));
        }
        rx.stop();
        assert!(snap.connected);
        assert_eq!(snap.latest.protocol, SimProtocol::OutGauge);
        assert!((snap.latest.rpm - 5_120.0).abs() < 1.0);
        assert_eq!(snap.latest.gear, 4);
    }
}
