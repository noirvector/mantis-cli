//! Active discovery diagnostic: verifies a target's beacon on-air, then injects
//! directed Probe Requests through the general `tx_frame` path and listens for
//! directed responses. Transmit only against networks you own or are authorised
//! to test.
use std::{thread, time::{Duration, Instant}};
use mantis::{chips::rtl8821au::Rtl8821au, core::{Channel, ChipDriver, MacAddress, TxOptions}};

// 2.4 GHz 1-13 or one of these 5 GHz channels (20 MHz), matching the driver.
const CH_5GHZ: &[u8] = &[36,40,44,48,52,56,60,64,100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165];

/// Build a directed Probe Request (DA/BSSID = target) with a supported-rates IE.
fn build_probe(target: &[u8; 6], source: &[u8; 6], ssid: &[u8], seq: u16) -> Vec<u8> {
    let mut f = vec![0u8; 26 + ssid.len() + 10];
    f[0] = 0x40;
    f[4..10].copy_from_slice(target);
    f[10..16].copy_from_slice(source);
    f[16..22].copy_from_slice(target);
    f[22] = (seq << 4) as u8;
    f[23] = (seq >> 4) as u8;
    f[25] = ssid.len() as u8;
    f[26..26 + ssid.len()].copy_from_slice(ssid);
    f[26 + ssid.len()..].copy_from_slice(&[1, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24]);
    f
}

#[derive(Debug, PartialEq)]
struct Target { bssid: [u8; 6], ssid: Vec<u8>, channel: u8, run: bool }

fn parse_args(args: &[String]) -> Result<Target, String> {
    let (mut bssid, mut ssid, mut channel, mut run) = (None, None, None, false);
    let mut args = args.iter();
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--run" if !run => run = true,
            "--ssid" if ssid.is_none() => {
                let value = args.next().ok_or("missing SSID")?.as_bytes().to_vec();
                if value.is_empty() || value.len() > 32 { return Err("SSID must contain 1-32 bytes".into()); }
                ssid = Some(value);
            }
            "--bssid" if bssid.is_none() => {
                let value = args.next().ok_or("missing BSSID")?;
                let parts: Vec<_> = value.split(':').collect();
                if parts.len() != 6 || parts.iter().any(|p| p.len() != 2) { return Err("invalid BSSID".into()); }
                let mut bytes = [0; 6];
                for (i, p) in parts.iter().enumerate() { bytes[i] = u8::from_str_radix(p, 16).map_err(|_| "invalid BSSID")?; }
                if bytes == [0; 6] || bytes[0] & 1 != 0 { return Err("unicast nonzero BSSID required".into()); }
                bssid = Some(bytes);
            }
            "--channel" if channel.is_none() => {
                let value: u8 = args.next().ok_or("missing channel")?.parse().map_err(|_| "invalid channel")?;
                if !((1..=13).contains(&value) || CH_5GHZ.contains(&value)) {
                    return Err("channel must be 2.4 GHz (1-13) or a supported 5 GHz channel".into());
                }
                channel = Some(value);
            }
            _ => return Err(format!("unknown or repeated option: {flag}")),
        }
    }
    Ok(Target { bssid: bssid.ok_or("--bssid required")?, ssid: ssid.ok_or("--ssid required")?,
        channel: channel.ok_or("--channel required")?, run })
}

fn has_ssid(frame: &[u8], ssid: &[u8]) -> bool {
    if frame.len() < 36 { return false; }
    let mut tags = &frame[36..];
    while tags.len() >= 2 {
        let size = tags[1] as usize;
        if size + 2 > tags.len() { return false; }
        if tags[0] == 0 { return &tags[2..2 + size] == ssid; }
        tags = &tags[2 + size..];
    }
    false
}

fn is_beacon(frame: &[u8], target: &Target) -> bool {
    frame.len() >= 36 && frame[0] == 0x80 && frame[10..16] == target.bssid
        && frame[16..22] == target.bssid && has_ssid(frame, &target.ssid)
}

fn is_response(frame: &[u8], target: &Target, source: &[u8; 6]) -> bool {
    frame.len() >= 36 && frame[0] == 0x50 && frame[4..10] == *source
        && frame[10..16] == target.bssid && frame[16..22] == target.bssid
        && has_ssid(frame, &target.ssid)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.is_empty() || args == ["--help"] {
        println!("mantis-tx-lab --ssid NAME --bssid XX:XX:XX:XX:XX:XX --channel <2.4/5GHz> [--run]");
        println!("The target's beacon must be received on-air before any transmission.");
        println!("No --run: dry run, no USB access. With --run: sends directed Probe Requests.");
        return Ok(());
    }
    let target = parse_args(&args)?;
    println!("Target: {} / {} / channel {}", String::from_utf8_lossy(&target.ssid), MacAddress::new(target.bssid), target.channel);
    if !target.run { println!("DRY RUN: no USB access or transmissions."); return Ok(()); }
    let (mut driver, _) = Rtl8821au::open_usb(0x2357, 0x0120)?;
    driver.init()?;
    let mut source = [0; 6];
    getrandom::getrandom(&mut source).map_err(|e| format!("diagnostic MAC generation failed: {e}"))?;
    source[0] = (source[0] & 0xfc) | 2;
    driver.set_mac(MacAddress::new(source))?;
    driver.set_channel(Channel::new(target.channel))?;
    let until = Instant::now() + Duration::from_secs(10);
    let mut verified = false;
    while Instant::now() < until {
        if let Some(frame) = driver.rx_frame(Duration::from_millis(50))? {
            if is_beacon(&frame.data, &target) { verified = true; break; }
        }
    }
    if !verified { return Err("Target beacon not verified; no transmission attempted".into()); }
    println!("Verified target beacon. Diagnostic MAC={}", MacAddress::new(source));
    println!("Registers: TXPKT_EMPTY TXDMA_STATUS TXPAUSE CR RQPN FIFOPAGE_CTRL_2 TXDMA_PQ_MAP");
    println!("BEFORE {:x?}", driver.tx_diagnostics()?);
    let (mut accepted, mut replies) = (0, 0);
    for seq in 1..=3u16 {
        let began = Instant::now();
        let probe = build_probe(&target.bssid, &source, &target.ssid, seq);
        match driver.tx_frame(&probe, &TxOptions::default()) {
            Ok(()) => { accepted += 1; println!("Probe {seq}: USB accepted (not RF proof)"); }
            Err(e) => { eprintln!("Probe {seq}: {e}"); break; }
        }
        let until = Instant::now() + Duration::from_secs(1);
        while Instant::now() < until {
            if let Some(frame) = driver.rx_frame(Duration::from_millis(50))? {
                if is_response(&frame.data, &target, &source) {
                    replies += 1;
                    println!("DIRECT_RESPONSE from target to diagnostic MAC; RSSI={} dBm", frame.rssi);
                }
            }
        }
        if let Some(remaining) = Duration::from_millis(1100).checked_sub(began.elapsed()) { thread::sleep(remaining); }
    }
    let registers = driver.tx_diagnostics()?;
    println!("AFTER {:x?}", registers);
    println!("RX_IDLE [retained, dropped, queued] = {:?}", driver.rx_diagnostics()?);
    if registers[2] != 0xff { return Err("TXPAUSE readback did not confirm paused queues".into()); }
    driver.shutdown()?;
    println!("RESULT usb_accepted={accepted} direct_responses={replies}; TXPAUSE readback=0xff.");
    if replies == 0 { return Err("No directed response: over-air TX remains unverified".into()); }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    unsafe extern "C" {
        fn wk8821_build_probe(target: *const u8, source: *const u8, ssid: *const u8,
            ssid_len: u32, sequence: u32, frame: *mut u8, capacity: u32) -> i32;
        fn rtl_tx_build_packet(frame: *const u8, len: i32, rate: u8, queue: u8,
            packet: *mut u8, capacity: i32) -> i32;
    }
    fn args(extra: &[&str]) -> Vec<String> {
        ["--ssid", "TestAP", "--bssid", "02:00:00:00:00:01", "--channel", "6"]
            .iter().chain(extra.iter()).map(|s| s.to_string()).collect()
    }
    fn target() -> Target { parse_args(&args(&[])).unwrap() }
    #[test]
    fn cli_defaults_to_dry_run_and_rejects_bad_targets() {
        assert!(!target().run);
        assert!(parse_args(&args(&["--run"])).unwrap().run);
        assert!(parse_args(&args(&["--run", "--run"])).is_err());
        assert!(parse_args(&args(&["--frame", "c0"])).is_err());
        for (index, invalid) in [(1,""), (3,"ff:ff:ff:ff:ff:ff"), (3,"00:00:00:00:00:00"), (3,"02:0:00:00:00:01"), (5,"200")] {
            let mut a = args(&[]); a[index] = invalid.into(); assert!(parse_args(&a).is_err());
        }
    }
    #[test]
    fn response_must_match_both_addresses_and_ssid() {
        let t = target(); let source = [2,0,0,0,0,2];
        let mut f = vec![0; 36]; f[0] = 0x50;
        f[4..10].copy_from_slice(&source); f[10..16].copy_from_slice(&t.bssid); f[16..22].copy_from_slice(&t.bssid);
        f.extend_from_slice(&[0, t.ssid.len() as u8]); f.extend_from_slice(&t.ssid);
        assert!(is_response(&f, &t, &source));
        f[4] ^= 1; assert!(!is_response(&f, &t, &source));
        f[4] ^= 1; f[10] ^= 1; assert!(!is_response(&f, &t, &source));
        f[10] ^= 1; *f.last_mut().unwrap() ^= 1; assert!(!is_response(&f, &t, &source));
        f.truncate(37); assert!(!is_response(&f, &t, &source));
    }
    #[test]
    fn native_builder_only_produces_probe_requests_and_checks_bounds() {
        let t = target(); let source = [2,0,0,0,0,2];
        for size in 1..=32 {
            let ssid = vec![b'X'; size]; let mut frame = [0xa5; 80];
            let len = unsafe { wk8821_build_probe(t.bssid.as_ptr(), source.as_ptr(), ssid.as_ptr(), size as u32, 0xabc, frame.as_mut_ptr(), 80) };
            assert_eq!(len, (36 + size) as i32);
            assert_eq!(frame[0], 0x40); assert_eq!(frame[1], 0);
            assert_eq!(&frame[4..10], &t.bssid); assert_eq!(&frame[10..16], &source);
            assert_eq!(&frame[16..22], &t.bssid); assert_eq!(&frame[22..24], &[0xc0,0xab]);
            assert_eq!(&frame[24..26], &[0,size as u8]);
            assert!(frame[len as usize..].iter().all(|b| *b == 0xa5));
        }
        let mut frame = [0xa5; 80];
        let rc = unsafe { wk8821_build_probe(t.bssid.as_ptr(), source.as_ptr(), t.ssid.as_ptr(), t.ssid.len() as u32, 1, frame.as_mut_ptr(), 1) };
        assert!(rc < 0); assert_eq!(frame, [0xa5; 80]);
        let rc = unsafe { wk8821_build_probe(t.bssid.as_ptr(), source.as_ptr(), t.ssid.as_ptr(), 33, 1, frame.as_mut_ptr(), 80) };
        assert!(rc < 0); assert_eq!(frame, [0xa5; 80]);
    }

    #[test]
    fn tx_descriptor_matches_linux_legacy_rate_sequence_and_checksum_fields() {
        let mut frame = [0u8; 26];
        frame[0] = 0x40;
        frame[22] = 0xc0;
        frame[23] = 0xab;
        for (rate, expected_id) in [(0u8,8u32), (3,8), (4,7), (11,7)] {
            let mut packet = [0xa5u8; 80];
            let len = unsafe { rtl_tx_build_packet(frame.as_ptr(), 26, rate, 0x12, packet.as_mut_ptr(), 80) };
            assert_eq!(len, 66);
            let dw = |offset| u32::from_le_bytes(packet[offset..offset+4].try_into().unwrap());
            assert_eq!(dw(0) & 0xffff, 26);
            assert_eq!((dw(0) >> 16) & 0xff, 40);
            assert_eq!((dw(0) >> 26) & 3, 3);
            assert_eq!(dw(0) >> 31, 1);
            assert_eq!((dw(4) >> 8) & 0x1f, 0x12);
            assert_eq!((dw(4) >> 16) & 0x1f, expected_id);
            assert_eq!(dw(16) & 0x7f, u32::from(rate));
            assert_eq!((dw(32) >> 15) & 1, 0);
            assert_eq!((dw(36) >> 12) & 0xfff, 0xabc);
            let checksum = packet[..32].chunks_exact(2).fold(0u16, |cs, v| cs ^ u16::from_le_bytes([v[0],v[1]]));
            assert_eq!(checksum, 0);
            assert_eq!(&packet[40..66], &frame);
            assert!(packet[66..].iter().all(|b| *b == 0xa5));
        }
    }

    #[test]
    fn tx_serializer_rejects_invalid_buffers_before_writing() {
        let frame = [0u8; 26]; let mut packet = [0xa5u8; 80];
        for (len, capacity) in [(0,80),(-1,80),(4097,80),(26,65)] {
            let rc = unsafe { rtl_tx_build_packet(frame.as_ptr(), len, 4, 0x12, packet.as_mut_ptr(), capacity) };
            assert!(rc < 0); assert_eq!(packet, [0xa5; 80]);
        }
        let rc = unsafe { rtl_tx_build_packet(std::ptr::null(), 26, 4, 0x12, packet.as_mut_ptr(), 80) };
        assert!(rc < 0); assert_eq!(packet, [0xa5; 80]);
    }
}
