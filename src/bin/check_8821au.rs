//! Bounded RX-only hardware validation. No TUI, probes, association, or injection.
use std::{collections::HashSet, time::{Duration, Instant}, path::PathBuf};
use mantis::{core::{adapter::{scan_adapters, Adapter}, ChipId, Channel, ChipCaps, TxOptions},
    adapter::shared::SharedAdapter, pipeline::FrameGate, store::FrameStore};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let info = scan_adapters()?.into_iter().find(|a| a.chip == ChipId::Rtl8821au)
        .ok_or("TP-Link 2357:0120 not found")?;
    let mut adapter = Adapter::open(&info)?;
    assert!(Adapter::open(&info).is_err(), "C backend must enforce singleton ownership");
    adapter.init()?;
    adapter.set_monitor_mode()?;
    assert!(!adapter.chip_info().caps.contains(ChipCaps::INJECT));
    assert!(adapter.driver.tx_frame(&[], &TxOptions::default()).is_err());
    assert!(adapter.driver.calibrate().is_err());
    assert!(adapter.driver.set_channel(Channel::new(36).with_bandwidth(mantis::core::Bandwidth::Bw80)).is_err());
    for ch in [6, 1, 11] {
        adapter.driver.set_channel(Channel::new(ch))?;
        let until = Instant::now() + Duration::from_secs(4);
        let (mut frames, mut beacons) = (0, 0);
        let mut bssids = HashSet::new();
        let (mut lo, mut hi) = (0i8, -128i8);
        while Instant::now() < until {
            if let Some(f) = adapter.driver.rx_frame(Duration::from_millis(50))? {
                assert_eq!(f.channel, ch);
                frames += 1;
                lo = lo.min(f.rssi); hi = hi.max(f.rssi);
                if f.data.first() == Some(&0x80) && f.data.len() >= 36 {
                    beacons += 1;
                    bssids.insert(f.data[16..22].to_vec());
                }
            }
        }
        println!("DIRECT channel={ch} valid_frames={frames} beacons={beacons} bssids={} rssi={lo}..{hi}", bssids.len());
        assert!(frames > 0, "no valid frames received");
    }
    adapter.close()?;
    adapter.close()?; // idempotent cleanup
    drop(adapter);

    let store = FrameStore::new();
    let path = std::env::args().nth(1).map(PathBuf::from);
    let gate = FrameGate::new(store.clone(), path);
    let shared = SharedAdapter::spawn(&info, gate.clone(), store, |s| println!("{s}"))?;
    shared.set_channel(6)?;
    std::thread::sleep(Duration::from_secs(4));
    shared.stop_rx();
    std::thread::sleep(Duration::from_millis(150));
    let before = gate.stats().frames_received;
    println!("PIPELINE initial_frames={before}");
    assert!(before > 0);
    shared.start_rx();
    shared.set_channel(1)?;
    std::thread::sleep(Duration::from_secs(4));
    shared.stop_rx();
    std::thread::sleep(Duration::from_millis(150));
    let after = gate.stats().frames_received;
    println!("PIPELINE after_restart={after} parsed={} beacons={}", gate.stats().frames_parsed, gate.stats().beacon_count);
    assert!(after > before, "restarted RX pipeline did not receive frames");
    shared.shutdown();
    println!("PASS: USB lifecycle, passive RX, channel switching, FCS filtering, TX rejection, pipeline and restart");
    Ok(())
}
