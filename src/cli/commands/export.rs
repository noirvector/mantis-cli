//! Export command: /export [pcap|hccapx|hc22000|csv] [filename]

use crate::engine::export;
use super::{Ctx, local_datetime_file_stamp};

/// /export [format] [filename]
pub fn run(ctx: &mut Ctx, args: &str) {
    let args = args.trim();

    // Check scanner is running (store has data only if scanner has been started)
    {
        let state = ctx.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.focus_stack.find_by_name("scanner").is_none() {
            drop(state);
            ctx.layout.print(&format!("  {} No scan data to export. Run {} first.",
                prism::s().yellow().paint("!"),
                prism::s().cyan().paint("/scan")));
            return;
        }
    }

    let store = ctx.store.clone();

    let parts: Vec<&str> = args.split_whitespace().collect();
    let format = parts.first().copied().unwrap_or("");
    let stamp = local_datetime_file_stamp();
    let default_base = format!("mantis-{stamp}");

    match format {
        "pcap" => {
            let handshakes = store.with_capture_db_read(|db| db.handshakes().to_vec());
            if handshakes.is_empty() {
                ctx.layout.print(&format!("  {} No handshakes captured. PCAP export requires captured handshake data.",
                    prism::s().yellow().paint("!")));
                return;
            }
            let filename = parts.get(1).map(|s| s.to_string())
                .unwrap_or_else(|| format!("{default_base}.pcap"));
            let beacon_frames = std::collections::HashMap::new();
            match export::export_all(".", &filename.trim_end_matches(".pcap"), &handshakes, &beacon_frames) {
                Ok(result) => {
                    if let Some(ref stats) = result.pcap_stats {
                        ctx.layout.print(&format!("  {} PCAP exported: {} ({} packets, {} bytes)",
                            prism::s().green().paint("\u{2713}"),
                            prism::s().bold().paint(&stats.path),
                            stats.packets, stats.bytes));
                    }
                    if result.hc22000_count > 0 {
                        ctx.layout.print(&format!("  {} hc22000 also written ({} entries)",
                            prism::s().green().paint("\u{2713}"), result.hc22000_count));
                    }
                    if result.hccapx_count > 0 {
                        ctx.layout.print(&format!("  {} hccapx also written ({} records)",
                            prism::s().green().paint("\u{2713}"), result.hccapx_count));
                    }
                }
                Err(e) => {
                    ctx.layout.print(&format!("  {} Export failed: {}",
                        prism::s().red().paint("!"), e));
                }
            }
        }
        "hccapx" => {
            let handshakes = store.with_capture_db_read(|db| db.handshakes().to_vec());
            if handshakes.is_empty() {
                ctx.layout.print(&format!("  {} No handshakes captured.",
                    prism::s().yellow().paint("!")));
                return;
            }
            let filename = parts.get(1).map(|s| s.to_string())
                .unwrap_or_else(|| format!("{default_base}.hccapx"));
            let beacon_frames = std::collections::HashMap::new();
            match export::export_all(".", &filename.trim_end_matches(".hccapx"), &handshakes, &beacon_frames) {
                Ok(result) => {
                    ctx.layout.print(&format!("  {} hccapx exported: {} records to {}",
                        prism::s().green().paint("\u{2713}"),
                        result.hccapx_count,
                        prism::s().bold().paint(&filename)));
                }
                Err(e) => {
                    ctx.layout.print(&format!("  {} Export failed: {}",
                        prism::s().red().paint("!"), e));
                }
            }
        }
        "hc22000" | "22000" => {
            let handshakes = store.with_capture_db_read(|db| db.handshakes().to_vec());
            if handshakes.is_empty() {
                ctx.layout.print(&format!("  {} No handshakes captured.",
                    prism::s().yellow().paint("!")));
                return;
            }
            let filename = parts.get(1).map(|s| s.to_string())
                .unwrap_or_else(|| format!("{default_base}.hc22000"));
            let beacon_frames = std::collections::HashMap::new();
            match export::export_all(".", &filename.trim_end_matches(".hc22000"), &handshakes, &beacon_frames) {
                Ok(result) => {
                    ctx.layout.print(&format!("  {} hc22000 exported: {} entries ({} PMKID, {} EAPOL) to {}",
                        prism::s().green().paint("\u{2713}"),
                        result.hc22000_count,
                        result.pmkid_count,
                        result.hc22000_count - result.pmkid_count,
                        prism::s().bold().paint(&filename)));
                }
                Err(e) => {
                    ctx.layout.print(&format!("  {} Export failed: {}",
                        prism::s().red().paint("!"), e));
                }
            }
        }
        "csv" => {
            // Gather every tab's data. APs/clients/probes/channels/handshakes
            // live in the store; events are accumulated in the scanner module.
            let aps: Vec<_> = store.get_aps().into_values().collect();
            let stations: Vec<_> = store.get_stations().into_values().collect();
            let probes = store.get_probes();
            let channels: Vec<_> = store.get_channel_stats().into_values().collect();
            let handshakes = store.with_capture_db_read(|db| db.handshakes().to_vec());
            let events = {
                let state = ctx.state.lock().unwrap_or_else(|e| e.into_inner());
                state.focus_stack
                    .find_as::<crate::cli::scanner::ScannerModule>("scanner")
                    .map(|m| m.events())
                    .unwrap_or_default()
            };

            if aps.is_empty() && stations.is_empty() && probes.is_empty()
                && channels.is_empty() && events.is_empty() && handshakes.is_empty()
            {
                ctx.layout.print(&format!("  {} No scan data to export yet.",
                    prism::s().yellow().paint("!")));
                return;
            }

            // Base name: strip a trailing .csv from the supplied name, else default.
            let base = parts.get(1)
                .map(|s| s.trim_end_matches(".csv").to_string())
                .unwrap_or_else(|| default_base.clone());

            match export_csv_bundle(&base, &aps, &stations, &probes, &channels, &events, &handshakes) {
                Ok(written) => {
                    ctx.layout.print(&format!("  {} CSV bundle exported ({} files):",
                        prism::s().green().paint("\u{2713}"), written.len()));
                    for (path, rows) in &written {
                        ctx.layout.print(&format!("      {}  {} rows",
                            prism::s().bold().paint(path), rows));
                    }
                }
                Err(e) => {
                    ctx.layout.print(&format!("  {} CSV export failed: {}",
                        prism::s().red().paint("!"), e));
                }
            }
        }
        "" => {
            ctx.layout.print(&format!("\n  {} Usage:",
                prism::s().cyan().bold().paint("/export")));
            ctx.layout.print(&format!("    {}  Export handshakes as PCAP (aircrack-ng)",
                prism::s().dim().paint("/export pcap [filename]")));
            ctx.layout.print(&format!("    {}  Export for hashcat (-m 2500)",
                prism::s().dim().paint("/export hccapx [filename]")));
            ctx.layout.print(&format!("    {}  Export for hashcat (-m 22000)",
                prism::s().dim().paint("/export hc22000 [filename]")));
            ctx.layout.print(&format!("    {}  Export every tab as a CSV bundle (APs, clients, devices, probes, channels, events, handshakes)",
                prism::s().dim().paint("/export csv [name]")));
            ctx.layout.print("");
        }
        _ => {
            ctx.layout.print(&format!("  {} Unknown export format: {}. Options: pcap, hccapx, hc22000, csv",
                prism::s().red().paint("!"), format));
        }
    }
}

/// Escape one CSV field: quote it when it contains a comma, quote or newline.
fn csv_field(v: &str) -> String {
    if v.contains(',') || v.contains('"') || v.contains('\n') || v.contains('\r') {
        format!("\"{}\"", v.replace('"', "\"\""))
    } else {
        v.to_string()
    }
}

/// Write one CSV file (header + rows). Returns (path, data-row count).
fn write_csv(path: &str, header: &str, rows: &[String])
    -> std::result::Result<(String, usize), std::io::Error>
{
    use std::io::Write;
    let mut file = std::fs::File::create(path)?;
    writeln!(file, "{header}")?;
    for r in rows {
        writeln!(file, "{r}")?;
    }
    file.flush()?;
    Ok((path.to_string(), rows.len()))
}

/// Write a CSV file per scanner tab, sharing one base name.
/// Produces `<base>-aps.csv`, `-clients.csv`, `-devices.csv`, `-probes.csv`,
/// `-channels.csv`, `-events.csv` and `-handshakes.csv`.
#[allow(clippy::too_many_arguments)]
fn export_csv_bundle(
    base: &str,
    aps: &[crate::store::Ap],
    stations: &[crate::store::Station],
    probes: &[crate::store::ProbeReq],
    channels: &[crate::store::ChannelStats],
    events: &[crate::store::ScanEvent],
    handshakes: &[crate::engine::capture::Handshake],
) -> std::result::Result<Vec<(String, usize)>, std::io::Error> {
    let mut written = Vec::new();

    // --- APs ---
    let rows: Vec<String> = aps.iter().map(|ap| format!(
        "{},{},{},{},{:?},{},{:?},{}",
        ap.bssid, csv_field(&ap.ssid), ap.channel, ap.rssi,
        ap.security, csv_field(&ap.vendor), ap.wifi_gen, ap.client_count,
    )).collect();
    written.push(write_csv(&format!("{base}-aps.csv"),
        "BSSID,SSID,Channel,RSSI,Security,Vendor,WiFiGen,Clients", &rows)?);

    // --- Clients (stations) ---
    let rows: Vec<String> = stations.iter().map(|s| format!(
        "{},{},{},{},{},{},{},{},{},{},{:?},{},{},{},{},{}",
        s.mac,
        s.bssid.map(|b| b.to_string()).unwrap_or_default(),
        s.is_associated, s.rssi, s.rssi_best, s.snr, s.last_channel,
        s.frame_count, s.data_bytes, csv_field(&s.vendor), s.wifi_gen,
        s.is_randomized, s.power_save, s.probe_ssid_count,
        csv_field(&s.last_probe_ssid), s.last_seen.elapsed().as_secs(),
    )).collect();
    written.push(write_csv(&format!("{base}-clients.csv"),
        "MAC,BSSID,Associated,RSSI,RSSIBest,SNR,Channel,Frames,DataBytes,Vendor,WiFiGen,Randomized,PowerSave,ProbeSSIDs,LastProbeSSID,AgeSec",
        &rows)?);

    // --- Devices (stations + passive classification) ---
    let rows: Vec<String> = stations.iter().map(|s| {
        let dc = crate::store::classify_station(s);
        format!(
            "{},{},{},{},{},{},{},{},{:?},{},{}",
            s.mac, csv_field(dc.category.label()), dc.confidence.label(),
            csv_field(dc.reason), csv_field(&s.vendor),
            s.bssid.map(|b| b.to_string()).unwrap_or_default(),
            s.rssi, s.last_channel, s.wifi_gen, s.is_randomized,
            s.last_seen.elapsed().as_secs(),
        )
    }).collect();
    written.push(write_csv(&format!("{base}-devices.csv"),
        "MAC,Category,Confidence,Reason,Vendor,BSSID,RSSI,Channel,WiFiGen,Randomized,AgeSec",
        &rows)?);

    // --- Probes ---
    let rows: Vec<String> = probes.iter().map(|p| format!(
        "{},{},{},{},{},{}",
        p.sta_mac, csv_field(&p.ssid), p.rssi, p.channel, p.count,
        p.last_seen.elapsed().as_secs(),
    )).collect();
    written.push(write_csv(&format!("{base}-probes.csv"),
        "StationMAC,SSID,RSSI,Channel,Count,AgeSec", &rows)?);

    // --- Channels ---
    let rows: Vec<String> = channels.iter().map(|c| format!(
        "{},{},{},{},{},{:.1},{},{:.3},{:.1}",
        c.channel, c.band, c.ap_count, c.sta_count, c.frame_count,
        c.fps, c.noise_floor, c.retry_rate, c.utilization_pct,
    )).collect();
    written.push(write_csv(&format!("{base}-channels.csv"),
        "Channel,Band,APs,Stations,Frames,FPS,NoiseFloor,RetryRate,UtilizationPct",
        &rows)?);

    // --- Events ---
    let rows: Vec<String> = events.iter().map(|e| format!(
        "{},{:.3},{},{},{},{},{}",
        e.seq, e.timestamp.as_secs_f32(), csv_field(e.event_type.label()),
        e.source, e.target, e.channel, e.rssi,
    )).collect();
    written.push(write_csv(&format!("{base}-events.csv"),
        "Seq,TimestampSec,Type,Source,Target,Channel,RSSI", &rows)?);

    // --- Handshakes ---
    let rows: Vec<String> = handshakes.iter().map(|h| format!(
        "{},{},{},{:?},{},{},{},{},{},{}",
        h.ap_mac, h.sta_mac, csv_field(&h.ssid), h.quality,
        h.has_m1, h.has_m2, h.has_m3, h.has_m4, h.has_pmkid, h.key_version,
    )).collect();
    written.push(write_csv(&format!("{base}-handshakes.csv"),
        "APMac,ClientMac,SSID,Quality,HasM1,HasM2,HasM3,HasM4,HasPMKID,KeyVersion",
        &rows)?);

    Ok(written)
}
