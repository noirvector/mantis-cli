//! Receive-only validation of band switching and RF channel readback.
use std::time::{Duration, Instant};
use mantis::{chips::rtl8821au::Rtl8821au, core::{Channel, ChipDriver}};

fn primary_channel(data: &[u8]) -> Option<u8> {
    if data.len() < 36 || data[0] != 0x80 { return None; }
    let mut ies = &data[36..];
    while ies.len() >= 2 {
        let n = ies[1] as usize;
        if n + 2 > ies.len() { return None; }
        if (ies[0] == 3 || ies[0] == 61) && n >= 1 { return Some(ies[2]); }
        ies = &ies[n+2..];
    }
    None
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut driver, _) = Rtl8821au::open_usb(0x2357,0x0120)?;
    driver.init()?;
    let mut matched_2g = 0;
    let mut matched_5g = 0;
    for number in [11,36,44,100,108,11] {
        driver.set_channel(Channel::new(number))?;
        let hardware = driver.hardware_channel()?;
        if hardware != number { return Err(format!("RF readback mismatch {hardware} != {number}").into()); }
        let until = Instant::now() + Duration::from_secs(3);
        let (mut frames,mut beacons,mut matching,mut other) = (0,0,0,0);
        while Instant::now() < until {
            if let Some(frame) = driver.rx_frame(Duration::from_millis(50))? {
                assert_eq!(frame.channel, number);
                assert_eq!(frame.band, if number <= 14 {0} else {1});
                frames += 1;
                if frame.data.first() == Some(&0x80) {
                    beacons += 1;
                    if let Some(primary) = primary_channel(&frame.data) {
                        if primary == number { matching += 1; } else { other += 1; }
                    }
                }
            }
        }
        if number <= 14 { matched_2g += matching; } else { matched_5g += matching; }
        println!("PASSIVE channel={number} hardware={hardware} valid_frames={frames} beacons={beacons} matching_primary={matching} other_primary={other}");
    }
    driver.shutdown()?;
    if matched_2g == 0 || matched_5g == 0 { return Err("Both bands were not independently identified by beacon primary-channel IEs".into()); }
    println!("PASS: passive 2.4/5 GHz, RF readback, valid FCS, primary-channel verification and return to 2.4 GHz");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn primary_channel_ies_are_checked_for_bounds() {
        let mut f = vec![0;36]; f[0] = 0x80;
        f.extend_from_slice(&[61,1,100]); assert_eq!(primary_channel(&f),Some(100));
        f.pop(); assert_eq!(primary_channel(&f),None);
        assert_eq!(primary_channel(&f[..20]),None);
    }
}
