//! RTL8821AU (1T1R 802.11ac) backend for TP-Link 2357:0120, matching the
//! RTL8812AU feature set: monitor RX plus frame injection on 2.4 and 5 GHz.
//! Uses the vendored GPL-2.0 rtl8821au-macos driver; opt in with `rtl8821au`.
//! Like the 8812au driver, only 20 MHz is actually tuned (40/80 MHz are declared
//! for discovery parity but remain a vendored placeholder) and IQ/LC calibration
//! is not wired (`calibrate()` is a no-op).
use std::{collections::VecDeque, ffi::c_void, ptr::NonNull, time::{Duration, SystemTime, UNIX_EPOCH}};
use crate::core::{Band, Bandwidth, Channel, ChipDriver, Error, MacAddress, Result};
use crate::core::adapter::UsbEndpoints;
use crate::core::chip::{ChipCaps, ChipId, ChipInfo};
use crate::core::error::InitStage;
use crate::core::frame::{RxFrame, TxOptions, TxRate};

// QSEL (hal_com.h) — same values the RTL8812AU driver injects with.
const QSLT_BE: u8 = 0x00;
const QSLT_VO: u8 = 0x06;
const QSLT_MGNT: u8 = 0x12;

/// DESC_RATE index for the C injector: 0-3 CCK, 4-11 OFDM, 12+ HT/VHT.
/// Mirrors `tx_rate_to_hw` in the RTL8812AU driver (HT/VHT fall back to OFDM 6M
/// on this legacy backend; CCK is invalid on 5 GHz and falls back to OFDM 6M).
fn tx_rate_hw(rate: &TxRate, channel: u8) -> u8 {
    let idx = match rate {
        TxRate::Cck1m => 0x00, TxRate::Cck2m => 0x01, TxRate::Cck5_5m => 0x02, TxRate::Cck11m => 0x03,
        TxRate::Ofdm6m => 0x04, TxRate::Ofdm9m => 0x05, TxRate::Ofdm12m => 0x06, TxRate::Ofdm18m => 0x07,
        TxRate::Ofdm24m => 0x08, TxRate::Ofdm36m => 0x09, TxRate::Ofdm48m => 0x0A, TxRate::Ofdm54m => 0x0B,
        _ => 0x04,
    };
    if channel > 14 && idx <= 0x03 { 0x04 } else { idx }
}

#[link(name = "mantis_8821au", kind = "static")]
unsafe extern "C" {
    fn wk8821_open(vid: u16, pid: u16, out: *mut *mut c_void) -> i32;
    fn wk8821_close(handle: *mut c_void);
    fn wk8821_init(handle: *mut c_void, channel: i32) -> i32;
    fn wk8821_channel(handle: *mut c_void, channel: i32) -> i32;
    fn wk8821_channel_readback(handle: *mut c_void) -> i32;
    fn wk8821_mac(handle: *mut c_void, mac: *const u8) -> i32;
    fn wk8821_rx_status(handle: *mut c_void, out: *mut std::ffi::c_ulong) -> i32;
    fn wk8821_tx(handle: *mut c_void, frame: *const u8, len: i32, rate: u8, qsel: u8) -> i32;
    fn wk8821_set_txpwr(handle: *mut c_void, idx: i32) -> i32;
    fn wk8821_tx_status(handle: *mut c_void, out: *mut u32) -> i32;
    fn wk8821_poll(handle: *mut c_void, ms: i32,
        cb: unsafe extern "C" fn(*const u8, u32, i32, i32, *mut c_void), ctx: *mut c_void) -> std::ffi::c_long;
}

// Standard 20 MHz primary channels, 5 GHz including DFS. RX and TX use the same
// list; transmitting on DFS channels is the caller's responsibility to authorise.
const CH_5GHZ: &[u8] = &[36,40,44,48,52,56,60,64,100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165];

fn supported_channel(ch: Channel) -> bool {
    ch.bandwidth == Bandwidth::Bw20 && ch.center_freq_mhz == Channel::new(ch.number).center_freq_mhz
        && ((ch.band == Band::Band2g && (1..=13).contains(&ch.number))
            || (ch.band == Band::Band5g && CH_5GHZ.contains(&ch.number)))
}

pub struct Rtl8821au {
    handle: Option<NonNull<c_void>>,
    initialized: bool,
    channel: u8,
    channels: Vec<Channel>,
    mac: MacAddress,
    pending: VecDeque<RxFrame>,
}

// libusb handles may move between threads. ChipDriver operations require &mut;
// SharedAdapter serializes them with its mutex. The C bridge enforces singleton
// ownership of its global RX engine, and callbacks are synchronous and copied.
unsafe impl Send for Rtl8821au {}

impl Rtl8821au {
    pub fn hardware_channel(&self) -> Result<u8> {
        let value = unsafe { wk8821_channel_readback(self.ready()?) };
        if value <= 0 || value > 177 { return Err(Error::UsbTransferFailed { endpoint: 0, reason: format!("invalid RF channel readback: {value}") }); }
        Ok(value as u8)
    }
    pub fn rx_diagnostics(&self) -> Result<[std::ffi::c_ulong; 3]> {
        let mut counters = [0; 3];
        Self::check(unsafe { wk8821_rx_status(self.ready()?, counters.as_mut_ptr()) }, InitStage::RegisterAccess)?;
        Ok(counters)
    }
    /// Read-only TX register snapshot used by the `mantis-tx-lab` diagnostic.
    /// Register reads are not proof of over-air delivery.
    pub fn tx_diagnostics(&self) -> Result<[u32; 7]> {
        let mut registers = [0; 7];
        Self::check(unsafe { wk8821_tx_status(self.ready()?, registers.as_mut_ptr()) }, InitStage::RegisterAccess)?;
        Ok(registers)
    }
    pub fn open_usb(vid: u16, pid: u16) -> Result<(Self, UsbEndpoints)> {
        let mut raw = std::ptr::null_mut();
        let rc = unsafe { wk8821_open(vid, pid, &mut raw) };
        if rc == -6 { return Err(Error::Usb(rusb::Error::Busy)); } // LIBUSB_ERROR_BUSY
        Self::check(rc, InitStage::UsbEnumeration)?;
        let handle = NonNull::new(raw).ok_or(Error::NoAdapter)?;
        Ok((Self {
            handle: Some(handle), initialized: false, channel: 6,
            channels: (1..=13).chain(CH_5GHZ.iter().copied()).map(Channel::new).collect(), mac: MacAddress::ZERO,
            pending: VecDeque::new(),
        }, UsbEndpoints { bulk_in: 0x84, bulk_out: 0x09, bulk_out_all: vec![0x05,0x06,0x08,0x09] }))
    }
    fn check(rc: i32, stage: InitStage) -> Result<()> {
        if rc == 0 { Ok(()) } else { Err(Error::ChipInitFailed {
            chip: "RTL8821AU".into(), stage, reason: format!("C backend returned {rc}"),
        }) }
    }
    fn raw(&self) -> Result<*mut c_void> {
        self.handle.map(NonNull::as_ptr).ok_or(Error::AdapterNotInitialized)
    }
    fn ready(&self) -> Result<*mut c_void> {
        if !self.initialized { return Err(Error::AdapterNotInitialized); }
        self.raw()
    }
}

// Hardware appends FCS in monitor mode. Validate before stripping it: even
// incorrectly flagged packets must not introduce phantom APs into the store.
fn valid_fcs(bytes: &[u8]) -> bool {
    let mut crc = !0u32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 { crc = (crc >> 1) ^ (0xedb88320u32 & (0u32.wrapping_sub(crc & 1))); }
    }
    crc == 0xdebb20e3
}

struct Batch<'a> { queue: &'a mut VecDeque<RxFrame>, channel: u8, timestamp: Duration }
unsafe extern "C" fn receive(data: *const u8, len: u32, rssi: i32, bad: i32, ctx: *mut c_void) {
    if data.is_null() || ctx.is_null() || !(14..=65535).contains(&len) || bad != 0 { return; }
    // Both pointers are borrowed exclusively for this synchronous C callback.
    let bytes = unsafe { std::slice::from_raw_parts(data, len as usize) };
    if !valid_fcs(bytes) { return; }
    let batch = unsafe { &mut *(ctx as *mut Batch<'_>) };
    if batch.queue.len() >= 512 { return; }
    batch.queue.push_back(RxFrame {
        data: bytes[..bytes.len()-4].to_vec(), rssi: rssi.clamp(-128, 0) as i8,
        channel: batch.channel, band: if batch.channel <= 14 { 0 } else { 1 }, timestamp: batch.timestamp,
        ..Default::default()
    });
}

impl ChipDriver for Rtl8821au {
    fn init(&mut self) -> Result<()> {
        if self.initialized { return Ok(()); }
        Self::check(unsafe { wk8821_init(self.raw()?, self.channel.into()) }, InitStage::HardwareSetup)?;
        self.initialized = true;
        Ok(())
    }
    fn shutdown(&mut self) -> Result<()> {
        if let Some(handle) = self.handle.take() { unsafe { wk8821_close(handle.as_ptr()); } }
        self.initialized = false;
        self.pending.clear();
        Ok(())
    }
    fn chip_info(&self) -> ChipInfo {
        // HT/VHT/BW40/BW80 are declared for discovery parity with the 8812au, but
        // only 20 MHz is actually tuned (see set_channel and the module docs).
        ChipInfo { name: "RTL8821AU 802.11ac (1T1R)", chip: ChipId::Rtl8821au,
            caps: ChipCaps::MONITOR | ChipCaps::INJECT | ChipCaps::BAND_2G | ChipCaps::BAND_5G
                | ChipCaps::HT | ChipCaps::VHT | ChipCaps::BW40 | ChipCaps::BW80,
            vid: 0x2357, pid: 0x0120, rfe_type: 0, bands: vec![Band::Band2g, Band::Band5g],
            max_tx_power_dbm: 20, firmware_version: "rtl8821au-macos".into() }
    }
    fn set_channel(&mut self, ch: Channel) -> Result<()> {
        if !supported_channel(ch) {
            return Err(Error::UnsupportedChannel { channel: ch.number, chip: "RTL8821AU 2.4/5GHz, 20MHz".into() });
        }
        let raw = self.ready()?;
        if self.channel != ch.number {
            self.pending.clear();
            Self::check(unsafe { wk8821_channel(raw, ch.number.into()) }, InitStage::ChannelSwitch)?;
            self.channel = ch.number;
        }
        Ok(())
    }
    fn supported_channels(&self) -> &[Channel] { &self.channels }
    fn set_monitor_mode(&mut self) -> Result<()> { self.ready().map(|_| ()) }
    fn tx_frame(&mut self, frame: &[u8], opts: &TxOptions) -> Result<()> {
        if frame.len() < 10 {
            return Err(Error::TxFailed { retries: 0, reason: "frame too short".into() });
        }
        let raw = self.ready()?;
        // Management frames on 2.4 GHz inject at CCK 1M (matches the 8812au/Linux path).
        // Rate from TxOptions otherwise; QSEL from the frame type. The vendored injector
        // uses a fixed descriptor, so opts.retries/flags are not plumbed through.
        let fc_type = frame[0] & 0x0C;
        let rate = if fc_type == 0x00 && self.channel <= 14 { 0x00 } else { tx_rate_hw(&opts.rate, self.channel) };
        let qsel = match fc_type { 0x00 => QSLT_MGNT, 0x04 => QSLT_VO, 0x08 => QSLT_BE, _ => QSLT_MGNT };
        let rc = unsafe { wk8821_tx(raw, frame.as_ptr(), frame.len() as i32, rate, qsel) };
        if rc != 0 { return Err(Error::TxFailed { retries: 0, reason: format!("C backend returned {rc}") }); }
        Ok(())
    }
    fn rx_frame(&mut self, timeout: Duration) -> Result<Option<RxFrame>> {
        let raw = self.ready()?;
        if let Some(frame) = self.pending.pop_front() { return Ok(Some(frame)); }
        if timeout.is_zero() { return Ok(None); }
        let mut batch = Batch { queue: &mut self.pending, channel: self.channel, timestamp: SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default() };
        let ms = timeout.as_millis().clamp(1, 50) as i32;
        let rc = unsafe { wk8821_poll(raw, ms, receive, (&mut batch as *mut Batch<'_>).cast()) };
        if rc < 0 { return Err(Error::UsbTransferFailed { endpoint: 0x84, reason: format!("RX returned {rc}") }); }
        Ok(self.pending.pop_front())
    }
    fn mac(&self) -> MacAddress { self.mac }
    fn set_mac(&mut self, mac: MacAddress) -> Result<()> {
        Self::check(unsafe { wk8821_mac(self.ready()?, mac.0.as_ptr()) }, InitStage::RegisterAccess)?;
        self.mac = mac;
        Ok(())
    }
    fn tx_power(&self) -> i8 { 20 }
    fn set_tx_power(&mut self, dbm: i8) -> Result<()> {
        // 0.5 dB per TXAGC index, max 0x3F. dbm <= 0 → max (PA-limited). Path A only (1T1R).
        let idx = if dbm <= 0 { 0x3F } else { ((dbm as i32) * 2).min(0x3F) };
        Self::check(unsafe { wk8821_set_txpwr(self.ready()?, idx) }, InitStage::RegisterAccess)
    }
    // No IQ/LC calibration wired (parity with the 8812au driver).
    fn calibrate(&mut self) -> Result<()> { Ok(()) }
    // Active-monitor ACK/beamforming toward a target is not supported; accept silently.
    fn set_monitor_target(&mut self, _bssid: Option<&[u8; 6]>) -> Result<()> { Ok(()) }
}
impl Drop for Rtl8821au { fn drop(&mut self) { let _ = self.shutdown(); } }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_inconsistent_channel_band_frequency_and_bandwidth() {
        for number in [1,11,13,36,64,100,140,165] { assert!(supported_channel(Channel::new(number))); }
        for number in [0,14,15,35,37,99,166,177] { assert!(!supported_channel(Channel::new(number))); }
        let mut ch = Channel::new(36); ch.band = Band::Band2g; assert!(!supported_channel(ch));
        let mut ch = Channel::new(11); ch.center_freq_mhz = 2412; assert!(!supported_channel(ch));
        assert!(!supported_channel(Channel::new(36).with_bandwidth(Bandwidth::Bw80)));
        assert!(!supported_channel(Channel::new_6ghz(5)));
    }

    #[test]
    fn rejects_corrupt_fcs() {
        let mut data = b"123456789".to_vec();
        data.extend_from_slice(&0xcbf43926u32.to_le_bytes());
        assert!(valid_fcs(&data));
        data[2] ^= 1;
        assert!(!valid_fcs(&data));
    }
    #[test]
    fn receive_filters_and_strips_fcs() {
        let mut queue = VecDeque::new();
        let mut batch = Batch { queue: &mut queue, channel: 6, timestamp: Duration::ZERO };
        // 10-byte ACK, followed by its FCS.
        let mut data = vec![0xd4,0,0,0,0xff,0xff,0xff,0xff,0xff,0xff];
        let mut crc = !0u32;
        for &b in &data { crc ^= b as u32; for _ in 0..8 { crc = (crc >> 1) ^ (0xedb88320u32 & 0u32.wrapping_sub(crc & 1)); } }
        data.extend_from_slice(&(!crc).to_le_bytes());
        let ctx = (&mut batch as *mut Batch<'_>).cast();
        unsafe { receive(data.as_ptr(), data.len() as u32, -63, 1, ctx); }
        assert!(batch.queue.is_empty());
        unsafe { receive(data.as_ptr(), data.len() as u32, -63, 0, ctx); }
        let frame = batch.queue.pop_front().unwrap();
        assert_eq!(frame.data.len(), 10);
        assert_eq!((frame.rssi, frame.channel), (-63, 6));
    }

    #[test]
    fn tx_rate_maps_to_desc_index_and_falls_back() {
        // CCK/OFDM map to their DESC_RATE indices on 2.4 GHz.
        assert_eq!(tx_rate_hw(&TxRate::Cck1m, 6), 0x00);
        assert_eq!(tx_rate_hw(&TxRate::Cck11m, 6), 0x03);
        assert_eq!(tx_rate_hw(&TxRate::Ofdm6m, 6), 0x04);
        assert_eq!(tx_rate_hw(&TxRate::Ofdm54m, 6), 0x0B);
        // CCK is invalid on 5 GHz → OFDM 6M.
        assert_eq!(tx_rate_hw(&TxRate::Cck1m, 36), 0x04);
        // HT/VHT fall back to OFDM 6M on this legacy backend.
        assert_eq!(tx_rate_hw(&TxRate::HtMcs(7), 6), 0x04);
        assert_eq!(tx_rate_hw(&TxRate::VhtMcs { mcs: 9, nss: 1 }, 36), 0x04);
    }

    #[test]
    fn probe_request_queue_selector_is_management() {
        // The qsel mapping in tx_frame keys off frame[0] & 0x0C: mgmt=0x00.
        let fc_type = 0x40u8 & 0x0C;
        let qsel = match fc_type { 0x00 => QSLT_MGNT, 0x04 => QSLT_VO, 0x08 => QSLT_BE, _ => QSLT_MGNT };
        assert_eq!(qsel, QSLT_MGNT);
        // Data frame (0x08) → BE.
        let data_fc = 0x08u8 & 0x0C;
        let data_qsel = match data_fc { 0x00 => QSLT_MGNT, 0x04 => QSLT_VO, 0x08 => QSLT_BE, _ => QSLT_MGNT };
        assert_eq!(data_qsel, QSLT_BE);
    }
}
