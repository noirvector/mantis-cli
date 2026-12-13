#![allow(dead_code)]
//! Passive IoT device classification from the Layer-2 fingerprint.
//!
//! mantis runs in monitor mode: it never associates and has no IP, so active
//! techniques (nmap, port scans, TCP/IP OS fingerprinting) are out of reach.
//! What *is* available for every tracked station is a rich 802.11 fingerprint:
//! the OUI vendor derived from the MAC, the WiFi generation and capability bits,
//! MAC-randomization state and probing behaviour. This module turns that into a
//! best-effort guess of *what kind of device* a station is, so the Devices view
//! can surface likely IoT endpoints and the network they belong to.
//!
//! Every estimate is a heuristic. Vendor OUIs are inherently fuzzy (Samsung,
//! Google and Apple all ship both phones and IoT gear), so each classification
//! carries a confidence level and a short reason rather than pretending to be
//! authoritative.

use crate::store::Station;
use crate::protocol::ieee80211::WifiGeneration;

// ═══════════════════════════════════════════════════════════════════════════════
//  DeviceCategory
// ═══════════════════════════════════════════════════════════════════════════════

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceCategory {
    Camera,
    VoiceAssistant,
    MediaStreamer,
    SmartPlug,
    SmartLight,
    Printer,
    Microcontroller,
    Wearable,
    /// A device that looks like fixed IoT from its radio profile, but whose
    /// vendor we could not pin to a specific category. Deliberately humble.
    LikelyIot,
    PhoneOrComputer,
    RouterInfra,
    Unknown,
}

impl DeviceCategory {
    /// Human-readable label for the table.
    pub fn label(self) -> &'static str {
        match self {
            Self::Camera => "IP Camera",
            Self::VoiceAssistant => "Voice Assistant",
            Self::MediaStreamer => "Media / TV",
            Self::SmartPlug => "Smart Plug/Switch",
            Self::SmartLight => "Smart Light",
            Self::Printer => "Printer",
            Self::Microcontroller => "MCU / DIY IoT",
            Self::Wearable => "Wearable",
            Self::LikelyIot => "Likely IoT",
            Self::PhoneOrComputer => "Phone / Computer",
            Self::RouterInfra => "Router / Infra",
            Self::Unknown => "Unknown",
        }
    }

    /// A short glyph used as a visual tag in the table.
    pub fn glyph(self) -> &'static str {
        match self {
            Self::Camera => "\u{25C9}",          // ◉  camera eye
            Self::VoiceAssistant => "\u{25CF}",  // ●
            Self::MediaStreamer => "\u{25B6}",   // ▶
            Self::SmartPlug => "\u{23FB}",       // ⏻
            Self::SmartLight => "\u{25C8}",      // ◈
            Self::Printer => "\u{2399}",         // ⎙
            Self::Microcontroller => "\u{25A6}", // ▦
            Self::Wearable => "\u{25D0}",        // ◐
            Self::LikelyIot => "\u{25AB}",       // ▫
            Self::PhoneOrComputer => "\u{25A1}", // □
            Self::RouterInfra => "\u{2B21}",     // ⬡
            Self::Unknown => "\u{00B7}",         // ·
        }
    }

    /// Whether this category is a likely IoT endpoint (as opposed to a general
    /// phone/computer or network infrastructure). Used to float IoT to the top.
    pub fn is_iot(self) -> bool {
        matches!(
            self,
            Self::Camera
                | Self::VoiceAssistant
                | Self::MediaStreamer
                | Self::SmartPlug
                | Self::SmartLight
                | Self::Printer
                | Self::Microcontroller
                | Self::Wearable
                | Self::LikelyIot
        )
    }

    /// Sort weight: higher floats to the top of the Devices view.
    pub fn iot_rank(self) -> u8 {
        match self {
            Self::Camera => 90,
            Self::VoiceAssistant => 85,
            Self::SmartPlug => 80,
            Self::SmartLight => 78,
            Self::Microcontroller => 75,
            Self::MediaStreamer => 70,
            Self::Printer => 65,
            Self::Wearable => 60,
            Self::LikelyIot => 50,
            Self::RouterInfra => 30,
            Self::PhoneOrComputer => 20,
            Self::Unknown => 10,
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Confidence
// ═══════════════════════════════════════════════════════════════════════════════

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Confidence {
    High,
    Medium,
    Low,
}

impl Confidence {
    pub fn label(self) -> &'static str {
        match self {
            Self::High => "high",
            Self::Medium => "med",
            Self::Low => "low",
        }
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  DeviceClass — the result of classifying a station
// ═══════════════════════════════════════════════════════════════════════════════

#[derive(Debug, Clone, Copy)]
pub struct DeviceClass {
    pub category: DeviceCategory,
    pub confidence: Confidence,
    /// Short explanation of which signal drove the guess.
    pub reason: &'static str,
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Vendor → category table
// ═══════════════════════════════════════════════════════════════════════════════

/// Map an OUI vendor string (already lowercased) to a likely category.
///
/// Matching is substring-based and ordered: unambiguous IoT makers first, then
/// the ambiguous consumer brands that also make phones/computers.
fn vendor_category(v: &str) -> Option<(DeviceCategory, Confidence)> {
    use Confidence::*;
    use DeviceCategory::*;

    // ── Cameras / doorbells ────────────────────────────────────────────────
    const CAMERA: &[&str] = &[
        "hangzhou", "ezviz", "hikvision", "dahua", "reolink", "amcrest",
        "wyze", "arlo", "lorex", "annke", "foscam", "vivotek", "axis commun",
    ];
    // ── Voice assistants ───────────────────────────────────────────────────
    const VOICE: &[&str] = &["amazon"];
    // ── Media streamers / TV / speakers ────────────────────────────────────
    const MEDIA: &[&str] = &[
        "roku", "sonos", "vizio", "nvidia", "harman", "bose", "denon",
        "chromecast", "xiaomi mi tv",
    ];
    // ── Smart plugs / switches / relays ────────────────────────────────────
    const PLUG: &[&str] = &[
        "tuya", "sonoff", "itead", "shelly", "espressif systems iot",
        "kasa", "wemo", "belkin",
    ];
    // ── Smart lights ───────────────────────────────────────────────────────
    const LIGHT: &[&str] = &["signify", "philips lighting", "lifx", "nanoleaf", "yeelight"];
    // ── Printers ───────────────────────────────────────────────────────────
    const PRINTER: &[&str] = &[
        "hewlett", "hp inc", "canon", "seiko epson", "epson", "brother",
        "lexmark", "kyocera", "xerox", "ricoh",
    ];
    // ── Microcontrollers / SBC / DIY ───────────────────────────────────────
    const MCU: &[&str] = &["espressif", "raspberry", "particle", "arduino"];
    // ── Wearables ──────────────────────────────────────────────────────────
    const WEAR: &[&str] = &["fitbit", "garmin", "whoop"];
    // ── Routers / network infra ────────────────────────────────────────────
    const INFRA: &[&str] = &[
        "cisco", "netgear", "asustek", "mikrotik", "aruba", "ruckus",
        "zyxel", "d-link", "tp-link techno", "ubiquiti", "juniper",
        "fortinet", "sagemcom", "technicolor", "arris",
    ];
    // ── Ambiguous consumer brands (phones + IoT) ───────────────────────────
    const PHONE: &[&str] = &[
        "apple", "intel", "dell", "microsoft", "liteon", "murata", "huawei",
        "oneplus", "lenovo", "asus", "htc", "motorola", "google", "samsung",
        "lg electronics", "sony",
    ];

    let hit = |table: &[&str]| table.iter().any(|needle| v.contains(needle));

    if hit(CAMERA) {
        Some((Camera, High))
    } else if hit(VOICE) {
        Some((VoiceAssistant, Medium)) // Amazon also = Kindle/Fire tablets
    } else if hit(PLUG) {
        Some((SmartPlug, High))
    } else if hit(LIGHT) {
        Some((SmartLight, High))
    } else if hit(PRINTER) {
        Some((Printer, High))
    } else if hit(MCU) {
        Some((Microcontroller, High))
    } else if hit(WEAR) {
        Some((Wearable, Medium))
    } else if hit(MEDIA) {
        Some((MediaStreamer, Medium))
    } else if hit(INFRA) {
        Some((RouterInfra, Medium))
    } else if hit(PHONE) {
        Some((PhoneOrComputer, Low)) // ambiguous: brand makes both
    } else {
        None
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Classification
// ═══════════════════════════════════════════════════════════════════════════════

/// Classify a single station from its passive Layer-2 fingerprint.
pub fn classify_station(sta: &Station) -> DeviceClass {
    // A randomized (locally-administered) MAC is a strong phone/laptop signal:
    // fixed IoT gear almost never randomizes, and the OUI is meaningless anyway.
    if sta.is_randomized {
        return DeviceClass {
            category: DeviceCategory::PhoneOrComputer,
            confidence: Confidence::Medium,
            reason: "randomized MAC",
        };
    }

    // Primary signal: the OUI vendor.
    let vendor = sta.vendor.to_lowercase();
    if !vendor.is_empty() {
        if let Some((category, confidence)) = vendor_category(&vendor) {
            // A WiFi 6/6E/7 device from an ambiguous brand is almost certainly a
            // modern phone/laptop, not a fixed IoT endpoint — keep it as such.
            return DeviceClass {
                category,
                confidence,
                reason: "vendor OUI",
            };
        }
    }

    // Fallback: capability heuristics when the vendor is unknown/unmapped.
    let is_24ghz = sta.last_channel > 0 && sta.last_channel <= 14;
    let legacy_single = sta.wifi_gen == WifiGeneration::Legacy && sta.max_nss <= 1;

    if legacy_single && is_24ghz {
        // Low-power, single-stream, 2.4 GHz only, non-randomized → looks like fixed
        // IoT, but without a recognised vendor we stay generic rather than claiming
        // a specific microcontroller.
        return DeviceClass {
            category: DeviceCategory::LikelyIot,
            confidence: Confidence::Low,
            reason: "legacy 1x1 2.4GHz",
        };
    }

    if matches!(
        sta.wifi_gen,
        WifiGeneration::Wifi6 | WifiGeneration::Wifi6e | WifiGeneration::Wifi7
    ) {
        // Modern high-throughput radio → phone/laptop far more often than IoT.
        return DeviceClass {
            category: DeviceCategory::PhoneOrComputer,
            confidence: Confidence::Low,
            reason: "modern radio",
        };
    }

    DeviceClass {
        category: DeviceCategory::Unknown,
        confidence: Confidence::Low,
        reason: "no strong signal",
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
//  Ordering
// ═══════════════════════════════════════════════════════════════════════════════

/// Return the stations paired with their classification, sorted so that the most
/// IoT-like, strongest-signal devices come first. Used by both the renderer and
/// the drill-down handler so selection indices stay consistent.
pub fn sorted_devices(stations: &[Station]) -> Vec<(Station, DeviceClass)> {
    let mut v: Vec<(Station, DeviceClass)> = stations
        .iter()
        .map(|s| (s.clone(), classify_station(s)))
        .collect();

    v.sort_by(|a, b| {
        b.1.category
            .iot_rank()
            .cmp(&a.1.category.iot_rank())
            .then(b.0.is_associated.cmp(&a.0.is_associated))
            .then(b.0.rssi.cmp(&a.0.rssi))
    });
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ezviz_is_a_high_confidence_camera() {
        let (cat, conf) = vendor_category("hangzhou ezviz software co.,ltd.").unwrap();
        assert_eq!(cat, DeviceCategory::Camera);
        assert_eq!(conf, Confidence::High);
    }

    #[test]
    fn espressif_is_a_microcontroller() {
        let (cat, _) = vendor_category("espressif inc.").unwrap();
        assert_eq!(cat, DeviceCategory::Microcontroller);
    }

    #[test]
    fn apple_is_ambiguous_phone_or_computer() {
        let (cat, conf) = vendor_category("apple, inc.").unwrap();
        assert_eq!(cat, DeviceCategory::PhoneOrComputer);
        assert_eq!(conf, Confidence::Low);
    }

    #[test]
    fn unknown_vendor_has_no_mapping() {
        assert!(vendor_category("acme widgets").is_none());
    }

    #[test]
    fn camera_outranks_phone_for_sorting() {
        assert!(DeviceCategory::Camera.iot_rank() > DeviceCategory::PhoneOrComputer.iot_rank());
    }
}
