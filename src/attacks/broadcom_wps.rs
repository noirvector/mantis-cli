//! Broadcom WPS vulnerability hinting.
//!
//! Flags scanned APs whose WPS device attributes (manufacturer / model /
//! device name, parsed from the beacon WPS IE) look like a router on the
//! public Broadcom-WPS affected-device list:
//!
//!   https://qkaiser.github.io/broadcom-wps/
//!
//! ## This is a HINT, not a detection
//!
//! The upstream list is keyed by **vendor + product + firmware string**, with
//! no BSSID / OUI / MAC. The only thing a passive scan gives us to match on is
//! the free-form WPS IE text, which frequently does NOT match the list
//! verbatim (e.g. a beacon advertises `SagemcomFast5336v_BBOX3` while the list
//! says `F@st 5336`). So a match here is a weak vendor/model *hint* with plenty
//! of false negatives — never treat it as "confirmed vulnerable".
//!
//! A reliable decision needs the upstream project's **active** test (Broadcom
//! proprietary IEs + a zero-length fragmented frame that hostapd ACKs and
//! `wps_monitor` NACKs). That lives in WPSplinter's `check`/`analyze` modes,
//! which the operator launches opt-in via `/wps splinter` — this module only
//! decides which APs are worth pointing it at.
//!
//! The seed table below is the subset of rows we have direct evidence for; it
//! is intentionally small and easy to extend. Add rows from the upstream list
//! as needed — matching is fuzzy, so vendor + the distinctive model token are
//! what matter.

/// How strongly the upstream list vouches for a row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BroadcomConfidence {
    /// Upstream `Confirmed = Y`.
    Confirmed,
    /// Upstream `Confirmed = LIKELY` / `-`, or a chipset-only (BCMxxxx) hint,
    /// or a match on the model token alone without the vendor.
    Likely,
}

impl BroadcomConfidence {
    pub fn label(self) -> &'static str {
        match self {
            BroadcomConfidence::Confirmed => "confirmed",
            BroadcomConfidence::Likely => "likely",
        }
    }
}

/// A hit against the Broadcom-WPS list, stored on the `Ap`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BroadcomMatch {
    /// Vendor as spelled in the upstream list.
    pub vendor: &'static str,
    /// Product as spelled in the upstream list (empty for a chipset-only hint).
    pub product: &'static str,
    pub confidence: BroadcomConfidence,
    /// Which WPS field produced the match, for display.
    pub matched_on: &'static str,
}

/// Seed rows: (vendor, product, confirmed). `confirmed = true` → upstream `Y`.
///
/// Non-exhaustive — see the module docs and the upstream list to extend.
const KNOWN_ROUTERS: &[(&str, &str, bool)] = &[
    ("Actiontec", "C1000A", true),
    ("Netgear", "D6300", true),
    ("TP-Link", "Archer VR600", true),
    ("Sagemcom", "F@st 5336", true),
    ("Sagemcom", "F@ST 5655 V2", false),
    ("Huawei", "B310", false),
    ("Arcadyan", "PRV65B9B-S-F1", false),
    ("Askey", "TCG3000", false),
];

/// Broadcom SoC family tokens. If any appears in the WPS text we raise a weak
/// `Likely` hint even without a model-row match, since the whole list is
/// Broadcom-based. Matched as normalized substrings.
const CHIPSET_TOKENS: &[&str] = &[
    "broadcom", "bcm3380", "bcm3383", "bcm33834", "bcm3390", "bcm63", "bcm65", "bcm68",
];

/// Lowercase and keep ASCII alphanumerics only (drops spaces, `@`, `-`, `_`, …).
fn normalize(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

/// The distinctive token of a product name: the longest alphanumeric token that
/// contains a digit (model numbers like `c1000a`, `vr600`, `5336`), falling back
/// to the longest token. Used so "Archer VR600" matches on `vr600`.
fn product_key(product: &str) -> String {
    let tokens: Vec<String> = product
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|t| t.len() >= 3)
        .map(|t| t.to_ascii_lowercase())
        .collect();
    tokens
        .iter()
        .filter(|t| t.chars().any(|c| c.is_ascii_digit()))
        .max_by_key(|t| t.len())
        .or_else(|| tokens.iter().max_by_key(|t| t.len()))
        .cloned()
        .unwrap_or_default()
}

/// Broadcom's registered OUI, used in its proprietary vendor IEs. A beacon that
/// carries a vendor IE with this OUI is a strong "Broadcom SoC" signal —
/// independent of (and more reliable than) the fuzzy WPS text match above.
pub const BROADCOM_OUI: [u8; 3] = [0x00, 0x10, 0x18];

/// Verdict of the passive `analyze` pass. Mirrors the upstream project's
/// vocabulary where it applies, but deliberately never claims `PATCHED_HOSTAPD`:
/// telling a patched hostapd stack apart from a vulnerable Broadcom one needs
/// the **active** fragment test, which this passive pass does not perform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BroadcomVerdict {
    /// No Broadcom vendor IE and no list hint — not a Broadcom-WPS target.
    NoBroadcomFingerprint,
    /// Broadcom-ish, but no WPS IE to attack.
    BroadcomNoWps,
    /// Broadcom-ish with WPS, but WPS is locked (anti-bruteforce active).
    WpsLocked,
    /// Broadcom fingerprint + WPS enabled + not locked. The active `check`
    /// (a live WPS exchange) is worth running.
    LikelyVulnerable,
}

impl BroadcomVerdict {
    /// Upstream-style tag for display.
    pub fn tag(self) -> &'static str {
        match self {
            BroadcomVerdict::NoBroadcomFingerprint => "NO_BROADCOM_FINGERPRINT",
            BroadcomVerdict::BroadcomNoWps => "INCONCLUSIVE",
            BroadcomVerdict::WpsLocked => "INCONCLUSIVE (WPS locked)",
            BroadcomVerdict::LikelyVulnerable => "LIKELY_VULNERABLE",
        }
    }
}

/// Result of the passive analysis of one AP.
#[derive(Debug, Clone)]
pub struct BroadcomAnalysis {
    pub verdict: BroadcomVerdict,
    /// A Broadcom proprietary vendor IE (OUI 00:10:18) was present in the beacon.
    pub broadcom_ie: bool,
    /// The AP advertises a WPS IE.
    pub wps_present: bool,
    /// WPS AP Setup Locked flag.
    pub wps_locked: bool,
    /// The fuzzy list match from `match_ap`, if any.
    pub list: Option<BroadcomMatch>,
}

/// Passive Broadcom-WPS analysis from data already in the beacon — no frames
/// are sent. `vendor_ouis` are the AP's vendor-IE OUIs, `list` is the result of
/// `match_ap` on its WPS text. This is the `analyze` mode: a reliable "is this
/// worth an active check?" classifier.
pub fn analyze(
    vendor_ouis: &[[u8; 3]],
    wps_present: bool,
    wps_locked: bool,
    list: Option<&BroadcomMatch>,
) -> BroadcomAnalysis {
    let broadcom_ie = vendor_ouis.iter().any(|o| *o == BROADCOM_OUI);
    let broadcom_ish = broadcom_ie || list.is_some();

    let verdict = if !broadcom_ish {
        BroadcomVerdict::NoBroadcomFingerprint
    } else if !wps_present {
        BroadcomVerdict::BroadcomNoWps
    } else if wps_locked {
        BroadcomVerdict::WpsLocked
    } else {
        BroadcomVerdict::LikelyVulnerable
    };

    BroadcomAnalysis {
        verdict,
        broadcom_ie,
        wps_present,
        wps_locked,
        list: list.cloned(),
    }
}

/// Try to match an AP's WPS attributes against the Broadcom-WPS list.
///
/// Returns the best hit, or `None`. `Confirmed` requires both the vendor and
/// the distinctive product token to appear in the WPS text; a product-token-only
/// hit is downgraded to `Likely`; a chipset-token hit is a last-resort `Likely`.
pub fn match_ap(manufacturer: &str, model: &str, device_name: &str) -> Option<BroadcomMatch> {
    // Combined haystack of everything the AP told us via WPS.
    let hay_mfr = normalize(manufacturer);
    let hay_model = normalize(model);
    let hay_dev = normalize(device_name);
    let hay_all = format!("{hay_mfr}{hay_model}{hay_dev}");

    if hay_all.is_empty() {
        return None;
    }

    let mut best: Option<BroadcomMatch> = None;

    for &(vendor, product, confirmed) in KNOWN_ROUTERS {
        let vkey = normalize(vendor);
        let pkey = product_key(product);
        if pkey.is_empty() {
            continue;
        }

        let vendor_hit = !vkey.is_empty() && hay_all.contains(&vkey);
        // Model token must land in a model/device field (not vendor text), to
        // avoid a vendor string accidentally carrying a number.
        let product_hit = hay_model.contains(&pkey)
            || hay_dev.contains(&pkey)
            || hay_mfr.contains(&pkey);

        if !product_hit {
            continue;
        }

        let (confidence, matched_on) = if vendor_hit {
            let c = if confirmed {
                BroadcomConfidence::Confirmed
            } else {
                BroadcomConfidence::Likely
            };
            (c, "vendor+model")
        } else {
            // Model token only — weak.
            (BroadcomConfidence::Likely, "model")
        };

        let candidate = BroadcomMatch { vendor, product, confidence, matched_on };

        // Prefer Confirmed over Likely; otherwise keep the first.
        let take = match &best {
            None => true,
            Some(b) => {
                b.confidence == BroadcomConfidence::Likely
                    && candidate.confidence == BroadcomConfidence::Confirmed
            }
        };
        if take {
            best = Some(candidate);
        }
    }

    if best.is_some() {
        return best;
    }

    // Last resort: a Broadcom chipset token anywhere in the WPS text.
    for &tok in CHIPSET_TOKENS {
        if hay_all.contains(tok) {
            return Some(BroadcomMatch {
                vendor: "Broadcom",
                product: "",
                confidence: BroadcomConfidence::Likely,
                matched_on: "chipset",
            });
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn confirmed_vendor_and_model() {
        let m = match_ap("TP-Link", "Archer VR600 v1", "").unwrap();
        assert_eq!(m.vendor, "TP-Link");
        assert_eq!(m.confidence, BroadcomConfidence::Confirmed);
    }

    #[test]
    fn fuzzy_model_survives_vendor_suffix() {
        // Beacon text that does not match the list verbatim.
        let m = match_ap("Sagemcom", "SagemcomFast5336v_BBOX3", "").unwrap();
        assert_eq!(m.product, "F@st 5336");
    }

    #[test]
    fn model_token_only_is_likely() {
        let m = match_ap("", "D6300", "home-router").unwrap();
        assert_eq!(m.confidence, BroadcomConfidence::Likely);
        assert_eq!(m.matched_on, "model");
    }

    #[test]
    fn chipset_token_hint() {
        let m = match_ap("Broadcom", "", "").unwrap();
        assert_eq!(m.matched_on, "chipset");
        assert_eq!(m.confidence, BroadcomConfidence::Likely);
    }

    #[test]
    fn no_match_for_unrelated() {
        assert!(match_ap("Apple", "AirPort", "Time Capsule").is_none());
        assert!(match_ap("", "", "").is_none());
    }

    #[test]
    fn analyze_broadcom_ie_wps_open_is_likely() {
        let a = analyze(&[BROADCOM_OUI], true, false, None);
        assert_eq!(a.verdict, BroadcomVerdict::LikelyVulnerable);
        assert!(a.broadcom_ie);
    }

    #[test]
    fn analyze_locked_is_inconclusive() {
        let a = analyze(&[BROADCOM_OUI], true, true, None);
        assert_eq!(a.verdict, BroadcomVerdict::WpsLocked);
    }

    #[test]
    fn analyze_no_broadcom_no_list() {
        let a = analyze(&[[0x00, 0x50, 0xf2]], true, false, None);
        assert_eq!(a.verdict, BroadcomVerdict::NoBroadcomFingerprint);
    }

    #[test]
    fn analyze_list_hint_without_ie_still_counts() {
        let m = match_ap("TP-Link", "Archer VR600", "");
        let a = analyze(&[], true, false, m.as_ref());
        assert_eq!(a.verdict, BroadcomVerdict::LikelyVulnerable);
        assert!(!a.broadcom_ie);
        assert!(a.list.is_some());
    }
}
