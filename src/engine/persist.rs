//! Handshake persistence — captured handshakes survive across mantis sessions.
//!
//! The capture database is in-memory, so without this a restart loses every
//! handshake you captured (and `/crack` / the Handshakes view come up empty).
//! This module saves meaningful handshakes to a JSON file under the user's data
//! directory and loads them back at startup.
//!
//! Saving is debounced by a content signature so the file is only rewritten when
//! the set of handshakes actually changes, even though `autosave` is called from
//! the main loop on every tick.

use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::engine::capture::Handshake;

/// Signature of the last state written (or loaded), so we skip redundant writes.
static LAST_SIG: AtomicU64 = AtomicU64::new(0);

/// `~/.local/share/mantis/handshakes.json`, creating the directory if needed.
fn data_file() -> Option<PathBuf> {
    let home = std::env::var_os("HOME")?;
    let mut dir = PathBuf::from(&home);
    dir.push(".local/share/mantis");
    let _ = std::fs::create_dir_all(&dir);
    dir.push("handshakes.json");
    Some(dir)
}

/// Only persist handshakes that carry something useful (EAPOL messages or a
/// PMKID). Empty shells created while tracking are not worth keeping.
fn worth_saving(hs: &Handshake) -> bool {
    hs.has_pmkid || hs.has_m1 || hs.has_m2 || hs.has_m3 || hs.has_m4 || hs.has_gtk
}

/// A cheap FNV-1a signature over the savable handshakes' identity + quality, so
/// `autosave` can tell when something changed without re-serializing every tick.
fn signature(handshakes: &[Handshake]) -> u64 {
    let mut sig: u64 = 0xcbf29ce484222325;
    let mix = |sig: &mut u64, b: u8| {
        *sig ^= b as u64;
        *sig = sig.wrapping_mul(0x100000001b3);
    };
    for h in handshakes.iter().filter(|h| worth_saving(h)) {
        mix(&mut sig, h.quality as u8);
        for b in h.ap_mac.as_bytes() {
            mix(&mut sig, *b);
        }
        for b in h.sta_mac.as_bytes() {
            mix(&mut sig, *b);
        }
    }
    sig
}

/// Write the savable handshakes to disk atomically (temp file + rename).
pub fn save(handshakes: &[Handshake]) -> std::io::Result<()> {
    let path = data_file().ok_or_else(|| std::io::Error::other("no HOME directory"))?;
    let keep: Vec<&Handshake> = handshakes.iter().filter(|h| worth_saving(h)).collect();
    let json = serde_json::to_string(&keep).map_err(std::io::Error::other)?;
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, json)?;
    std::fs::rename(&tmp, &path)?;
    Ok(())
}

/// Save only if the handshake set changed since the last save/load. Cheap to
/// call every loop iteration.
pub fn autosave(handshakes: &[Handshake]) {
    let sig = signature(handshakes);
    if sig != LAST_SIG.load(Ordering::Relaxed) && save(handshakes).is_ok() {
        LAST_SIG.store(sig, Ordering::Relaxed);
    }
}

/// Load previously persisted handshakes. Returns empty on any error (missing
/// file, corrupt JSON, schema drift) — persistence must never block startup.
pub fn load() -> Vec<Handshake> {
    let Some(path) = data_file() else {
        return Vec::new();
    };
    let Ok(data) = std::fs::read_to_string(&path) else {
        return Vec::new();
    };
    let loaded: Vec<Handshake> = serde_json::from_str(&data).unwrap_or_default();
    // Prime the signature so we don't immediately re-write identical content.
    LAST_SIG.store(signature(&loaded), Ordering::Relaxed);
    loaded
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::MacAddress;
    use crate::protocol::eapol::HandshakeQuality;

    #[test]
    fn handshake_survives_json_round_trip() {
        let mut hs = Handshake::new(
            MacAddress([0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33]),
            MacAddress([0x44, 0x55, 0x66, 0x77, 0x88, 0x99]),
            "Coquito con gin".to_string(),
        );
        hs.has_m1 = true;
        hs.has_m2 = true;
        hs.quality = HandshakeQuality::M1M2;
        hs.anonce = Some([7u8; 32]);
        hs.key_mic = Some([3u8; 16]);
        hs.m2_frame = Some(vec![1, 2, 3, 4, 5]);

        let json = serde_json::to_string(&vec![&hs]).expect("serialize");
        let back: Vec<Handshake> = serde_json::from_str(&json).expect("deserialize");

        assert_eq!(back.len(), 1);
        let r = &back[0];
        assert_eq!(r.ap_mac, hs.ap_mac);
        assert_eq!(r.sta_mac, hs.sta_mac);
        assert_eq!(r.ssid, "Coquito con gin");
        assert_eq!(r.quality, HandshakeQuality::M1M2);
        assert_eq!(r.anonce, Some([7u8; 32]));
        assert_eq!(r.key_mic, Some([3u8; 16]));
        assert_eq!(r.m2_frame, Some(vec![1, 2, 3, 4, 5]));
        assert!(worth_saving(r));
    }

    #[test]
    fn empty_shell_is_not_worth_saving() {
        let hs = Handshake::new(MacAddress::ZERO, MacAddress::ZERO, String::new());
        assert!(!worth_saving(&hs));
    }

    #[test]
    fn signature_changes_when_a_handshake_is_added() {
        let mut a = Handshake::new(MacAddress([1; 6]), MacAddress([2; 6]), "n".into());
        a.has_m2 = true;
        let sig1 = signature(std::slice::from_ref(&a));
        let mut b = Handshake::new(MacAddress([3; 6]), MacAddress([4; 6]), "n".into());
        b.has_pmkid = true;
        let sig2 = signature(&[a, b]);
        assert_ne!(sig1, sig2);
    }
}
