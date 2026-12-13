//! /crack — export captured handshakes and hand them to hashcat.
//!
//! hashcat (https://hashcat.net) is the de-facto WPA/WPA2/WPA3 cracker. We use
//! its unified WPA mode 22000, which cracks both PMKIDs (`WPA*01`) and
//! 4-way-handshake EAPOL (`WPA*02`) lines out of a single `.hc22000` file:
//!
//!     hashcat -m 22000 <capture.hc22000> <wordlist>
//!
//! This command detects the binary, exports the captured handshakes to a
//! hashcat `.hc22000` file and launches hashcat in a new Terminal window so the
//! cracking runs live alongside the still-running Mantis CLI TUI. If the binary
//! or a wordlist can't be found, it prints exactly what to run instead.

use std::path::{Path, PathBuf};
use std::process::Command;

use crate::engine::export;
use super::{Ctx, local_datetime_file_stamp};

/// Locate the `hashcat` binary. hashcat is normally installed on PATH (e.g.
/// `brew install hashcat`), but we also check the common Homebrew prefixes so it
/// works even when the TUI was launched with a minimal PATH.
fn find_hashcat() -> Option<PathBuf> {
    // 1. Explicit override wins.
    if let Some(p) = std::env::var_os("HASHCAT") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return Some(pb);
        }
    }

    // 2. Anywhere on PATH.
    if let Ok(path) = std::env::var("PATH") {
        for dir in std::env::split_paths(&path) {
            let cand = dir.join("hashcat");
            if cand.is_file() {
                return Some(cand);
            }
        }
    }

    // 3. Common install locations not always on a GUI-launched PATH.
    let candidates = [
        PathBuf::from("/opt/homebrew/bin/hashcat"),
        PathBuf::from("/usr/local/bin/hashcat"),
        PathBuf::from("/usr/bin/hashcat"),
    ];
    candidates.into_iter().find(|p| p.is_file())
}

/// Look for a usable default wordlist when the user didn't pass one.
fn find_default_wordlist() -> Option<PathBuf> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Some(home) = std::env::var_os("HOME").map(PathBuf::from) {
        candidates.push(home.join("wordlists/rockyou.txt"));
        candidates.push(home.join("rockyou.txt"));
    }
    candidates.push(PathBuf::from("/opt/homebrew/share/wordlists/rockyou.txt"));
    candidates.push(PathBuf::from("/usr/share/wordlists/rockyou.txt"));
    candidates.into_iter().find(|p| p.is_file())
}

/// A filesystem-safe label for a single handshake's export file, from its SSID
/// (falling back to the BSSID when the SSID is empty/hidden).
fn file_label(hs: &crate::engine::capture::Handshake) -> String {
    let mut label: String = hs.ssid.chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
        .collect();
    label = label.trim_matches('_').to_string();
    if label.is_empty() {
        let b = hs.ap_mac.as_bytes();
        label = format!("{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
            b[0], b[1], b[2], b[3], b[4], b[5]);
    }
    if label.len() > 32 {
        label.truncate(32);
    }
    label
}

/// Quote a path for a POSIX shell by wrapping it in single quotes.
fn shq(p: &Path) -> String {
    let s = p.to_string_lossy();
    format!("'{}'", s.replace('\'', "'\\''"))
}

/// /crack [status | <wordlist>]
pub fn run(ctx: &mut Ctx, args: &str) {
    let args = args.trim();

    // ── Detection-only subcommand ──────────────────────────────────────────
    if args == "status" || args == "--status" || args == "-s" {
        report_status(ctx);
        return;
    }

    // Scanner must be running (otherwise there's no capture DB to read).
    {
        let state = ctx.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.focus_stack.find_by_name("scanner").is_none() {
            drop(state);
            ctx.layout.print(&format!("  {} No scan data. Run {} and capture a handshake first.",
                prism::s().yellow().paint("!"),
                prism::s().cyan().paint("/scan")));
            return;
        }
    }

    let store = ctx.store.clone();
    let handshakes = store.with_capture_db_read(|db| db.handshakes().to_vec());
    let wordlist_arg = if args.is_empty() { None } else { Some(args) };
    run_on(ctx, &handshakes, true, wordlist_arg);
}

/// Export `handshakes` to a fresh hc22000 file and, when `crack` is true, launch
/// hashcat on it in a new Terminal window. Shared by `/crack` (all captured
/// handshakes) and the Handshakes view keys `e`/`c` (a single selected one).
pub fn run_on(
    ctx: &mut Ctx,
    handshakes: &[crate::engine::capture::Handshake],
    crack: bool,
    wordlist_arg: Option<&str>,
) {
    if handshakes.is_empty() {
        ctx.layout.print(&format!("  {} No handshake to export.",
            prism::s().yellow().paint("!")));
        return;
    }

    // For cracking, make sure hashcat and a wordlist exist *before* writing
    // files, so we don't leave stray exports when it can't run.
    let launch: Option<(PathBuf, PathBuf)> = if crack {
        let binary = match find_hashcat() {
            Some(b) => b,
            None => {
                print_not_installed(ctx);
                return;
            }
        };
        let wordlist: PathBuf = match wordlist_arg {
            Some(a) => PathBuf::from(a),
            None => match find_default_wordlist() {
                Some(w) => w,
                None => {
                    ctx.layout.print(&format!("  {} No wordlist given and none found. Pass one: {}",
                        prism::s().yellow().paint("!"),
                        prism::s().cyan().paint("/crack /path/to/rockyou.txt")));
                    return;
                }
            },
        };
        if !wordlist.is_file() {
            ctx.layout.print(&format!("  {} Wordlist not found: {}",
                prism::s().red().paint("!"),
                prism::s().bold().paint(&wordlist.to_string_lossy())));
            return;
        }
        Some((binary, wordlist))
    } else {
        None
    };

    // Export to hc22000. A single handshake gets an SSID-based name so the file
    // is recognizable; a bulk export keeps the generic mantis- name.
    let stamp = local_datetime_file_stamp();
    let base = if handshakes.len() == 1 {
        format!("{}-{stamp}", file_label(&handshakes[0]))
    } else {
        format!("mantis-{stamp}")
    };
    let beacon_frames = std::collections::HashMap::new();
    let result = match export::export_all(".", &base, handshakes, &beacon_frames) {
        Ok(r) => r,
        Err(e) => {
            ctx.layout.print(&format!("  {} Export failed: {}",
                prism::s().red().paint("!"), e));
            return;
        }
    };
    if result.hc22000_count == 0 {
        ctx.layout.print(&format!("  {} Nothing crackable exported (no WPA*01/WPA*02 lines).",
            prism::s().yellow().paint("!")));
        return;
    }
    let capture = PathBuf::from(format!("./{base}.hc22000"));
    ctx.layout.print(&format!("  {} Exported {} entr{} to {}",
        prism::s().green().paint("\u{2713}"),
        result.hc22000_count,
        if result.hc22000_count == 1 { "y" } else { "ies" },
        prism::s().bold().paint(&capture.to_string_lossy())));

    // Launch hashcat if requested.
    let Some((binary, wordlist)) = launch else { return };
    // Mode 22000 cracks every PMKID (WPA*01) and handshake (WPA*02) line in the
    // file. --status prints a periodic progress block; the cracked key is shown
    // in the status and saved to hashcat's potfile so it survives a rerun.
    let cmd_line = format!(
        "{} -m 22000 {} {} --status --status-timer=10",
        shq(&binary), shq(&capture), shq(&wordlist),
    );
    match launch_in_terminal(&cmd_line) {
        Ok(()) => {
            ctx.layout.print(&format!("  {} hashcat launched in a new Terminal window",
                prism::s().green().paint("\u{2713}")));
            ctx.layout.print(&format!("    {} {}",
                prism::s().dim().paint("running:"),
                prism::s().dim().paint(&cmd_line)));
            ctx.layout.print(&format!("    {} recovered keys are shown in the status and saved to hashcat's potfile (`hashcat -m 22000 {} --show`)",
                prism::s().dim().paint("tip:"),
                capture.to_string_lossy()));
        }
        Err(e) => {
            ctx.layout.print(&format!("  {} Couldn't open a Terminal window ({}). Run it yourself:",
                prism::s().yellow().paint("!"), e));
            ctx.layout.print(&format!("    {}", prism::s().cyan().paint(&cmd_line)));
        }
    }
}

/// Open a new macOS Terminal window running `cmd_line` via AppleScript.
fn launch_in_terminal(cmd_line: &str) -> std::io::Result<()> {
    // Escape for an AppleScript double-quoted string literal.
    let escaped = cmd_line.replace('\\', "\\\\").replace('"', "\\\"");
    let script = format!(
        "tell application \"Terminal\"\n  activate\n  do script \"{escaped}\"\nend tell"
    );
    let status = Command::new("osascript").arg("-e").arg(script).status()?;
    if status.success() {
        Ok(())
    } else {
        Err(std::io::Error::other("osascript returned non-zero"))
    }
}

/// Print where things stand: is hashcat installed, where, and a wordlist?
fn report_status(ctx: &mut Ctx) {
    ctx.layout.print(&format!("\n  {}", prism::s().cyan().bold().paint("hashcat status")));
    match find_hashcat() {
        Some(b) => ctx.layout.print(&format!("    {} binary: {}",
            prism::s().green().paint("\u{2713}"),
            prism::s().bold().paint(&b.to_string_lossy()))),
        None => ctx.layout.print(&format!("    {} binary: not found",
            prism::s().red().paint("\u{2717}"))),
    }
    match find_default_wordlist() {
        Some(w) => ctx.layout.print(&format!("    {} default wordlist: {}",
            prism::s().green().paint("\u{2713}"),
            prism::s().bold().paint(&w.to_string_lossy()))),
        None => ctx.layout.print(&format!("    {} default wordlist: none (pass one to /crack)",
            prism::s().dim().paint("\u{2013}"))),
    }
    ctx.layout.print("");
}

/// hashcat isn't installed — explain how to get it and the manual path.
fn print_not_installed(ctx: &mut Ctx) {
    ctx.layout.print(&format!("\n  {} hashcat not found.",
        prism::s().yellow().paint("!")));
    ctx.layout.print(&format!("    {}", prism::s().dim().paint("Install it:")));
    ctx.layout.print(&format!("      {}   {}",
        prism::s().cyan().paint("brew install hashcat"),
        prism::s().dim().paint("(macOS)")));
    ctx.layout.print(&format!("      {}   {}",
        prism::s().cyan().paint("apt install hashcat"),
        prism::s().dim().paint("(Debian/Ubuntu)")));
    ctx.layout.print(&format!("    {}",
        prism::s().dim().paint("Or point Mantis at a specific binary:")));
    ctx.layout.print(&format!("      {}",
        prism::s().cyan().paint("export HASHCAT=/path/to/hashcat")));
    ctx.layout.print(&format!("    {} meanwhile you can still {} and run hashcat by hand:",
        prism::s().dim().paint("Tip:"),
        prism::s().cyan().paint("/export hc22000")));
    ctx.layout.print(&format!("      {}",
        prism::s().cyan().paint("hashcat -m 22000 <capture.hc22000> <wordlist>")));
    ctx.layout.print("");
}
