# mantis-cli

Turn a MacBook and a cheap USB radio into a complete 802.11 assessment rig — scan, inject, capture, crack — without ever leaving the terminal.

`mantis-cli` is the open-source command-line engine behind [Mantis](https://mantiswifi.com) by NoirVector. It drives WiFi adapters straight from userspace Rust: no kernel extension to sign, no `airmon-ng`, no patched drivers, no Linux VM standing between you and the air. It is built for, and tested on, Apple Silicon.

> **Use it only where you're allowed to.** Every module here can transmit — forging frames, standing up fake access points, knocking clients off their networks. Point it at your own gear, or at networks you have explicit written permission to assess. Anywhere else it's illegal, and the consequences are yours alone.

## Requirements

- A Mac (developed and tested on Apple Silicon; Intel should work).
- Rust via `rustup`, a C compiler, and `libusb-1.0` on `pkg-config`.
- One supported USB adapter — see [Radios](#radios).

## Get it running

```bash
git clone https://github.com/noirvector/mantis-cli.git
cd mantis-cli
cargo build --release
./target/release/mantis-cli
```

Nothing goes into the kernel, and there's no SIP to disable. The release build bundles the RTL8821AU driver by default; `cargo build --release --no-default-features` leaves it out.

## The pipeline

`mantis-cli` is laid out the way an assessment actually unfolds, and the TUI walks you through it.

**1 · Map the air.** Pick one or more plugged-in adapters and start scanning. It channel-hops 2.4, 5 and 6 GHz, fingerprints every access point (SSID, BSSID, channel, signal, security), tracks which clients are talking to which AP, and resolves hardware vendors from the IEEE OUI registry. Scan actively, or stay passive and silent.

**2 · Engage.** Aim a module at a target. The catalogue, grouped by what you're trying to do:

- *Harvest key material* — **PMKID** pulls WPA/WPA2 material from an AP with a single association, no deauth needed; **WPS** cracks the setup PIN by Pixie-Dust (offline, seconds), brute force, or null-PIN, backing off around lockouts and rotating MACs as it works.
- *Impersonate* — **Rogue AP** stands up open, Evil-Twin, KARMA, MANA-Loud and Known-Beacon access points; **EAP** goes after enterprise networks with Evil-Twin credential capture (MSCHAPv2, LEAP, GTC, MD5), protocol downgrade, identity theft and certificate bypass.
- *Break the protocol* — **KRACK** reproduces 11 key-reinstallation CVEs (4-way, group key, FT, TDLS, WNM) in a PN-reuse test mode; **FragAttacks** covers 12 aggregation/fragmentation CVEs; **WPA3** runs eight Dragonblood SAE angles, from timing side-channels to transition downgrades and SAE DoS.
- *Disrupt and stress* — **DoS** ships 14 flavours, from a single surgical deauth to beacon/auth floods, CTS/RTS and NAV abuse, TKIP-Michael and CSA; the **Fuzzer** mutates frames, IEs and EAP exchanges with nine strategies and a seedable RNG so any crash reproduces.

**3 · Capture.** Anything can be written to pcap as it happens, and four-way handshakes (WPA2, group, FT, TDLS, WNM, SAE) are spotted and saved on their own. Export to hashcat `.hc22000`, John, or asleap. Injection isn't fire-and-forget either: you get per-frame ACK/NACK, per-rate tuning (CCK 1M for reach, LDPC, STBC), and TX power to 31 dBm where the radio allows.

**4 · Crack.** Hand the captures to hashcat — see [Cracking](#cracking).

Each adapter runs independently, so one can keep scanning while another attacks; the map never goes stale.

## Radios

The drivers live in the binary — nothing to load into the kernel. Six chipset families are supported:

- **RTL8812BU** — 802.11ac, 2.4/5 GHz, production. *TP-Link Archer T4U V3, ASUS USB-AC53 Nano, Netgear A6100.* **Buying your first adapter? Get this one** — the best-tested and most stable of the lot, around $20.
- **RTL8812AU** — 802.11ac, 2.4/5 GHz, production. *Alfa AWUS036ACH/AC, TP-Link Archer T4U V1/V2.*
- **RTL8821AU** — 802.11ac, 2.4/5 GHz, production, **on by default**. *TP-Link Archer T2U Plus* (`2357:0120`); scope and license provenance in [docs/RTL8821AU.md](docs/RTL8821AU.md).
- **RTL8852AU** — 802.11ax (WiFi 6), 2.4/5 GHz, production; needs the bundled `rtl8852au_fw.bin`. *Comfast CF-953AX, BrosTrend AX4L, ASUS USB-AX56.*
- **MT7921AU** — 802.11ax (WiFi 6E), 2.4/5/6 GHz, production; needs the bundled MediaTek MT7961 firmware. *Fenvi FU-AX1800, COMFAST CF-952AX, Netgear A8000.*
- **MT7612U** — 802.11ac, 2.4/5 GHz, receive-only for now. *COMFAST CF-WU785AC, Netgear A6210.*

Around 40 USB VID/PID pairs across these families are recognised. Most chipsets carry their firmware on-chip; the RTL8852AU and MT7921AU load firmware that ships with mantis-cli (Realtek and MediaTek redistribution licenses are in the tree — see [NOTICE](NOTICE)).

## Cracking

Capture is mantis's job; cracking is [hashcat](https://hashcat.net)'s. `/crack` writes the captured handshakes to a `.hc22000` and opens hashcat in its own Terminal window beside the TUI:

```
/crack                        every handshake, default wordlist
/crack /path/to/rockyou.txt   a wordlist you choose
/crack status                 check hashcat and a wordlist are present
```

It drives hashcat's mode 22000, which takes PMKIDs (`WPA*01`) and full handshakes (`WPA*02`) from the same file:

```bash
hashcat -m 22000 <capture.hc22000> <wordlist>
```

Install it with `brew install hashcat`, or point at a specific build with `export HASHCAT=/path/to/hashcat`. Cracked keys surface in hashcat's potfile (`--show`). Prefer to drive hashcat yourself? `/export hc22000` and take it from there.

## Command reference

```
/scan              start / stop the scanner
/attack <type>     pmkid · wps · dos · ap · eap · krack · frag · wpa3 · fuzz
/export <format>   hc22000 · pcap · john · asleap
/crack [wordlist]  send captures to hashcat
/adapter           switch or inspect an adapter
/spectrum          hardware spectrum survey (MT7921AU only)
/help              the full list
```

## Known gaps

mantis-cli is honest about what it can't do yet:

- Channels are **20 MHz wide, full stop** — you'll see every AP, but anything that depends on wider bandwidth is constrained.
- **KRACK** runs as a test harness (capture, replay, PN-reuse detection); the two-radio channel MitM a live attack needs isn't written.
- The **FragAttacks** design-flaw variants (A-MSDU, mixed key, cache poison) are waiting on that same MitM engine.
- **MAC spoofing** lands on some chipsets and no-ops on others.
- **WEP** is in the taxonomy and nowhere else. (It's 2026.)
- **6 GHz** receive on the MT7921AU works in silicon but hears poorly; still being chased.
- **MT7612U** is receive-only and minimal — fine to watch with, not to work with.
- **Windows and Linux** are plausible (`rusb` is portable) but neither built nor tested.

## How it's built

Top to bottom it's a single Rust process: a `prism`/`crossterm` terminal UI sitting over ten attack engines, all fed by a frame pipeline that gates, parses and fans captured frames out to subscribers (the pcap writer among them). Below that, a scanner and channel-hopper share each adapter, a hand-written 802.11 / WPA-RSN / EAP / WPS / SAE stack does the protocol work, per-chipset userspace drivers talk to the radios, and `rusb` carries the raw USB. Cryptography is pure Rust (RustCrypto).

## Contributing

The most useful places to help: porting a new chipset driver (bring an adapter and its Linux driver source), the wide-channel PHY sequences, the MitM engine that would unlock full KRACK and the FragAttacks design flaws, sharper 6 GHz on the MT7921AU — and bug reports from radios we've never held.

## Acknowledgements & provenance

mantis-cli stands on work by others, and tries to be explicit about it:

- **Upstream.** Parts of the Rust sources derive from the MIT-licensed project by **RLabs Inc.** (© 2025–2026). That license is preserved verbatim in [LICENSE-MIT](LICENSE-MIT); NoirVector's own changes and additions are © 2026 NoirVector.
- **Vendored driver.** The default build compiles and links the **RTL8821AU userspace driver** (GPL-2.0) in [`vendor/rtl8821au/`](vendor/rtl8821au/), originating from [jacobyoby/rtl8821au-macos](https://github.com/jacobyoby/rtl8821au-macos), with its own `LICENSE`, `PROVENANCE.md` and the embedded Realtek firmware redistribution license.
- **Bundled firmware.** MT7921AU adapters load **MediaTek MT7961 firmware** shipped under [`src/chips/firmware/`](src/chips/firmware/), redistributed under MediaTek's firmware license ([`LICENCE.mediatek`](src/chips/firmware/LICENCE.mediatek)); these binaries are not covered by the GPL.
- **Crates.** Third-party Rust crates — including `rlabs-prism`, the published TUI framework — come from crates.io under their own licenses.

Because the default binary links the GPL-2.0 driver, the combined work is distributed under GPL-2.0-only; see [NOTICE](NOTICE) for the full attribution. Building with `--no-default-features` omits the GPL-2.0 driver.

## License

Released under the **GNU General Public License v2 (GPL-2.0-only)** — see [LICENSE](LICENSE). The default build links the vendored GPL-2.0 RTL8821AU driver in `vendor/rtl8821au/`, which makes the binary a combined GPL-2.0 work; `--no-default-features` drops it. Some sources derive from MIT-licensed upstream work; that notice is kept in [LICENSE-MIT](LICENSE-MIT) exactly as the MIT terms require, and [NOTICE](NOTICE) carries the full attribution together with the vendored driver and Realtek firmware licenses. Changes by NoirVector are © 2026 NoirVector.
