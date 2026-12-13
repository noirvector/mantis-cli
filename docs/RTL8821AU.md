# RTL8821AU / RTL8811AU backend (default feature)

This backend is enabled by default (the `rtl8821au` Cargo feature) and adds the
TP-Link Archer T2U Plus USB ID `2357:0120`, a 1T1R
802.11ac adapter. The Rust `ChipDriver` bridge uses chip-specific firmware, PHY
tables and operations from the vendored userspace RTL8821AU backend. It provides
the same feature set as the pure-Rust RTL8812AU driver — monitor RX and frame
injection on 2.4 and 5 GHz — within the honest limits noted below.

## Verified scope

| Function | Current status on macOS arm64 |
| --- | --- |
| Exclusive USB lifecycle and RX restart | Verified; cooperative cross-process lock added |
| Passive 2.4 GHz / 20 MHz | Verified on channels 1, 6 and 11 |
| Passive 5 GHz / 20 MHz | Verified on channels 36, 44 and 100; traffic also observed on 108 |
| Retuning and RF register readback | Verified across 2.4/5 GHz and back |
| Beacon primary-channel identification | Verified on 36, 44 and 100 |
| RSSI, FCS checking and stripping | Offline tests and hardware observations |
| General `ChipDriver::tx_frame` injection (2.4 + 5 GHz) | Enabled; advertises INJECT (parity with 8812au) |
| Directed Probe Request TX diagnostic | Verified with independent reception and responses |
| Driver reception of discovery responses | Corrected; three replies to three requests observed |
| `set_tx_power` (path-A TXAGC registers) | Implemented; approximate, not efuse-calibrated |
| IQ/LC calibration (`calibrate()`) | Not wired — no-op, as on the 8812au driver |
| 40/80/160 MHz bandwidth | Declared (HT/VHT/BW40/BW80) but only 20 MHz is tuned; vendored 40/80 is a placeholder |
| Managed/station, AP, P2P, system netif | Not implemented (not implemented by any mantis chip) |
| Auto-recovery after unplug/reconnect | Not implemented; the error is propagated |
| Multiple C adapters in one process | Not supported; upstream C RX state is global |
| Linux / Intel macOS builds | Not validated by this integration |

This backend now advertises INJECT and implements general `tx_frame`, so
injection-dependent modules run against it like they do against the RTL8812AU.
Turning on transmission is the point of the merge: use it only against networks
you own or are explicitly authorised to test.

## Build and use

Prerequisites: Rust stable, a C compiler and libusb-1.0 via pkg-config.

```
cargo build --release --locked --bin mantis-cli
```

Without that feature the default build neither links the C backend nor
advertises the experimental USB ID. The monitor supports standard 20 MHz
primary channels in 2.4/5 GHz. Unsupported band/frequency/width combinations
are rejected. The scanner display reflects actual enabled adapter bands.

```
/scan --passive
```

Close any other application using the TP-Link before starting. A per-user
flock prevents simultaneous cooperating Mantis processes; third-party
applications may not respect that lock. Only one adapter on this backend may be
open per process (the vendored C RX engine keeps global state).

## RX loss correction

The original async USB engine left URBs submitted between poll calls but
cleared its callback and temporary context. Synchronous USB control/TX calls
also pump libusb events, so immediate replies completed while that callback
was absent and were discarded. This was reproduced without hardware.

A separately registered persistent idle sink now copies those packets into
an owner-lifetime, bounded queue. Polling drains it before requesting more
frames. No callback retains Rust stack pointers outside a poll. Retuning
cancels old URBs, clears queued old-channel frames, checks the RF channel
register and flushes settling data before exposing frames under a new label.
Unplug/stall/event-loop errors now propagate instead of resembling silence.
The driver exposes idle retained/dropped/queued counters for diagnostics.

The regression test exercises idle completion, copied-buffer lifetime,
active-vs-idle delivery, bounded overflow, cleanup and unplug propagation
under AddressSanitizer/UndefinedBehaviorSanitizer, without opening USB.

## Active discovery diagnostic (`mantis-tx-lab`)

```
cargo build --release --locked --features rtl8821au --bin mantis-tx-lab
./target/release/mantis-tx-lab --help
```

A small demo of the injection path: it builds directed Probe Requests and sends
them through the general `tx_frame`. An explicit SSID, unicast BSSID and a
supported 2.4 or 5 GHz channel are required. It only transmits after receiving
the target's own beacon on-air, so the target must be a real AP within range.
Only use it against networks you own or are explicitly authorised to test.

Without `--run` it only validates arguments and never opens USB. Example dry
run:

```
./target/release/mantis-tx-lab --ssid TestAP --bssid 02:00:00:00:00:01 --channel 6
```

With `--run` it chooses a local diagnostic MAC, verifies the beacon, then sends
directed Probe Requests and listens for directed responses, dumping the TX
registers before/after. No IQ/LC RF calibration is performed; TX uses the
moderate default BB power unless `set_tx_power` is called.

USB acceptance, RF reception and reply reception are reported separately.
TXPAUSE is restored and read back. Positive verification requires matching
Probe Response addresses and SSID, with valid FCS through the RX filter.
Local tests observed three replies during three requests, then two during
a later three-request run, with zero idle-queue drops in both. Wireless
delivery is not guaranteed for every request. A preceding independent monitor captured three originals,
two retries and five router replies; their CRC32 values were verified.
No private network identifiers or raw captures are included in this proposal.

## Reproducible verification

Offline commands (no USB access):

```
cargo test --locked --features rtl8821au --lib rtl8821au
cargo test --locked --features rtl8821au --bin mantis-tx-lab
cargo test --locked --features rtl8821au --bin check_8821au_bands
python3 scripts/test-rtl8821au-native.py
cargo check --locked --no-default-features --lib
```

The current suite passes ten Rust tests plus the native RX regression under
sanitizers. It covers CRC/FCS, channel/band/width validation, scan labels,
parameter bounds, strict response matching, native frame construction,
legacy rate IDs, sequence and checksum, memory lifetime and error propagation.

Separate receive-only hardware checks:

```
cargo build --release --locked --features rtl8821au --bin check_8821au --bin check_8821au_bands
./target/release/check_8821au
./target/release/check_8821au_bands
```

These check lifecycle, FrameGate and restart, then passive retuning and beacon
primary-channel identification. They do not transmit discovery requests.

## Provenance and licensing review

Mantis base: `6ab5c5b1e88333b1acc0ada7c01d75f6d5d7ff24`.

- https://github.com/jacobyoby/rtl8821au-macos
  `98e3cd639b81065eb699aa7dfb98e878a761268e`: userspace C backend.
- https://github.com/26zl/Realtek8821au-Linux-Driver-Monitor-Mode
  `8c554d0a892237ba20823e36b0b4cd39940f9526`: Linux field comparison.
- https://github.com/ivanovborislav/rtl8821au
  `b3545f04d682a26247b0ee8b03a12c4eea5bce8c`: independent matching USB ID
  and legacy descriptor constants.
- https://github.com/morrownr/8821au-20210708 and Linux rtw88 are additional
  architecture/PHY references; their installers were not run.

The Linux references map `2357:0120` to RTL8821, use legacy rate IDs B=8/G=7,
and define the descriptor software-sequence field. The vendored serializer
was corrected accordingly and exposes a pure function for offline tests.
The Linux kernel drivers cannot be installed unchanged as macOS drivers.

Mantis declares MIT, but the reused C backend declares GPL-2.0, retained in
`vendor/rtl8821au/LICENSE`. Embedded firmware retains separate Realtek terms
in `vendor/rtl8821au/LICENCE.rtlwifi_firmware.txt`. Original notices and a
vendored change list remain present. This must not be represented as an
entirely MIT implementation. Maintainer review of architecture and license
compatibility remains necessary before merge/distribution. No approval or
upstream acceptance has been obtained.
