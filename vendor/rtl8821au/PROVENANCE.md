# Vendored userspace backend

Origin: https://github.com/jacobyoby/rtl8821au-macos

Commit: `98e3cd639b81065eb699aa7dfb98e878a761268e`

The `src` directory contains the C/H modules required by the HAL/RX path and
their dependencies. Standalone command-line tools are not included. Original
file notices and the top-level GPL-2.0 license are retained. The embedded
firmware retains its Realtek redistribution license.

Local changes to this vendored snapshot:

- `src/rtl_tx.c`: factored a pure descriptor serializer; corrected legacy
  RATE_ID values to B=8/G=7, software descriptor sequence and group-address bit.
- `src/rtl_tx.h`: declared the pure descriptor serializer.
- `src/rtl_rx.c` and `src/rtl_rx.h`: added an owner-lifetime idle sink for
  USB completions between polls; propagate receive/event-loop errors.

Reference for field comparison:
https://github.com/26zl/Realtek8821au-Linux-Driver-Monitor-Mode
commit `8c554d0a892237ba20823e36b0b4cd39940f9526`.

The Rust/C bridge is outside this vendor directory. The integration is enabled
by default (the `rtl8821au` Cargo feature); because the default binary links
this GPL-2.0 driver, the combined work is distributed under GPL-2.0. Build with
`--no-default-features` to omit it. See `docs/RTL8821AU.md` for validation
status and the top-level `NOTICE` for licensing.

Additional source comparison:
https://github.com/ivanovborislav/rtl8821au
commit `b3545f04d682a26247b0ee8b03a12c4eea5bce8c`.
