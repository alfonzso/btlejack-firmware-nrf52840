# Build and flash

## Prerequisites
- ARM GCC (`arm-none-eabi-gcc`), e.g. on NixOS: `nix-shell -p gcc-arm-embedded gnumake`
- Nordic nRF5 SDK 17.1.0 at the repo root: `sdk/nRF5_SDK_17.1.0_ddde560/`
  (not versioned; the Makefile `SDK_ROOT` points to `../../sdk/...`)

## Build
```bash
cd app/armgcc
G=$(dirname $(command -v arm-none-eabi-gcc))
make GNU_INSTALL_ROOT=$G/ GNU_VERSION=$(arm-none-eabi-gcc -dumpversion) GNU_PREFIX=arm-none-eabi
```

## Flash (DFU, unsigned – for development)
Put the dongle into DFU mode (short press of the RESET button while plugged in;
the red LED pulses), then:
```bash
nrfutil pkg generate --hw-version 52 --sd-req 0x00 \
  --application _build/nrf52840_xxaa.hex --application-version 1 fw.zip
nrfutil device program --traits nordicDfu --firmware fw.zip
```

## Serial protocol

The firmware implements the btlejack serial framing on native USB CDC
(115200 8N1), so the official `btlejack` tool drives it via `-d /dev/ttyACM0`.
Implemented commands: `VERSION` (0x01), `RESET` (0x02), `SCAN_AA` (0x03). The
access-address scan hops across all 37 data channels and emits
`N_ACCESS_ADDRESS` notifications.
