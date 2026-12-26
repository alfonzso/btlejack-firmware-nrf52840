# Build and flash

## Prerequisites
- ARM GCC (`arm-none-eabi-gcc`), e.g. on NixOS:
  `nix-shell -p gcc-arm-embedded gnumake`
- Nordic nRF5 SDK 17.1.0 at the repo root: `sdk/nRF5_SDK_17.1.0_ddde560/`
  (not versioned; the Makefile `SDK_ROOT` points to `../../sdk/...`)
- `nrfutil` with `nrfutil-nrf5sdk-tools` (for `pkg generate`) and
  `nrfutil-device` (for `device program --traits nordicDfu`).

## Build
```bash
cd app/armgcc
G=$(dirname $(command -v arm-none-eabi-gcc))
make GNU_INSTALL_ROOT=$G/ GNU_VERSION=$(arm-none-eabi-gcc -dumpversion) GNU_PREFIX=arm-none-eabi
```

## Flash (DFU, unsigned – for development)
Put the dongle into DFU mode (short press of the RESET button while plugged in,
or send ASCII `dfu` to `/dev/ttyACM0` when this firmware is already running; the
red LED pulses), then:
```bash
nrfutil pkg generate --hw-version 52 --sd-req 0x00 \
  --application _build/nrf52840_xxaa.hex --application-version 1 fw.zip
nrfutil device program --traits nordicDfu --firmware fw.zip
```

## Serial protocol

The firmware uses btlejack's binary framing over native USB CDC
(`[0xBC][op|flags<<4][len_l][len_h][data...][xor_crc]`):

- `0x01` `OP_VERSION` — returns `[3, 0]`
- `0x02` `OP_RESET` — disables the radio and resets active state
- `0x03` `OP_SCAN_AA` — 1M PHY access-address scan (`N_ACCESS_ADDRESS`)
- `0x09` `OP_FOLLOW_2M` — real-time BLE 2M CSA #2 follower (`N_BLE_PKT`)
- `0x0A` `OP_RX_2M` — single-channel hardware BLE 2M RX (`N_BLE_PKT`)
- `0x0B` `OP_DEBUG_2M` — BLE 2M raw preamble / 32-bit AA capture (`N_RAW`)
- `0x0D` `OP_DEBUG_RAW` — BLE 1M raw 10-byte capture (`N_RAW`)
- `0x0E` `OP_DEBUG` — 1M AA recovery on advertising channels
- `0x0F` `OP_STATS` — returns `[pktcount:u32][sent:u32][min_rssi:u8]`
