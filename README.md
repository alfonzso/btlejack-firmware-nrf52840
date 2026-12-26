# btlejack-firmware-nrf52840-dongle

Btlejack-compatible firmware for the **bare nRF52840 USB dongle** (Nordic
PCA10059), extended with **BLE 2M PHY passive recovery and real-time CSA #2
connection following** over native USB CDC — no micro:bit required.

The existing btlejack firmwares target different hardware/frameworks:
- [`btlejack-firmware`](https://github.com/virtualabs/btlejack-firmware): nRF51 /
  micro:bit v1 (yotta + microbit-dal).
- [`btlejack-firmware-nrf52`](https://github.com/virtualabs/btlejack-firmware-nrf52):
  micro:bit **v2** (CODAL).

Neither runs on a bare nRF52840 USB dongle, and neither supports BLE 2M PHY or
CSA #2. This repo ports btlejack's framing and 1M radio logic to the **Nordic
nRF5 SDK** with **native USB CDC**, and adds hardware-timed BLE 2M PHY + CSA #2
connection recovery and following.

## Status

Working end-to-end on a single PCA10059 dongle:
- **btlejack serial protocol** over native USB CDC (`VERSION`, `RESET`,
  `SCAN_AA`) + buttonless DFU (`dfu` token triggers pin reset on `P0.19`).
- **BLE 2M PHY passive AA + CRCInit recovery** (`OP_DEBUG_2M`): matches both
  16-bit 2M preambles (`0xAA 0xAA` and `0x55 0x55`) simultaneously, verifies
  candidates with 32-bit hardware sync, and reverses the 24-bit `CRCInit`.
- **Hardware-timed BLE 2M RX** (`OP_RX_2M`): `TIMER0` (1 MHz) + `PPI` capture
  on `RADIO.EVENTS_ADDRESS`, hardware whitening, variable-length PDUs (up to
  255 bytes), and hardware 24-bit CRC.
- **Real-time CSA #2 2M connection follower** (`OP_FOLLOW_2M`): follows live
  connections in sync with automatic `LL_CHANNEL_MAP_IND` and
  `LL_CONNECTION_UPDATE_IND` tracking and streams decoded ATT PDUs over USB.

## Usage

```bash
# 1. Build and flash the firmware onto the dongle (DFU), see docs/build.md

# 2. Scan live BLE 2M connections (recovers verified AA + CRCInit):
python3 tools/follow_2m.py --scan

# 3. Passively follow a live BLE 2M CSA #2 connection (zero reconnect needed):
python3 tools/follow_2m.py --aa-prefix 0x5065 --verbose --jsonl readings.jsonl
```

For classic 1M PHY access-address scanning, the official `btlejack` CLI can also
drive the dongle via `btlejack -d /dev/ttyACM0 -s`.

## Build

See [docs/build.md](docs/build.md). Requires ARM GCC and the Nordic nRF5 SDK
17.1.0 under `sdk/` (not versioned).

## License and credit

The framing and 1M radio logic is derived from the
virtualabs/btlejack(-firmware-nrf52) projects (MIT). See [LICENSE](LICENSE).
Thanks to Damien Cauquil (virtualabs) and Lancaster University for the original
work.
