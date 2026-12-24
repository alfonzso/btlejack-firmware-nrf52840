# btlejack-firmware-nrf52840-dongle

Btlejack-compatible firmware for the **bare nRF52840 USB dongle** (Nordic
PCA10059), so it can be used with the official
[btlejack](https://github.com/virtualabs/btlejack) tool — no micro:bit required.

The existing btlejack firmwares target different hardware/frameworks:
- [`btlejack-firmware`](https://github.com/virtualabs/btlejack-firmware): nRF51 /
  micro:bit v1 (yotta + microbit-dal).
- [`btlejack-firmware-nrf52`](https://github.com/virtualabs/btlejack-firmware-nrf52):
  micro:bit **v2** (CODAL).

Neither runs on a bare nRF52840 USB dongle. This repo ports btlejack's radio and
attack logic to the **Nordic nRF5 SDK** with **native USB CDC** serial output, so
the dongle speaks btlejack's serial protocol directly.

## Status

Work in progress. Done: the promiscuous-capture radio core (proven to capture
real packets on the nRF52840) and the btlejack serial protocol with access
address recovery (SNIFF_AA). The VERSION, RESET and SCAN_AA commands are
implemented; the remaining phases (CRCInit, channel map, hop interval, connection
following) are next.

## Usage (goal)

```bash
# 1. flash the firmware onto the dongle (DFU), see docs/build.md
# 2. use the OFFICIAL btlejack tool with an explicit port:
btlejack -d /dev/ttyACM0 -s      # scan for access addresses
```

## Build

See [docs/build.md](docs/build.md). Requires ARM GCC and the Nordic nRF5 SDK
17.1.0 under `sdk/` (not versioned).

## License and credit

The radio and attack logic is derived from the virtualabs/btlejack(-firmware-nrf52)
projects (MIT). See [LICENSE](LICENSE). Thanks to Damien Cauquil (virtualabs) and
Lancaster University for the original work.
