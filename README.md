# btlejack-firmware-nrf52840-dongle

Btlejack-kompatibilis firmware a **csupasz nRF52840 USB dongle-ra** (Nordic
PCA10059), hogy a hivatalos [btlejack](https://github.com/virtualabs/btlejack)
eszközzel használható legyen — micro:bit nélkül.

A meglévő btlejack firmware-ek más hardverre/keretrendszerre készültek:
- [`btlejack-firmware`](https://github.com/virtualabs/btlejack-firmware): nRF51 /
  micro:bit v1 (yotta + microbit-dal).
- [`btlejack-firmware-nrf52`](https://github.com/virtualabs/btlejack-firmware-nrf52):
  micro:bit **v2** (CODAL).

Egyik sem fut a csupasz nRF52840 USB dongle-on. Ez a repo a btlejack rádiós és
támadó-logikáját a **Nordic nRF5 SDK**-ra portolja, **natív USB CDC** soros
kimenettel, így a dongle közvetlenül beszéli a btlejack soros protokollját.

## Állapot

Folyamatban. Kész: a promiszkuusz vételi rádió-mag (igazoltan fog valódi
csomagokat az nRF52840-en). Készül: a btlejack soros protokoll és a hozzáférési
cím (access address) visszafejtése.

## Használat (cél)

```bash
# 1. firmware flashelése a dongle-ra (DFU), lásd docs/
# 2. a HIVATALOS btlejack eszközzel, explicit porttal:
btlejack -d /dev/ttyACM0 -s      # access address keresése
```

## Fordítás

Lásd [docs/build.md](docs/build.md). Kell: ARM GCC, Nordic nRF5 SDK 17.1.0 a
`sdk/` alatt (nincs verziózva).

## Licenc és eredet

A rádiós és támadó-logika a virtualabs/btlejack(-firmware-nrf52) projektekből
származik (MIT). Lásd [LICENSE](LICENSE). Köszönet Damien Cauquil (virtualabs)
és a Lancaster University munkájáért.
