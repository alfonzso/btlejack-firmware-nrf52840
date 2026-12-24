# Fordítás és flashelés

## Előfeltételek
- ARM GCC (`arm-none-eabi-gcc`), pl. NixOS-en `nix-shell -p gcc-arm-embedded gnumake`
- Nordic nRF5 SDK 17.1.0 a repo gyökerében: `sdk/nRF5_SDK_17.1.0_ddde560/`
  (nincs verziózva; a Makefile `SDK_ROOT`-ja `../../sdk/...`-ra mutat)

## Fordítás
```bash
cd app/armgcc
G=$(dirname $(command -v arm-none-eabi-gcc))
make GNU_INSTALL_ROOT=$G/ GNU_VERSION=$(arm-none-eabi-gcc -dumpversion) GNU_PREFIX=arm-none-eabi
```

## Flashelés (DFU, aláíratlan – fejlesztéshez)
A dongle-t DFU módba kell tenni (RESET gomb rövid nyomása bedugva; piros LED pulzál),
majd:
```bash
nrfutil pkg generate --hw-version 52 --sd-req 0x00 \
  --application _build/nrf52840_xxaa.hex --application-version 1 fw.zip
nrfutil device program --traits nordicDfu --firmware fw.zip
```
