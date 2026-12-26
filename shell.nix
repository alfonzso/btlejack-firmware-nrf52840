with import <nixpkgs> { config.allowUnfree = true; };

let
  # J-Link is only needed for SWD probes; the PCA10059 dongle flashes over USB DFU.
  # Replace segger-jlink-headless with an empty directory to avoid SEGGER license errors.
  nrfutilPkg = nrfutil.override {
    extensions = [ "nrfutil-device" "nrfutil-nrf5sdk-tools" ];
    segger-jlink-headless = emptyDirectory;
  };
in
mkShell {
  packages = [
    gcc-arm-embedded
    gnumake
    nrfutilPkg
    python3
    usbutils
  ];

  shellHook = ''
    export PATH="${toString ./scripts}:$PATH"
    fw-help
    echo ""
    fw-status
  '';
}
