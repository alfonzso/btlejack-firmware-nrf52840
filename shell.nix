with import <nixpkgs> { config.allowUnfree = true; };

let
  # J-Link is only needed for SWD probes; the PCA10059 dongle flashes over USB DFU.
  # Replace segger-jlink-headless with an empty directory to avoid SEGGER license errors.
  nrfutilPkg = nrfutil.override {
    extensions = [ "nrfutil-device" "nrfutil-nrf5sdk-tools" ];
    segger-jlink-headless = emptyDirectory;
  };

  # Shared shell helper library embedded in all fw-* commands.
  commonLib = ''
    set -euo pipefail

    find_repo_root() {
      local dir="$PWD"
      while [ "$dir" != "/" ]; do
        if [ -f "$dir/app/armgcc/Makefile" ]; then
          echo "$dir"
          return 0
        fi
        dir="$(dirname "$dir")"
      done
      if [ -n "''${BTLEJACK_REPO_ROOT:-}" ] && [ -f "$BTLEJACK_REPO_ROOT/app/armgcc/Makefile" ]; then
        echo "$BTLEJACK_REPO_ROOT"
        return 0
      fi
      echo "error: could not locate repo root (app/armgcc/Makefile not found)" >&2
      return 1
    }

    # Find all /dev/ttyACM* ports matching VID:PID (e.g. 1915:520f).
    find_cdc_ports() {
      local want_vid="$1" want_pid="$2" tty dev vid pid
      for tty in /sys/class/tty/ttyACM*; do
        [ -e "$tty" ] || continue
        dev="$(readlink -f "$tty/device/.." 2>/dev/null || true)"
        [ -n "$dev" ] || continue
        vid="$(cat "$dev/idVendor" 2>/dev/null || true)"
        pid="$(cat "$dev/idProduct" 2>/dev/null || true)"
        if [ "$vid" = "$want_vid" ] && [ "$pid" = "$want_pid" ]; then
          echo "/dev/$(basename "$tty")"
        fi
      done
    }

    # Count USB devices matching any known PCA10059 dongle VID:PID.
    count_nordic_dongles() {
      lsusb 2>/dev/null | grep -Ec 'ID 1915:(521f|520f|522a)\b' || true
    }

    ensure_port_rw() {
      local port="$1"
      if [ -r "$port" ] && [ -w "$port" ]; then
        return 0
      fi
      echo "Granting read/write access on $port via setfacl..."
      sudo setfacl -m "u:$USER:rw" "$port"
      if [ ! -r "$port" ] || [ ! -w "$port" ]; then
        echo "error: still no read/write access to $port" >&2
        return 1
      fi
    }

    require_single_cdc_port() {
      local count ports port
      count="$(count_nordic_dongles)"
      if [ "$count" -eq 0 ]; then
        echo "error: no nRF52840 PCA10059 dongle found on USB (expected 1915:520f)" >&2
        return 1
      fi
      if [ "$count" -gt 1 ]; then
        echo "error: multiple Nordic dongles ($count) detected; unplug extras first" >&2
        lsusb | grep -E 'ID 1915:(521f|520f|522a)\b' >&2 || true
        return 1
      fi
      ports="$(find_cdc_ports 1915 520f)"
      if [ -z "$ports" ]; then
        echo "error: dongle is not running our CDC firmware (1915:520f)." >&2
        lsusb | grep -E 'ID 1915:(521f|520f|522a)\b' >&2 || true
        echo "hint: run fw-status or fw-flash first." >&2
        return 1
      fi
      port="$(printf '%s\n' "$ports" | head -n1)"
      ensure_port_rw "$port"
      echo "$port"
    }
  '';

  fwStatus = writeShellScriptBin "fw-status" ''
    ${commonLib}
    root="$(find_repo_root)"
    echo "=== nRF52840 Dongle Status ==="
    if [ -d "$root/sdk/nRF5_SDK_17.1.0_ddde560" ]; then
      echo "SDK     : OK ($root/sdk/nRF5_SDK_17.1.0_ddde560)"
    else
      echo "SDK     : MISSING ($root/sdk/nRF5_SDK_17.1.0_ddde560)"
    fi
    if [ -f "$root/app/armgcc/fw.zip" ]; then
      echo "Package : $root/app/armgcc/fw.zip ($(stat -c '%y' "$root/app/armgcc/fw.zip" | cut -d. -f1))"
    else
      echo "Package : not built yet (run fw-build)"
    fi

    count="$(count_nordic_dongles)"
    if [ "$count" -eq 0 ]; then
      echo "Dongle  : NOT FOUND (no 1915:521f / 1915:520f / 1915:522a on USB)"
      exit 0
    fi
    if [ "$count" -gt 1 ]; then
      echo "Dongle  : WARNING - $count Nordic dongles connected (fw-flash will refuse until only 1 is plugged in):"
      lsusb | grep -E 'ID 1915:(521f|520f|522a)\b' || true
      exit 0
    fi

    if lsusb | grep -q 'ID 1915:521f'; then
      echo "Dongle  : DFU BOOTLOADER (1915:521f) - ready for fw-flash"
    elif lsusb | grep -q 'ID 1915:520f'; then
      port="$(find_cdc_ports 1915 520f | head -n1)"
      if [ -n "$port" ]; then
        perm="no rw (will use setfacl)"
        [ -r "$port" ] && [ -w "$port" ] && perm="rw OK"
        echo "Dongle  : CDC FIRMWARE (1915:520f) on $port [$perm] - buttonless DFU supported"
      else
        echo "Dongle  : CDC FIRMWARE (1915:520f) - no /dev/ttyACM* node yet"
      fi
    elif lsusb | grep -q 'ID 1915:522a'; then
      echo "Dongle  : NORDIC SNIFFER (1915:522a) - press RESET button on dongle to enter DFU"
    fi
  '';

  fwBuild = writeShellScriptBin "fw-build" ''
    ${commonLib}
    root="$(find_repo_root)"
    sdk="$root/sdk/nRF5_SDK_17.1.0_ddde560"
    if [ ! -d "$sdk" ]; then
      echo "error: Nordic nRF5 SDK 17.1.0 not found at $sdk" >&2
      echo "hint : symlink or extract nRF5_SDK_17.1.0_ddde560 under $root/sdk/" >&2
      exit 1
    fi

    app_ver="''${1:-1}"
    gcc_dir="$(dirname "$(command -v arm-none-eabi-gcc)")"
    gcc_ver="$(arm-none-eabi-gcc -dumpversion)"

    echo "[build] Compiling nrf52840_xxaa (gcc $gcc_ver)..."
    make -C "$root/app/armgcc" \
      GNU_INSTALL_ROOT="$gcc_dir/" \
      GNU_VERSION="$gcc_ver" \
      GNU_PREFIX=arm-none-eabi

    hex="$root/app/armgcc/_build/nrf52840_xxaa.hex"
    zip="$root/app/armgcc/fw.zip"
    if [ ! -f "$hex" ]; then
      echo "error: expected hex output missing: $hex" >&2
      exit 1
    fi

    echo "[build] Packaging DFU zip (application-version=$app_ver)..."
    nrfutil pkg generate \
      --hw-version 52 \
      --sd-req 0x00 \
      --application "$hex" \
      --application-version "$app_ver" \
      "$zip"
    echo "[build] Ready: $zip"
  '';

  fwDfu = writeShellScriptBin "fw-dfu" ''
    ${commonLib}
    count="$(count_nordic_dongles)"
    if [ "$count" -eq 0 ]; then
      echo "error: no nRF52840 dongle found on USB" >&2
      exit 1
    fi
    if [ "$count" -gt 1 ]; then
      echo "error: multiple Nordic dongles ($count) detected; unplug extras first" >&2
      exit 1
    fi
    if lsusb | grep -q 'ID 1915:521f'; then
      echo "[dfu] Dongle is already in DFU bootloader mode (1915:521f)."
      exit 0
    fi
    if lsusb | grep -q 'ID 1915:522a'; then
      echo "error: dongle is running Nordic Sniffer (1915:522a), which has no software DFU." >&2
      echo "action: press the physical RESET button on the dongle (red LED will pulse)." >&2
      exit 1
    fi

    port="$(require_single_cdc_port)"
    echo "[dfu] Sending buttonless 'dfu' token to $port (1915:520f)..."
    python3 -c '
import os, sys
fd = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY)
os.write(fd, b"dfu")
os.close(fd)
' "$port"

    for _ in $(seq 1 25); do
      if lsusb | grep -q 'ID 1915:521f'; then
        echo "[dfu] Dongle entered Open DFU Bootloader (1915:521f)."
        exit 0
      fi
      sleep 0.3
    done
    echo "error: timed out waiting for DFU bootloader (1915:521f)" >&2
    exit 1
  '';

  fwFlash = writeShellScriptBin "fw-flash" ''
    ${commonLib}
    root="$(find_repo_root)"
    zip="$root/app/armgcc/fw.zip"

    # Guard 1: verify exactly one supported nRF52840 dongle is present BEFORE doing anything.
    count="$(count_nordic_dongles)"
    if [ "$count" -eq 0 ]; then
      echo "error: no nRF52840 PCA10059 dongle detected on USB; aborting flash." >&2
      echo "hint : plug in the dongle and check with fw-status." >&2
      exit 1
    fi
    if [ "$count" -gt 1 ]; then
      echo "error: $count Nordic dongles detected; refusing to flash ambiguously." >&2
      lsusb | grep -E 'ID 1915:(521f|520f|522a)\b' >&2 || true
      exit 1
    fi
    if lsusb | grep -q 'ID 1915:522a'; then
      echo "error: dongle is running Nordic Sniffer (1915:522a); cannot enter DFU over serial." >&2
      echo "action: press the RESET button on the dongle until the red LED pulses, then re-run fw-flash." >&2
      exit 1
    fi

    # Guard 2: ensure fw.zip exists (build if missing or if --build was passed).
    if [ "''${1:-}" = "--build" ] || [ ! -f "$zip" ]; then
      fw-build
    fi

    # Guard 3: enter DFU mode if currently running CDC firmware (1915:520f).
    if ! lsusb | grep -q 'ID 1915:521f'; then
      fw-dfu
    fi

    # Guard 4: final check that the exact 1915:521f bootloader is present.
    if ! lsusb | grep -q 'ID 1915:521f'; then
      echo "error: DFU bootloader (1915:521f) not present; aborting flash." >&2
      exit 1
    fi

    echo "[flash] Programming $zip to nRF52840 DFU bootloader (1915:521f)..."
    if ! nrfutil device program --traits nordicDfu --firmware "$zip" 2>/dev/null; then
      echo "[flash] Retrying with sudo (USB DFU node permissions)..."
      sudo env "PATH=$PATH" "HOME=$HOME" nrfutil device program --traits nordicDfu --firmware "$zip"
    fi

    echo "[flash] Waiting for CDC firmware (1915:520f) to re-enumerate..."
    port=""
    for _ in $(seq 1 30); do
      if lsusb | grep -q 'ID 1915:520f'; then
        port="$(find_cdc_ports 1915 520f | head -n1)"
        if [ -n "$port" ] && [ -e "$port" ]; then
          break
        fi
      fi
      sleep 0.3
    done

    if [ -z "$port" ]; then
      echo "warning: flashed, but 1915:520f /dev/ttyACM* did not appear within timeout." >&2
      exit 1
    fi

    ensure_port_rw "$port"
    echo "[flash] Success! Dongle is back on $port (1915:520f)."
    python3 -c '
import os, sys, termios, time
fd = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd)
a[0] = a[1] = a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 2
termios.tcsetattr(fd, termios.TCSANOW, a)
termios.tcflush(fd, termios.TCIOFLUSH)
os.write(fd, bytes([0xBC, 0x11, 0x00, 0x00, 0x52]))
time.sleep(0.15)
r = os.read(fd, 32)
os.close(fd)
if len(r) >= 7 and r[0] == 0xBC and r[1] == 0x21:
    print(f"[flash] Verified firmware VERSION {r[4]}.{r[5]}")
else:
    print(f"[flash] warning: unexpected VERSION reply: {r.hex()}", file=sys.stderr)
' "$port"
  '';

  fwScan = writeShellScriptBin "fw-scan" ''
    ${commonLib}
    root="$(find_repo_root)"
    port="$(require_single_cdc_port)"
    exec python3 "$root/tools/follow_2m.py" --device "$port" --scan "$@"
  '';

  fwFollow = writeShellScriptBin "fw-follow" ''
    ${commonLib}
    root="$(find_repo_root)"
    port="$(require_single_cdc_port)"
    exec python3 "$root/tools/follow_2m.py" --device "$port" "$@"
  '';

  fwHelp = writeShellScriptBin "fw-help" ''
    cat <<'EOF'
=== btlejack-firmware-nrf52840-dongle dev shell ===

Commands:
  fw-status             Check SDK, fw.zip, and connected nRF52840 dongle state
  fw-build [ver]        Compile firmware (arm-none-eabi-gcc) and build app/armgcc/fw.zip
  fw-flash [--build]    Verify exactly one dongle is present, enter DFU, flash & verify VERSION
  fw-dfu                Trigger buttonless DFU ('dfu' token on P0.19) on 1915:520f dongle
  fw-scan               Scan live BLE 2M connections (recovers verified AA + CRCInit)
  fw-follow [args...]   Follow a live BLE 2M CSA #2 connection (e.g. fw-follow --aa-prefix 0x5065 --verbose)
  fw-help               Show this message

Guards:
  - fw-flash / fw-dfu / fw-scan / fw-follow match the dongle by USB VID:PID (1915:521f / 1915:520f)
    and refuse to run if 0 or >1 Nordic dongles are attached.
EOF
  '';
in
mkShell {
  packages = [
    gcc-arm-embedded
    gnumake
    nrfutilPkg
    python3
    usbutils
    fwHelp
    fwStatus
    fwBuild
    fwFlash
    fwDfu
    fwScan
    fwFollow
  ];

  shellHook = ''
    export BTLEJACK_REPO_ROOT="$PWD"
    fw-help
    echo ""
    fw-status
  '';
}
