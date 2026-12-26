# Shared helpers for nRF52840 PCA10059 dev scripts (sourced, not executed directly).

find_repo_root() {
  local dir
  dir="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
  if [ -f "$dir/app/armgcc/Makefile" ]; then
    echo "$dir"
    return 0
  fi
  echo "error: could not locate repo root (app/armgcc/Makefile not found)" >&2
  return 1
}

# Find all /dev/ttyACM* ports matching USB VID:PID (e.g. 1915 520f).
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
