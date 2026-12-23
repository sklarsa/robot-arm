#!/bin/sh
# ./flash.sh [port]   build and flash ESP32-C6 over USB.
# Set WIFI_SSID, WIFI_PASSWORD, and QUESTDB_ADDR via env vars, a local .env file, or SOPS_SECRETS_FILE.
set -e
cd "$(dirname "$0")"
if [ -f .env ]; then
    set -a
    # shellcheck disable=SC1091
    . ./.env
    set +a
fi
if [ -n "${SOPS_SECRETS_FILE:-}" ] && { [ -z "${WIFI_SSID:-}" ] || [ -z "${WIFI_PASSWORD:-}" ]; }; then
    s() { sops -d --extract "[\"$1\"]" "$SOPS_SECRETS_FILE"; }
    export WIFI_SSID="${WIFI_SSID:-$(s wifi_ssid)}"
    export WIFI_PASSWORD="${WIFI_PASSWORD:-$(s wifi_password)}"
fi
: "${WIFI_SSID:?Set WIFI_SSID (env var or .env)}"
: "${WIFI_PASSWORD:?Set WIFI_PASSWORD (env var or .env)}"
: "${QUESTDB_ADDR:?Set QUESTDB_ADDR (e.g. 192.168.1.10:9000)}"
export WIFI_SSID WIFI_PASSWORD QUESTDB_ADDR
cargo build --release
exec espflash flash --chip esp32c6 --non-interactive -p "${1:-/dev/ttyACM0}" target/riscv32imac-unknown-none-elf/release/robot-arm
