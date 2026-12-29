#!/bin/sh
# ./center.sh [port]   flash standalone 1500 us servo-centering firmware (no Wi-Fi needed).
set -e
cd "$(dirname "$0")"
cargo build --release --bin center
exec espflash flash --monitor --chip esp32c6 -p "${1:-/dev/ttyACM0}" target/riscv32imac-unknown-none-elf/release/center
