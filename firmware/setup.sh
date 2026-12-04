#!/usr/bin/env bash
# setup.sh — baixa o pico-sdk 2.1.1 e o FreeRTOS-Kernel V11.1.0 em ./lib e compila o firmware.
# Uso (Linux / macOS / WSL):   ./setup.sh
set -euo pipefail
cd "$(dirname "$0")"

falta=()
for cmd in git cmake arm-none-eabi-gcc; do command -v "$cmd" >/dev/null || falta+=("$cmd"); done
command -v cc >/dev/null || command -v gcc >/dev/null || command -v clang >/dev/null || falta+=("compilador C do PC (para o picotool)")
if [ ${#falta[@]} -gt 0 ]; then
  echo "Faltam: ${falta[*]}"
  echo "  Ubuntu/Debian: sudo apt install git cmake ninja-build gcc g++ gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib"
  echo "  macOS (Homebrew): brew install git cmake ninja && brew install --cask gcc-arm-embedded"
  exit 1
fi

mkdir -p lib
if [ ! -d lib/pico-sdk ]; then
  echo ">> baixando pico-sdk 2.1.1"
  git clone --depth 1 --branch 2.1.1 https://github.com/raspberrypi/pico-sdk.git lib/pico-sdk
  git -C lib/pico-sdk submodule update --init --depth 1 lib/tinyusb
fi
if [ ! -d lib/FreeRTOS-Kernel ]; then
  echo ">> baixando FreeRTOS-Kernel V11.1.0"
  git clone --depth 1 --branch V11.1.0 https://github.com/FreeRTOS/FreeRTOS-Kernel.git lib/FreeRTOS-Kernel
fi

GEN=()
command -v ninja >/dev/null && GEN=(-G Ninja)
cmake -S . -B build "${GEN[@]}" -DPICO_SDK_PATH="$PWD/lib/pico-sdk" -DFREERTOS_KERNEL_PATH="$PWD/lib/FreeRTOS-Kernel"
cmake --build build -j

echo
echo "Pronto: build/colher_rtos.uf2"
echo "Gravar: segure BOOTSEL, ligue o Pico no USB e arraste o .uf2 para o drive RPI-RP2."
