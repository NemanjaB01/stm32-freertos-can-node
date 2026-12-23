#!/usr/bin/env bash
# Command-line firmware build that mirrors the STM32CubeIDE "Debug" configuration.
# Used by CI and by tools/stack_analysis.py (needs the .su/.ci files it emits).
#
# Usage: tools/build_firmware.sh [build-dir]
#        BUILD_CONFIG=Release tools/build_firmware.sh build/release
# Needs arm-none-eabi-gcc on PATH, or ARM_GCC_PREFIX set to the toolchain prefix
# (e.g. /opt/st/stm32cubeide_x/plugins/...gnu-tools-for-stm32.../tools/bin/arm-none-eabi-).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$(realpath -m "${1:-$ROOT/build/firmware}")"
case "$OUT" in
  /|"$ROOT"|"$HOME") echo "refusing to use $OUT as build directory" >&2; exit 1 ;;
esac
PREFIX="${ARM_GCC_PREFIX:-arm-none-eabi-}"
CC="${PREFIX}gcc"
SIZE="${PREFIX}size"

CPU=(-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
DEFS=(-DUSE_HAL_DRIVER -DSTM32F411xE)
if [[ "${BUILD_CONFIG:-Debug}" == "Debug" ]]; then
  DEFS+=(-DDEBUG)
fi
INCS=(
  -I"$ROOT/Core/Inc"
  -I"$ROOT/Drivers/STM32F4xx_HAL_Driver/Inc"
  -I"$ROOT/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
  -I"$ROOT/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
  -I"$ROOT/Drivers/CMSIS/Include"
  -I"$ROOT/Middlewares/Third_Party/FreeRTOS/Source/include"
  -I"$ROOT/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS"
  -I"$ROOT/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F"
)
CFLAGS=("${CPU[@]}" -std=gnu11 -g3 -Os -ffunction-sections -fdata-sections
        -Wall --specs=nano.specs -fstack-usage -fcallgraph-info=su)
# Application code gets stricter warnings than the vendor code.
APP_WARN=(-Wextra -Werror)

rm -rf "$OUT"
mkdir -p "$OUT"

mapfile -t SOURCES < <(cd "$ROOT" && find Core Drivers Middlewares -name '*.c' | sort)
OBJS=()
for src in "${SOURCES[@]}"; do
  obj="$OUT/${src%.c}.o"
  mkdir -p "$(dirname "$obj")"
  extra=()
  case "$src" in
    Core/Src/app_*|Core/Src/crc8.c|Core/Src/can_protocol.c|Core/Src/task_monitor.c|\
    Core/Src/safety.c|Core/Src/timing_stats.c|Core/Src/fault_injection.c|\
    Core/Src/node_messages.c|Core/Src/mcp2515.c)
      extra=("${APP_WARN[@]}") ;;
  esac
  (cd "$(dirname "$obj")" && "$CC" "${CFLAGS[@]}" "${extra[@]}" "${DEFS[@]}" "${INCS[@]}" \
      -c "$ROOT/$src" -o "$obj")
  OBJS+=("$obj")
done

"$CC" "${CPU[@]}" -x assembler-with-cpp -g3 -c "$ROOT/Core/Startup/startup_stm32f411retx.s" \
  -o "$OUT/startup.o"
OBJS+=("$OUT/startup.o")

"$CC" "${CPU[@]}" -T"$ROOT/STM32F411RETX_FLASH.ld" --specs=nosys.specs --specs=nano.specs \
  -Wl,-Map="$OUT/DataLogger.map" -Wl,--gc-sections -static \
  -Wl,--start-group -lc -lm -Wl,--end-group \
  "${OBJS[@]}" -o "$OUT/DataLogger.elf"

"$SIZE" "$OUT/DataLogger.elf"
echo "Built $OUT/DataLogger.elf"
