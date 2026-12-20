#!/usr/bin/env bash
# Builds firmware templates into merged images, flashable at 0x0:
#   build/RB-11-<version>/<template>-<version>.bin
#
# Usage: ./BuildMachine.sh [PATTERN...]   globs on the template name; default: all
#   LIST_ONLY=1   print the matching templates and build nothing (no ESP-IDF needed)
# Run it where ESP-IDF v5.5.5 is activated. Nothing tracked is modified.
set -uo pipefail
cd "$(dirname "$0")" || exit 1

templates=()
for f in main/BuildMachine-Template-*.h; do
  t=${f#main/BuildMachine-Template-}; t=${t%.h}
  [ $# -eq 0 ] && templates+=("$t")
  for p in "$@"; do
    # shellcheck disable=SC2053 # the pattern is a glob
    [[ $t == $p ]] && { templates+=("$t"); break; }
  done
done
[ ${#templates[@]} -gt 0 ] || { echo "[ERROR] no template matches: $*" >&2; exit 1; }
if [ -n "${LIST_ONLY:-}" ]; then printf '%s\n' "${templates[@]}"; exit 0; fi

if ! command -v idf.py >/dev/null 2>&1; then
  if [ -x "${IDF_PYTHON_ENV_PATH:-}/bin/python" ] && [ -f "${IDF_PATH:-}/tools/idf.py" ]; then
    # EIM's activate script defines idf.py as a shell function, which scripts do not inherit
    idf.py() { "$IDF_PYTHON_ENV_PATH/bin/python" "$IDF_PATH/tools/idf.py" "$@"; }
  else
    echo "[ERROR] idf.py not found: activate ESP-IDF first" >&2; exit 1
  fi
fi

# Simulated data never ships in a flight image: only BENCH templates may contain it
check_sim() { # <template> <elf>
  [[ $1 == *BENCH* ]] && return 0
  local symbols
  symbols=$(riscv32-esp-elf-nm "$2" 2>/dev/null || xtensa-esp32s3-elf-nm "$2") && [ -n "$symbols" ] || return 1
  if grep -q ' rs_sim_' <<<"$symbols"; then echo "[ERROR] $1 contains the simulator" >&2; return 1; fi
}

# The ROM copies any ESP-IDF console to USB, which carries sentences only
check_console() { # <template> <sdkconfig>
  grep -q '^CONFIG_ESP_CONSOLE_NONE=y' "$2" && grep -q '^CONFIG_ESP_CONSOLE_SECONDARY_NONE=y' "$2" && return 0
  echo "[ERROR] $1 has a console: printf would reach USB" >&2; return 1
}

# No logs in any image
check_log() { # <template> <sdkconfig>
  grep -q '^CONFIG_LOG_MAXIMUM_LEVEL=0$' "$2" && grep -q '^CONFIG_BOOTLOADER_LOG_LEVEL=0$' "$2" && return 0
  echo "[ERROR] $1 has logs enabled" >&2; return 1
}

version=$(git describe --tags --always --dirty 2>/dev/null) || version=$(date +%Y-%m-%d)
out="$PWD/build/RB-11-$version"
failed=()
for t in "${templates[@]}"; do
  case $t in *-C3-*) chip=esp32c3 ;; *-S3-*) chip=esp32s3 ;; *) echo "[ERROR] no chip in $t" >&2; failed+=("$t"); continue ;; esac
  b="$PWD/build/$t"
  # sdkconfig is generated from the defaults: make it again when they change
  [ sdkconfig.defaults -nt "$b/sdkconfig" ] && rm -f "$b/sdkconfig"
  mkdir -p "$out"
  img="$out/$t-$version.bin"
  rm -f "$img"
  args=(-B "$b" "-DSDKCONFIG=$b/sdkconfig" "-DIDF_TARGET=$chip" "-DRS_TEMPLATE=$t" "-DRS_VERSION=$version")
  echo "[INFO] building $t"
  if IDF_TARGET=$chip idf.py "${args[@]}" build && check_sim "$t" "$b"/rb*.elf && check_console "$t" "$b/sdkconfig" && check_log "$t" "$b/sdkconfig" && IDF_TARGET=$chip idf.py "${args[@]}" merge-bin -o "$img" && [ -s "$img" ]; then
    echo "[INFO] $img"
  else
    echo "[ERROR] $t failed" >&2; failed+=("$t")
  fi
done
[ ${#failed[@]} -eq 0 ] || { echo "[ERROR] failed: ${failed[*]}" >&2; exit 1; }
