#!/usr/bin/env bash
# Builds firmware templates into merged images, flashable at 0x0:
#   build/RB-11-<version>/<template>-<version>.bin
# A release also makes the RB-Cloud package, for updates/RB-11/ on the server:
#   build/RB-11-<version>/<template>-<number>-<YYYYMMDD>.tgz
#
# Usage: ./BuildMachine.sh [PATTERN...]   globs on the template name; default: all
#   RS_VERSION=1.2.3   make this release. Without it: the git version, a release only on a tag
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

# A release is N.N.N, each part one digit: RB-01 compares 1.7.4 as the number 174 (RBP-010-54, -56)
release=${RS_VERSION:-}
if [ -z "$release" ]; then
  release=$(git describe --tags --exact-match --dirty 2>/dev/null)
  [[ $release == *-dirty ]] && release= # changed files: not the tag any more
fi
if [ -n "$release" ] && ! [[ $release =~ ^[0-9]\.[0-9]\.[0-9]$ ]]; then
  echo "[ERROR] release $release is not N.N.N with one digit in each part. After 1.7.9 comes 1.8.0" >&2; exit 1
fi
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

# The package of RB-Cloud: one .bin, and in the name the number that RB-01 compares
make_package() { # <template> <image>
  local number=$((10#${release//./}))
  local tgz="$out/$1-$number-$(date +%Y%m%d).tgz"
  tar -C "$out" --owner=0 --group=0 -czf "$tgz" "$(basename "$2")" && echo "[INFO] $tgz"
}

version=${release:-$(git describe --tags --always --dirty 2>/dev/null)}
[ -n "$version" ] || version=$(date +%Y-%m-%d)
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
  if IDF_TARGET=$chip idf.py "${args[@]}" build && check_sim "$t" "$b"/rb*.elf && check_console "$t" "$b/sdkconfig" && check_log "$t" "$b/sdkconfig" && IDF_TARGET=$chip idf.py "${args[@]}" merge-bin -o "$img" && [ -s "$img" ] && { [ -z "$release" ] || make_package "$t" "$img"; }; then
    echo "[INFO] $img"
  else
    echo "[ERROR] $t failed" >&2; failed+=("$t")
  fi
done
[ ${#failed[@]} -eq 0 ] || { echo "[ERROR] failed: ${failed[*]}" >&2; exit 1; }
