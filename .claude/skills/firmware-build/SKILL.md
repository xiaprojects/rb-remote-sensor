---
name: firmware-build
description: Build RB-11 firmware templates into flashable images with ESP-IDF. Use when asked to build, compile or flash, or to check that a change compiles for the ESP32-C3.
---

# Build

```sh
bash -c 'source ~/.espressif/tools/activate_idf_v5.5.5.sh >/dev/null; ./BuildMachine.sh "RB-11-C3-GY91-*"'
# -> build/RB-11-<version>/<template>-<version>.bin, merged, for offset 0x0
```

No argument builds every template, `LIST_ONLY=1 ./BuildMachine.sh` lists them. Source the activate
file inside `bash -c`: run from a script file it exits silently. Each template has its own build
directory and `sdkconfig`; no tracked file changes. A setting belongs in `sdkconfig.defaults`.

# Flash

The user's call: ask first, naming the image and the port.

```sh
esptool.py --chip esp32c3 -p <port> write_flash 0x0 <image>.bin
```

The saved calibration survives this, because `nvs` sits after the app in `partitions.csv`. It is
lost with `erase_flash`. Messages are `$RBDIA` sentences on USB, printed by `tools/rb11.py`; ESP-IDF logs are disabled. Only the ROM text at a reset reaches USB.
