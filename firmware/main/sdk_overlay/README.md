# R22J224 project-private SDK overlay

This firmware links one changed member of the ESP-IDF v4.4.7 `libesp_system.a` that Arduino-ESP32 2.0.17 ships: `highint_hdl.S.obj`. The change is in a private archive copy, and no framework file changes.

## The change

The `wdt_clr_intr_status` macro cleared the interrupt watchdog's stage 0 interrupt by reading TIMG1 `INT_CLR`, ORing in 4, and writing the result back. It now writes 4. See `esp_system/port/soc/esp32/w1-direct-mask.patch`.

| File | What it is |
|---|---|
| `esp_system/port/soc/esp32/highint_hdl.S.vendor-v4.4.7` | The unmodified official v4.4.7 source |
| `esp_system/port/soc/esp32/highint_hdl.S` | The same file with the patch applied |
| `LICENSE.esp-idf-v4.4.7` | The Apache License 2.0 text from the same tag |
| `PROVENANCE.json` | URLs, hashes, assembly configuration and archive identities |

## Building

Assemble this file with the `qio_qspi` `sdkconfig.h`, even though the firmware image is DIO. The shipped archive member embodies that configuration, and the unpatched source reproduces it only under `qio_qspi` or `qout_qspi`, which give identical objects here.

A plain `pio run` does not apply this overlay. The native candidate recipe assembles it, replaces the one member in a private archive copy, and puts that copy first on the linker search path.
