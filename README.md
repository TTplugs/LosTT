# LosTT · LV2 for S2400

Blend twelve tape colour profiles and adjust the stereo spread of speed fluctuations and dropouts.

[Panel and listening guide](docs/LosTT.md) · [R1 measurements](docs/LosTT-resultados.txt)

## S2400 CPU1

**[Download LosTT for ARM64](https://github.com/TTplugs/LosTT/releases/download/s2400-cpu1/LosTT-S2400-CPU1-ARM64.zip)**

The processor caches filter and envelope coefficients and skips redundant smoothing and hum calculations while preserving phase and the noise sequence.

The ARM64 builds matched the previous release bit for bit in the audio tests at 44.1 and 48 kHz under QEMU. Actual CPU savings depend on the project and have not been measured on the S2400 DSP card.

## Build and install

On ARM64 Linux, install GNU Make, GCC, G++, pkg-config and the LV2 development headers. Run the following command from a clean checkout.

```sh
make -j1 all
```

The `.lv2` folders are in the project root. Copy each complete plugin folder to the card’s plugin directory, including the `.so` library, `manifest.ttl` and the other `.ttl` file. Move previous versions outside the scan path to avoid duplicate URIs. Rescan the plugins and start at low volume.

## Verification

The R1 ARM64 builds were tested under QEMU at 44.1 and 48 kHz. See the listening guides for settings and measurements. The panel, sound and CPU load still need checking on a physical S2400.

## 12 Models (requested set)

- `0` VHS
- `1` Porter Studio
- `2` Camcorder
- `3` Dictaphones
- `4` Kids' Toy Tape Machine
- `5` Sony Walkman
- `6` Broken
- `7` Reel-To-Reel
- `8` VCR 2
- `9` Cassette 2
- `10` Cassette 3
- `11` Digital

[Previous README](https://github.com/TTplugs/LosTT/blob/63067e37005fe8125482e927d78ffb4d30e0703d/README.md)
