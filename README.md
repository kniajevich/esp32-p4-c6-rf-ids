# ESP32-P4 + ESP32-C6 Tri-Radio 2.4 GHz RF IDS

[![CI Build](https://github.com/kniajevich/esp32-p4-c6-rf-ids/actions/workflows/build.yml/badge.svg)](https://github.com/kniajevich/esp32-p4-c6-rf-ids/actions/workflows/build.yml)

Hardware-isolated 2.4 GHz sniffer, real-time DSP anomaly detector & MIPI-DSI waterfall over 4-bit SDIO (40 MHz) and USB 2.0 High-Speed.

## Architecture
- **ESP32-C6 (RF Sandbox):** Time-slices Wi-Fi 802.11, BLE 5 Advertising, and IEEE 802.15.4 into a static 16x3584B DMA SRAM pool with 3-level credit backpressure.
- **ESP32-P4 (Host, DSP & Display):**
  - **Memory Tiers:** System TCM for CRC32C LUT/atomics, 640 KB HP L2MEM for SDIO/USB DMA rings, and PSRAM (up to 24 MB) as a Flight-Recorder Blackbox.
  - **Phase 2 IDS & PIE DSP (`ids_dsp.h`):** Computes per-channel occupancy, `esp-dsp` FFT burst energy, and detects `DEAUTH_FLOOD`, `BEACON_SPAM`, `EVIL_TWIN_RSSI`, and `RF_JAMMING` in real time.
  - **Hardware PPA Waterfall (`ui_waterfall.h`):** Renders a scrolling 16-channel RF heatmap & IDS alert banner over MIPI-DSI.
- **Host Bridge (`host_tools/rf_wireshark_bridge.py`):** Emits multi-interface PCAPng to `stdout` (for Wireshark) and live IDS alerts to `stderr`.

## Build & Flash
Prebuilt merged `.bin` images for both SoCs are attached to every tagged GitHub Release.
```bash
# 1. ESP32-C6
cd firmware_c6 && idf.py set-target esp32c6 && idf.py build flash

# 2. ESP32-P4 (default SDIO pins match ESP32-P4-Function-EV-Board; edit via menuconfig)
cd ../firmware_p4 && idf.py set-target esp32p4 && idf.py build flash

# 3. Live Wireshark + IDS alerts (connect to P4 USB 2.0 HS OTG port)
pip install -r ../host_tools/requirements.txt
python ../host_tools/rf_wireshark_bridge.py --port /dev/ttyACM0 | wireshark -k -i -
```
