# ESP32-P4 + ESP32-C6 Tri-Radio 2.4 GHz RF IDS

Hardware-isolated 2.4 GHz sniffer & IDS over 4-bit SDIO (40 MHz) and USB 2.0 High-Speed.

## Architecture
- **ESP32-C6 (RF Sandbox):** Captures Wi-Fi 802.11, BLE 5 Advertising, and IEEE 802.15.4 into a static 16x3584B DMA SRAM pool with 3-level credit backpressure.
- **ESP32-P4 (Host & Memory):** Uses TCM for CRC32C LUT/atomics, HP L2MEM for SDIO/USB DMA rings, and PSRAM (up to 24 MB) as a Flight-Recorder Blackbox. Streams frames over USB 2.0 HS CDC-ACM.
- **Host Bridge:** Converts raw superframes into multi-interface PCAPng for live Wireshark decoding.

## Build & Flash
```bash
# 1. ESP32-C6
cd firmware_c6 && idf.py set-target esp32c6 && idf.py build flash

# 2. ESP32-P4 (default SDIO pins match ESP32-P4-Function-EV-Board; edit via menuconfig)
cd ../firmware_p4 && idf.py set-target esp32p4 && idf.py build flash

# 3. Live Wireshark (connect to P4 USB 2.0 HS OTG port)
pip install -r ../host_tools/requirements.txt
python ../host_tools/rf_wireshark_bridge.py --port /dev/ttyACM0 | wireshark -k -i -
```
