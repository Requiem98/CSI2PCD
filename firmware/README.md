# CSI2PCD ESP32-C5 Firmware

Dedicated ESP-IDF v6.0+ firmwares for the 4-node **Rig** (`ESP32C5-WROOM-1U` with external 5 GHz IPEX antennas):

| Role | Project | Baked MAC | Purpose |
| --- | --- | --- | --- |
| `RX_SINK` | [`rx_sink/`](./rx_sink/) | `1a:00:00:00:00:00` | USB-connected **Sink Node**: polls satellites across 5 GHz channels (`36, 44, 149, 157`) and streams lossless framed CSI records to the PC |
| `SAT_1` | [`sat_node/`](./sat_node/) (`-DSAT_ID=1`) | `1a:00:00:00:00:01` | Battery-powered **Satellite Node 1** |
| `SAT_2` | [`sat_node/`](./sat_node/) (`-DSAT_ID=2`) | `1a:00:00:00:00:02` | Battery-powered **Satellite Node 2** |
| `SAT_3` | [`sat_node/`](./sat_node/) (`-DSAT_ID=3`) | `1a:00:00:00:00:03` | Battery-powered **Satellite Node 3** |

## Building & Flashing

Build all four firmwares cleanly into isolated build directories (`build`, `build_sat1`, `build_sat2`, `build_sat3`):

```bash
chmod +x firmware/flash.sh
./firmware/flash.sh build-all
```

Flash each labeled ESP32-C5 board (omit the port argument to let `idf.py` auto-detect):

```bash
./firmware/flash.sh flash rx_sink /dev/ttyACM0 #(or /dev/ttyUSB0 depending on the pc)
./firmware/flash.sh flash sat1    /dev/ttyACM0
./firmware/flash.sh flash sat2    /dev/ttyACM0
./firmware/flash.sh flash sat3    /dev/ttyACM0
```

## Running a 60s Acquisition on the Acquisition PC

Pre-flight check (pings `SAT_1..3` on **Home Channel** `Ch 36`):

```bash
python3 tools/acquire_csi.py --check-only --port /dev/ttyACM0
```

Record an **Acquisition** for corner `k` (`0..3`) into `data/raw/<room_id>/configs/<config_id>/acquisitions/acq_rx_node<k>.csv`:

```bash
python3 tools/acquire_csi.py --rx-corner 0 --config-dir data/raw/room_01/configs/cfg_01_corners --port /dev/ttyACM0
```

Supports both UART (`921600` baud, `/dev/ttyUSB*`) and native USB Serial/JTAG (`/dev/ttyACM*`) on `RX_SINK`.
