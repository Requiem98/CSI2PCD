# CSI2PCD Data Acquisition Protocol

This document defines the standardized field, RF firmware, LiDAR registration, and on-disk data protocol for acquiring paired 5 GHz Wi-Fi Channel State Information (CSI) and 3D room point clouds using four ESP32-C5 nodes and a Hesai JT128 LiDAR.

All canonical terms used below are defined in [GLOSSARY.md](../../GLOSSARY.md).

---

## 1. Equipment & Hardware Preparation

### 1.1 Bill of Materials (Per Session)
- **4x ESP32-C5 development boards** with external 5 GHz omnidirectional dipole/whip antennas (IPEX/U.FL), permanently flashed and labeled by role:
  - **1x `RX_SINK`**: Dedicated **Sink Node** connected via USB to the acquisition PC.
  - **3x `SAT_1`, `SAT_2`, `SAT_3`**: Dedicated **Satellite Nodes** powered by USB powerbanks.
- **4x Camera/Sensor Tripods** (`T0`, `T1`, `T2`, `T3`) with quick-release 1/4"-20 top mounts (adapted so either the tennis ball **Registration Marker** or the ESP32-C5 antenna mount locks at the exact same vertical phase-center coordinate).
- **4x Tennis Ball Registration Markers** ($\varnothing \approx 6.7\text{ cm}$), each fitted with a bottom 1/4"-20 female insert or magnetic/pin socket matching the tripod quick-release plate.
- **3x USB Powerbanks** (for `SAT_1`, `SAT_2`, `SAT_3`) + short power cables.
- **1x Acquisition PC/Laptop** (configured for remote trigger from outside the room over **2.4 GHz Wi-Fi, BLE, or Ethernet**, with its **5 GHz Wi-Fi radio disabled** during acquisitions) + **1x USB data/power cable** for `RX_SINK`.
- **1x Hesai JT128 3D LiDAR** + SLAM capture rig/laptop/battery.
- **Pre-marked height tape/stops** on the 4 tripod shafts corresponding to the **Staggered Height Profile**.

### 1.2 Hardware Standardization Rules
1. **Staggered Height Profile (Mandatory)**:
   Mark and label the four tripods permanently as `T0`, `T1`, `T2`, `T3` with four distinct antenna-center heights above the floor:
   - `T0` (`Corner 0`): **$H_0 = 0.80\text{ m}$**
   - `T1` (`Corner 1`): **$H_1 = 1.10\text{ m}$**
   - `T2` (`Corner 2`): **$H_2 = 1.40\text{ m}$**
   - `T3` (`Corner 3`): **$H_3 = 1.70\text{ m}$**
   *(Exact heights may be adjusted slightly if room obstacles require it, provided $H_0 < H_1 < H_2 < H_3$ with $\ge 0.25\text{ m}$ separation so each corner remains uniquely identifiable by height in the SLAM Map and breaks coplanar `Z`-axis ambiguity.)*
2. **Vertical Antenna Polarization**:
   Mount every ESP32-C5 external 5 GHz antenna strictly **vertical** (perpendicular to the floor plane) for uniform azimuth radiation.
3. **Powerbank & Body Placement**:
   Strap each Satellite Node's powerbank to the lower tripod leg **at least $30\text{ cm}$ below the antenna base** so the metal battery housing never shadows the 5 GHz near-field.
4. **Tennis Ball ↔ Antenna Phase-Center Offset**:
   Measure and record the constant vertical offset $\Delta z_{\text{ant}} = z_{\text{antenna\_center}} - z_{\text{ball\_center}}$ once in the lab (ideally $0.00\text{ m}$ by matching the adapter height so the dipole center sits where the ball center was). Store $\Delta z_{\text{ant}}$ in `config_meta.yaml`.

---

## 2. Spatial Layouts & Configurations

Each room can be captured under one or more **Configurations**:

### 2.1 Primary: `Corner Layout`
- Place tripods `T0, T1, T2, T3` near the four room corners in **strict clockwise order** looking from above (`Corner 0` nearest the primary doorway/reference corner, then `Corner 1`, `Corner 2`, `Corner 3` clockwise).
- **Corner Wall Standoff (Critical)**: Keep every tripod center **$40\text{–}50\text{ cm}$ away from both adjacent walls**. Never push an antenna flush into a corner ($< 20\text{ cm}$), which creates corner-reflector standing-wave nulls and saturates receiver AGC.
- Orient each ESP32-C5 board facing inward toward the room center (bisecting the corner angle).

### 2.2 Optional Secondary: `Diamond Layout`
- When time permits, add a second Configuration (`Diamond Layout`) by moving the 4 tripods near the **midpoints of the 4 room walls** (still $40\text{–}50\text{ cm}$ off the wall, clockwise `T0..T3`, preserving `H0..H3`).
- All 6 geometric links in the Diamond Layout slice obliquely through the room's interior furniture zone rather than traveling parallel to walls.

### 2.3 Optional Furniture Permutations
- Where feasible (e.g., chairs pulled out/pushed in, movable table/cart shifted, boxes added, interior doors opened/closed), record **2–3 distinct furniture Configurations** per room.
- Every furniture change or layout change counts as a **new Configuration** and **must** have its own **SLAM Map** (`slam_full_with_balls.pcd`) with Registration Markers in place.

---

## 3. Step-by-Step Field Procedure

Follow this exact sequence for every room (`<room_id>`) and Configuration (`<config_id>`):

### Phase 1 — Tripod Setup and Room `SLAM Map` (Once per Configuration)
1. Place the 4 tripods `T0..T3` in the chosen layout (`Corner Layout` or `Diamond Layout`) at heights $H_0..H_3$ with the $40\text{–}50\text{ cm}$ wall standoff.
2. **Lock tripod legs and vertical columns firmly**—they must **not** move again until all 4 corner Acquisitions for this Configuration are finished.
3. Attach the 4 tennis ball **Registration Markers** onto the tops of `T0..T3`.
4. Ensure the room is in the target furniture state for this Configuration.
5. Walk the room thoroughly with the **Hesai JT128** to capture the complete, occlusion-free **SLAM Map** of the room (walls, floor, ceiling, furniture, and all 4 tennis balls).
6. Verify in preview that all 4 tennis balls are clearly visible, then save as `data/raw/<room_id>/configs/<config_id>/lidar/slam_full_with_balls.pcd`.
7. Record room dimensions and metadata in `room_meta.yaml` and `config_meta.yaml`.
8. **Carry the Hesai JT128 completely out of the room** so zero LiDAR hardware remains in the RF scene.

### Phase 2 — Swap Markers for ESP32-C5 Units
1. Without bumping or shifting any tripod leg or shaft, remove the 4 tennis balls and mount the 4 ESP32-C5 units onto `T0..T3`:
   - `T0` (`Corner 0`): `RX_SINK` (connected via USB to the acquisition PC placed flat on the floor beneath `T0`)
   - `T1` (`Corner 1`): `SAT_1` (on powerbank)
   - `T2` (`Corner 2`): `SAT_2` (on powerbank)
   - `T3` (`Corner 3`): `SAT_3` (on powerbank)
2. Ensure all 4 external 5 GHz antennas are vertical and all 3 powerbanks are powered on and strapped low on the legs ($\ge 30\text{ cm}$ below the antenna base).
3. Verify the acquisition PC's **5 GHz Wi-Fi radio is disabled** and confirm your remote connection (2.4 GHz Wi-Fi, BLE, or Ethernet) works from outside the room.

### Phase 3 — CSI `Acquisitions` (4x Corner Rotation, Remotely Triggered)
Because `RX_SINK` and `SAT_1..SAT_3` have dedicated fixed firmwares, you **never re-flash or reconfigure any ESP32** between corners. Rotate `RX_SINK` manually across `rx_corner = 0, 1, 2, 3` following this deterministic corner-swap table (keeping the tripods themselves completely stationary):

| Acquisition (`rx_corner`) | Output File | Physical Swap Action | Corner 0 (`T0`) | Corner 1 (`T1`) | Corner 2 (`T2`) | Corner 3 (`T3`) |
| --- | --- | --- | --- | --- | --- | --- |
| `0` | `acq_rx_node0.csv` | Initial placement | **`RX_SINK`** | `SAT_1` | `SAT_2` | `SAT_3` |
| `1` | `acq_rx_node1.csv` | Swap `RX_SINK` ↔ `SAT_1` | `SAT_1` | **`RX_SINK`** | `SAT_2` | `SAT_3` |
| `2` | `acq_rx_node2.csv` | Swap `RX_SINK` ↔ `SAT_2` | `SAT_1` | `SAT_2` | **`RX_SINK`** | `SAT_3` |
| `3` | `acq_rx_node3.csv` | Swap `RX_SINK` ↔ `SAT_3` | `SAT_1` | `SAT_2` | `SAT_3` | **`RX_SINK`** |

For each `rx_corner` in `0, 1, 2, 3`:
1. Perform the swap indicated in the table above (move only the top ESP32-C5 head/power cable and the PC under the active `RX_SINK` tripod; **never move the tripod legs or height locks**).
2. **Exit the room and close the door** before starting capture.
3. From outside the room via remote connection to the acquisition PC, start the 60-second **Acquisition** (`--rx-corner <0..3>`):
   - `t = 0.0s .. 20.0s`: **Sender Turn 1** (`SAT_1` active; `SAT_2`, `SAT_3` silent)
   - `t = 20.0s .. 40.0s`: **Sender Turn 2** (`SAT_2` active; `SAT_1`, `SAT_3` silent)
   - `t = 40.0s .. 60.0s`: **Sender Turn 3** (`SAT_3` active; `SAT_1`, `SAT_2` silent)
   - Zero head/tail drop is needed because the room is already unoccupied from `t = 0.0s` to `t = 60.0s`.
4. Wait outside until the PC script reports `60.0s COMPLETE`, verify packet counts across all 3 Satellite Nodes and all 4 channels, and save as `acquisitions/acq_rx_node<rx_corner>.csv`.

### Phase 4 — Next Configuration (Optional)
- To record the **Diamond Layout** or a **Furniture Permutation**, return to **Phase 1** with a new `<config_id>`.

---

## 4. RF & Firmware Protocol Specification

### 4.1 Operating Band, Channels & Bandwidth
- **Band**: 5 GHz non-DFS channels only (to prevent DFS radar-avoidance pauses or forced channel switches).
- **Bandwidth**: Maximum clean bandwidth supported by ESP32-C5 CSI extraction (**40 MHz HT40/HE40** preferred; 20 MHz fallback if firmware buffer limits require it).
- **Channel Block Sequence** (4 non-overlapping 40 MHz primary+secondary pairs across UNII-1 & UNII-3):
  - **Block 1 (`0..5s` of turn)**: Channel **36** (5180 MHz, HT40+) — **Home Channel**
  - **Block 2 (`5..10s` of turn)**: Channel **44** (5220 MHz, HT40+)
  - **Block 3 (`10..15s` of turn)**: Channel **149** (5745 MHz, HT40+)
  - **Block 4 (`15..20s` of turn)**: Channel **157** (5785 MHz, HT40+)

### 4.2 Sink-Driven Turn-Taking & Channel-Swap State Machine

```text
  PC (remote start) ──USB──▶ RX_SINK (Home Ch 36)
                                │
   ┌────────────────────────────┴────────────────────────────┐
   ▼  For active_sat in [SAT_1, SAT_2, SAT_3] (20s each):    │
   │                                                         │
   │   For ch in [Ch 36, Ch 44, Ch 149, Ch 157] (5s each):   │
   │     1. Poll active_sat on current channel for 5.0s      │
   │        (active_sat bursts CSI frames at ~100 Hz;        │
   │         other 2 SAT nodes remain silent on Ch 36)       │
   │     2. At 5.0s boundary, RX_SINK sends:                 │
   │          CMD_SWITCH(active_sat, next_ch)                │
   │        and waits up to 10 ms for ACK_SWITCH             │
   │        (up to 5 retries before switching channel)       │
   │     3. Both RX_SINK and active_sat call                 │
   │          esp_wifi_set_channel(next_ch, ...)             │
   │                                                         │
   │   End of 20s Sender Turn:                               │
   │     Both RX_SINK and active_sat return to Home Ch 36    │
   └─────────────────────────────────────────────────────────┘
```

#### Key Firmware Rules
1. **Sequential 20-Second Sender Turns (`3 × 20s = 60s`)**:
   - `RX_SINK` activates one Satellite Node at a time (`SAT_1` for `0..20s`, `SAT_2` for `20..40s`, `SAT_3` for `40..60s`).
   - Satellite Nodes **never transmit autonomously**; a Satellite Node only transmits when polled by `RX_SINK` with its matching `target_sat_id` (`1`, `2`, or `3`).
2. **5-Second Contiguous Channel Blocks (`4 × 5s = 20s`)**:
   - Inside each 20-second **Sender Turn**, `RX_SINK` keeps the active Satellite Node on `Ch 36` for 5 s, then steps `Ch 36 → Ch 44 → Ch 149 → Ch 157` (5 s per **Channel Block**), and returns both to **Home Channel `Ch 36`** at the end of the 20 s turn before polling the next Satellite Node.
3. **Handshake Channel Swap (`CMD_SWITCH` / `ACK_SWITCH`)**:
   - Before leaving a channel, `RX_SINK` transmits `CMD_SWITCH(target_sat_id, next_ch)` and waits up to `10 ms` for `ACK_SWITCH(target_sat_id, next_ch)` (retrying up to `5` times). Only after receiving the ACK (or exhausting retries) does `RX_SINK` call `esp_wifi_set_channel(next_ch, ...)`.
4. **Self-Healing `500 ms` Home-Channel Watchdog**:
   - Every Satellite Node runs a watchdog timer whenever it is on a secondary channel (`Ch 44`, `Ch 149`, or `Ch 157`). If it receives **zero packets from `RX_SINK` for `500 ms`**, it immediately calls `esp_wifi_set_channel(36, ...)` and reverts to idle listening on **Home Channel `Ch 36`**.
   - Idle Satellite Nodes always stay parked on `Ch 36` so they are guaranteed to hear `RX_SINK` when their Sender Turn starts.

### 4.3 Lossless Raw Logging Fields (`wifi_csi_info_t`)
Every received CSI frame must be logged losslessly with zero on-device phase or amplitude stripping:
- `t_rel_s` (float64): Seconds since acquisition start (`0.000` to `60.000`)
- `timestamp_us` (uint64): Hardware RX microsecond timestamp (`rx_ctrl.timestamp`)
- `sender_turn` (uint8): Active turn (`1`, `2`, or `3`)
- `tx_sat_id` (uint8): Physical Satellite ID (`1`, `2`, or `3`)
- `tx_corner_id` (uint8), `rx_corner_id` (uint8): Logical corner ID (`0..3`) derived from the Corner-Swap Table
- `tx_mac` (str), `rx_mac` (str)
- `seq_num` (uint32)
- `channel` (uint8), `secondary_channel` (uint8), `cwb` (uint8, 0=20MHz / 1=40MHz)
- `sig_mode` (uint8: 0=non-HT, 1=HT, 3=HE), `mcs` (uint8), `stbc` (uint8)
- `rssi` (int8), `noise_floor` (int8), `agc_gain` (uint8, if exposed by C5 `rx_ctrl`)
- `rx_state` (uint8)
- `csi_len` (uint16): Raw byte length
- `csi_iq` (bytes / int8 array): Raw interleaved `[imag, real, ...]` (or `[real, imag]` per ESP32-C5 SDK spec) subcarrier buffer.

---

## 5. Point Cloud Registration & Preprocessing Pipeline

### 5.1 Quality & Static Variance Gate (Per Acquisition)
1. Partition each 60-second Acquisition by `(tx_corner_id, channel)` (`3 Satellite Corners × 4 Channels = 12` 5-second Channel Blocks).
2. Compute per-block normalized amplitude variance. Flag any block exhibiting transient Doppler spikes (e.g., someone walked past a thin wall/door) for manual inspection or rejection.
3. Verify all 3 Satellite Nodes and all 4 sweep channels (`36, 44, 149, 157`) recorded complete 5-second blocks with expected packet counts.

### 5.2 CSI Sanitization (Offline Preprocessing)
- **Amplitude Power Normalization**: Scale complex CSI by received power (`rssi` / `noise_floor`) to undo per-packet AGC gain jumps.
- **Phase Sanitization**: Unwrap raw subcarrier phases $\angle H(f_k)$ and remove linear phase slope (Packet Detection Delay + Sampling Frequency Offset) and constant random initial phase offset per packet, retaining the cleaned complex tensor or `[amplitude, sanitized_phase]`.

### 5.3 LiDAR Registration & Target Generation
1. **Tennis-Ball Sphere Fitting**: Extract spherical clusters above the 4 tripod poles in `slam_full_with_balls.pcd`, fit a sphere of radius $r \approx 3.35\text{ cm}$ to each, and sort the 4 centers by `Z` ($H_0 < H_1 < H_2 < H_3$) to assign `Corner 0..3`. Apply $\Delta z_{\text{ant}}$ to obtain exact antenna coordinates $\mathbf{p}_0, \mathbf{p}_1, \mathbf{p}_2, \mathbf{p}_3$ in the SLAM Map coordinate frame.
2. **Ball & Tripod Removal**: Remove all points belonging to the 4 tennis balls and 4 tripods from `slam_full_with_balls.pcd` to produce `gt_slam_clean.ply`.
3. **Sensor-Centric Frame Transform**: For each active `rx_corner` $k \in \{0,1,2,3\}$:
   - Set origin at $\mathbf{p}_k$ (the active `RX_SINK` antenna coordinate).
   - Set `+Z` aligned with gravity (world up).
   - Set `+X` along the horizontal projection of $\mathbf{p}_{(k+1)\bmod 4} - \mathbf{p}_k$, and `+Y = +Z \times +X`.
   - Transform both `gt_slam_clean.ply` and all 4 node coordinates into this Sensor-Centric Frame.
4. **Canonical Downsampling**: Generate Farthest Point Sampling (FPS) targets at $N \in \{1200, 2048, 4096\}$ points alongside the full dense cloud.

---

## 6. On-Disk Dataset Directory Contract

```text
data/
  raw/
    <room_id>/                                  # e.g., room_01_office_a/
      room_meta.yaml                            # dimensions_m, wall_material, floor_type, notes, date
      configs/
        <config_id>/                            # e.g., cfg_01_corners_default/, cfg_02_diamond/
          config_meta.yaml                      # layout_type (corners|diamond), heights_m, delta_z_ant_m, furniture_notes
          lidar/
            slam_full_with_balls.pcd            # Hesai JT128 SLAM Map with 4 tennis-ball Registration Markers
            node_positions.json                 # ball_centers_slam, antenna_centers_slam
          acquisitions/
            acq_rx_node0.csv                    # 60s lossless CSI + rx_ctrl log (RX_SINK at Corner 0)
            acq_rx_node1.csv                    # 60s lossless CSI + rx_ctrl log (RX_SINK at Corner 1)
            acq_rx_node2.csv                    # 60s lossless CSI + rx_ctrl log (RX_SINK at Corner 2)
            acq_rx_node3.csv                    # 60s lossless CSI + rx_ctrl log (RX_SINK at Corner 3)
  processed/
    <room_id>/
      <config_id>/
        gt_slam_clean.ply                       # clean SLAM point cloud (no tripods/balls)
        samples/
          rx_node<0..3>/
            csi_sanitized.npz                   # sanitized 3x20s (12x5s) CSI tensor + node_coords_sensor_frame
            gt_slam_fps_2048.npy                # FPS-downsampled target in Sensor-Centric Frame
```
