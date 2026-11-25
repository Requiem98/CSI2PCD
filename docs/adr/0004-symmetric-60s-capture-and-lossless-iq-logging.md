# Remote-Triggered 60s Sequential Capture and Lossless Raw I/Q Logging

Status: accepted

## Context & Decision

Rather than starting the acquisition inside the room and cropping 20-second head/tail guard intervals, the operator exits the room first and connects remotely to the acquisition PC (over 2.4 GHz Wi-Fi, BLE, or Ethernet, with the PC's 5 GHz Wi-Fi radio disabled) to start each **Acquisition** while the room is completely unoccupied. Consequently, head/tail cropping is eliminated: every Acquisition records **60 seconds** of clean static CSI divided into three sequential 20-second **Sender Turns** (`0..20s = SAT_1`, `20..40s = SAT_2`, `40..60s = SAT_3`), and firmware logs **lossless raw complex I/Q subcarriers and full ESP-IDF `rx_ctrl` metadata** rather than pre-stripped amplitudes.

## Considered Options

- **In-room start/stop with 20s head + 20s tail crop**: dropped because triggering remotely from outside keeps the entire 60-second window free of operator Doppler reflections, allowing the full 60 seconds to be dedicated to `3 × 20s` Sender Turns.
- **5 GHz Wi-Fi remote desktop during acquisition**: rejected because active 5 GHz traffic between the operator's remote device and the acquisition PC inside the room would inject co-band 5 GHz interference into the CSI capture.
- **Amplitudes-only logging or on-device phase unwrapping**: rejected because ESP32-C5 CSI exhibits per-packet AGC gain scaling, Packet Detection Delay (PDD), and Sampling Frequency Offset (SFO); discarding raw complex values or `rssi` makes offline phase sanitization and power calibration impossible.

## Consequences

- Zero seconds of captured CSI are discarded to guard windows; every second of the 60-second Acquisition maps directly to one active Satellite Node and one active 5 GHz Channel Block.
- The Static Variance Gate still runs across the full 60s log to catch accidental external disturbances (e.g., someone walking near a thin wall or door).
- Preprocessing pipelines can independently experiment with RSSI-weighted amplitude normalization, linear phase-slope sanitization, and window slicing without re-acquiring raw room data.
