# Sink-Polled Sequential Sender Turns and Channel-Block Sweep

Status: accepted

## Context & Decision

Unmodified 3-TX -> 1-RX Star transmissions suffer CSMA/CA collisions, unpredictable inter-packet timing, and cannot synchronize 5 GHz channel hopping across battery-powered Satellite Nodes without external clocks. We standardize on **1 Dedicated Sink Node (`RX_SINK` on USB) + 3 Dedicated Satellite Nodes (`SAT_1`, `SAT_2`, `SAT_3` on powerbanks)** with manual 4-corner RX rotation and **Sink-triggered ESP-NOW polling** organized into **Sequential 20-Second Sender Turns (`3 × 20s = 60s` per Acquisition)**. Each 20-second Sender Turn is subdivided into four **5-Second Contiguous Channel Blocks** across non-DFS 5 GHz channels (`Ch 36 -> Ch 44 -> Ch 149 -> Ch 157`), coordinated via explicit `CMD_SWITCH`/`ACK_SWITCH` handshakes and protected by a `500 ms` **Home Channel (`Ch 36`)** watchdog on every Satellite Node.

## Considered Options

- **Free-running TX beacons to 1 RX**: rejected due to 5 GHz CSMA contention, packet bursts, and inability to coordinate multi-channel frequency sweeping across nodes.
- **Interleaved micro-turns or sub-second channel hopping**: rejected because the room is static and unoccupied during the remotely triggered Acquisition; 5-second contiguous Channel Blocks yield identical static multipath information while cutting channel-switch transitions to just 3 per Sender Turn and guaranteeing rendezvous on `Ch 36`.
- **TDMA Mesh only**: deferred so field data collection can proceed immediately with a single dedicated `RX_SINK` firmware and three dedicated `SAT_1..SAT_3` firmwares without role-switching or multi-node forwarding complexity, while preserving all 12 directed links via manual 4-corner RX rotation.

## Consequences

- Every packet in an Acquisition is collision-free and tagged with synchronized `channel`, `sender_turn`, and `seq_num` metadata from `RX_SINK`.
- No ESP32-C5 board ever needs re-flashing or role-switching in the field; rotating `RX_SINK` across the four corners follows a deterministic head-swap table.
- A dropped `CMD_SWITCH` packet self-heals within `500 ms` via the Home Channel (`Ch 36`) watchdog, preventing any Satellite Node from getting stranded on a secondary channel.
