# CSI2PCD

Reconstructing 3D indoor room point clouds from 5 GHz Wi-Fi Channel State Information (CSI) captured by a four-node ESP32-C5 rig paired with Hesai JT128 LiDAR ground truth.

## Language

### Sensing Rig & Nodes

**Rig**:
The four tripod-mounted ESP32-C5 transceivers deployed at fixed positions and heights within a room for a set of acquisitions.
_Avoid_: sensor network, cluster, array

**Sink Node**:
The single ESP32-C5 transceiver connected via USB to the acquisition PC that coordinates polling and logs incoming CSI packets.
_Avoid_: master, gateway, base station, server

**Satellite Node**:
One of the three battery-powered ESP32-C5 transceivers placed on tripods that respond to polling from the Sink Node.
_Avoid_: slave, client, remote node, beacon

### Spatial Layout & Geometry

**Corner Layout**:
The primary Rig geometry where the four tripods are positioned near the four corners of a room with a fixed wall standoff.
_Avoid_: box layout, square setup

**Diamond Layout**:
The optional secondary Rig geometry where the four tripods are positioned near the midpoints of the four room walls.
_Avoid_: midpoint layout, rotated layout, cross setup

**Staggered Height Profile**:
The assignment of four distinct vertical heights across the four tripods so the Rig forms a non-coplanar 3D tetrahedron.
_Avoid_: variable elevation, stepped tripods

**Sensor-Centric Frame**:
The canonical right-handed 3D coordinate system with its origin at the active Sink Node antenna phase center, `+Z` aligned with gravity (up), and `+X` directed toward the next clockwise node.
_Avoid_: local frame, rig coordinates, camera frame

### Acquisition Workflow

**Configuration**:
A fixed physical state of a room combining one furniture arrangement and one Rig layout (`Corner Layout` or `Diamond Layout`).
_Avoid_: scene, setup, environment state

**Acquisition**:
A single 60-second CSI recording run (`3 Sender Turns × 20s`) initiated remotely while the room is unoccupied for a specific Configuration and active Sink Node corner position.
_Avoid_: capture, trial, run, recording

**Sender Turn**:
The dedicated 20-second contiguous transmission slot assigned exclusively to one Satellite Node (`SAT_1`, `SAT_2`, or `SAT_3`) during a 60-second Acquisition.
_Avoid_: time slice, epoch, round

**Channel Block**:
The 5-second contiguous dwell interval on one 5 GHz non-DFS channel inside a Sender Turn (`4 Channel Blocks × 5s = 20s` per Sender Turn).
_Avoid_: frequency hop, sub-slot

**Home Channel**:
The default 5 GHz rendezvous channel (Channel 36, 5180 MHz) where all Satellite Nodes listen while idle and return after completing a Sender Turn or upon a 500 ms watchdog timeout.
_Avoid_: base channel, control channel, default frequency

### LiDAR Ground Truth & Registration

**Registration Marker**:
A tennis ball mounted at the antenna phase-center position on top of each tripod during LiDAR scanning to localize the four node coordinates in 3D.
_Avoid_: calibration target, fiducial, sphere target

**SLAM Map**:
The complete 3D point cloud of an entire room reconstructed by walking the Hesai JT128 LiDAR before RF acquisition.
_Avoid_: full scan, room mesh, global map
