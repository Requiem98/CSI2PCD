# SLAM-Only LiDAR Ground Truth with Tennis-Ball Registration

Status: accepted

## Context & Decision

A Hesai JT128 **SLAM Map** captures complete, occlusion-free room surfaces (behind furniture and corners) in a single scan, whereas small PCB/whip antennas cannot be resolved reliably at 4–8 m and leaving the metallic Hesai JT128 inside the room during CSI capture introduces a large unmodeled 5 GHz reflector. Therefore, for each Configuration, we place the four tripods at their stationary locations topped with tennis-ball **Registration Markers**, capture a single room-level **SLAM Map** (`slam_full_with_balls.pcd`), localize all four markers via sphere-fitting to center and align the **SLAM Map** into the active **Sensor-Centric Frame**, and then **remove both the Hesai JT128 and the tennis balls** before running any CSI Acquisitions—never moving the tripod bases between corner RX swaps.

## Considered Options

- **SLAM Map + separate stationary Direct Scan per Configuration**: dropped to streamline field acquisition; a single SLAM Map recorded with the four Registration Markers already in place captures both the full room shell and all four marker spheres in one pass.
- **SLAM Map only with manual laser-tape measurements**: rejected because tape measurements introduce human transcription/axis errors and cannot cleanly register the Sensor-Centric Frame to arbitrary room walls.
- **Concurrent LiDAR + CSI capture**: rejected because the Hesai JT128 housing, mount, and battery act as strong metallic 5 GHz scatterers absent at inference time.
- **Moving entire tripods when rotating RX corner**: rejected because shifting tripod feet invalidates the SLAM Map node coordinates and would force 4 separate LiDAR scans per Configuration.

## Consequences

- Each Configuration requires only **one** Hesai JT128 scan (`slam_full_with_balls.pcd`), reducing field setup overhead while keeping room surfaces and node positions in one unified coordinate space.
- Tennis balls ($\varnothing \approx 6.7\text{ cm}$) yield dense, unmistakable spherical point clusters for automated sphere-fit centroid extraction, and both balls and tripod points are removed from the final ground-truth **SLAM Map** point clouds.
- Rotating `RX_SINK` across corners swaps only the top head unit / USB cable on stationary tripods, preserving identical 3D antenna coordinates across all four Acquisitions.
