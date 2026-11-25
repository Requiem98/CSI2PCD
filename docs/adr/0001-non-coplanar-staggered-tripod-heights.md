# Non-Coplanar Staggered Tripod Heights

Status: accepted

## Context & Decision

Setting all four ESP32-C5 tripods to a uniform height places every antenna in a single horizontal plane ($z = H$), creating vertical mirror symmetry around $z = H$ and collapsing vertical aperture (the primary source of depth and elevation failure noted in prior Wi-Fi CSI point-cloud reconstruction work such as Määttä et al., 2024). We fix the four tripods to a standardized **Staggered Height Profile** ($H_0 < H_1 < H_2 < H_3$, e.g., `0.80 m`, `1.10 m`, `1.40 m`, `1.70 m`) assigned in clockwise order (`Node 0` through `Node 3`).

## Considered Options

- **Uniform coplanar height** (e.g., all four tripods at `1.20 m`): rejected because coplanar links cannot disambiguate reflections above vs. below the antenna plane ($H + \Delta z$ vs. $H - \Delta z$) and require external markers to tell `Node 0..3` apart in LiDAR scans.
- **Two-tier heights** (two tripods low, two high): viable, but four distinct stepped heights provide better elevation diversity across all 6 links and give every tripod a unique `z` signature.

## Consequences

- Every RF link has a non-zero $\Delta z$ baseline, turning the Rig into a 3D tetrahedron that breaks floor/ceiling reflection ambiguity.
- Each node (`Node 0..3`) is automatically and unambiguously identified from its Registration Marker height in the Hesai JT128 **SLAM Map** (`slam_full_with_balls.pcd`) without manual labeling.
- Tripods must be marked at the four canonical heights and placed in clockwise order at each room Configuration.
