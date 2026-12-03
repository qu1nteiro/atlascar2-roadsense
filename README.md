# VA 2026/2027 · Group 03 · RoadSense (project 8)

Road and kerb perception with a 4-layer SICK LD-MRS LiDAR on the
ATLASCAR2: obstacle detection, free space and local planning.

| | |
|---|---|
| **Sensor** | SICK LD-MRS, 4 layers, binary MRS protocol, TCP port 12002, 25 Hz scan rate |
| **Position on the car** | height above ground 0.27 m, tilt [deg], photos (measured 2026-12-02) |
| **ROS 2 driver** | `sick_scan_xd` 3.9.0 (last release with LD-MRS support) + `libsick_ldmrs`, publishes `/cloud` (`sensor_msgs/PointCloud2`) at ~25 Hz |
| **Outputs** | `/cloud` from the driver; the group's own topics, `/g03/grelha_local` (nav_msgs/OccupancyGrid in `base_link`, 0.2 m cells, x from -5 to 35 m, y from -10 to 10 m; -1 unknown, 0 free, 100 occupied) |
| **Team** | TODO: names and numbers |

## Architecture

| Compose service | Node | Subscribes | Publishes |
|---|---|---|---|
| `replay_ldmrs` | `ldmrs_fake_sensor.py` | (reads a raw `.bin` capture) | streams LD-MRS telegrams on TCP 12002 |
| `driver_ldmrs` | `sick_generic_caller` | LD-MRS telegrams (TCP 12002) | `/cloud` (sensor_msgs/PointCloud2) |
| `percecao` | `scan_to_grid` | `/scan`, `/tf_static` (part 2: `/cloud`) | `/g03/grelha_local` (nav_msgs/OccupancyGrid) |
| `planeador` | `local_astar` | `/g03/grelha_local` | `/g03/caminho_local` (nav_msgs/Path), `/g03/estado` (std_msgs/String), `/g03/zona_proibida` |

Note: the driver talks to the LD-MRS over TCP with a startup handshake
(GetStatus, parameters, StartMeasure) before the sensor streams scans.
The replay service implements this handshake, so bags are produced from raw
captures through the real driver.

## How to run

Requirements: Docker (Ubuntu 24.04 with Docker Engine).

```bash
git clone https://github.com/qu1nteiro/atlascar2-roadsense && cd atlascar2-roadsense
docker compose build

docker compose --profile simulado up                 # no sensor: simulated LiDAR
BAG=<folder_in_data> docker compose --profile reproduzir up   # with a recorded bag
docker compose --profile ldmrs_replay up              # fake LD-MRS from a raw capture + driver + processing
RAW=g03_ldmrs_20261202_rua_da_pega.bin docker compose --profile ldmrs_replay up
LDMRS_HOST=192.168.0.6 docker compose --profile ldmrs up     # with the real sensor (Linux)
docker compose --profile ldmrs_replay --profile rviz up      # live point cloud in rviz2
```

Visualization: `--profile foxglove` and, in Foxglove, `ws://localhost:8765`.

Car-dependent parameters: sensor IP `192.168.0.6`, data port `12002`
(override with `LDMRS_HOST` / edit `sick_ldmrs.launch`).

## Data

Raw captures (raw LD-MRS TCP streams, not on GitHub, stay on the SSD):

| File | Date | Route | Duration | Size |
|---|---|---|---|---|
| `g03_ldmrs_raw.bin` | 2026-12-02 | stationary | 60 s | 11 MB |
| `g03_ldmrs_20261202_sair_dem.bin` | 2026-12-02 | leaving DEM | ~60 s | 11 MB |
| `g03_ldmrs_20261202_caminhoatecrasto.bin` | 2026-12-02 | DEM to Crasto | ~5 min | 60 MB |
| `g03_ldmrs_20261202_rua_da_pega.bin` | 2026-12-02 | Rua da Pega | ~5 min | 55 MB |

Bags (MCAP, produced by replaying the raw captures through `sick_scan_xd`):

| Bag | Duration | Messages on `/cloud` | Size |
|---|---|---|---|
| `g03_ldmrs_20261202_estacionario` | 60 s | 1499 | 36 MB |
| `g03_ldmrs_20261202_sair_dem` | ~60 s | ~1500 | ~36 MB |
| `g03_ldmrs_20261202_rua_da_pega` | 310 s | 7500 | 176 MB |
| `g03_ldmrs_20261202_caminhoatecrasto` | 337 s | 7491 | 191 MB |

## Results

- Driver output rate measured at 24.8 Hz (stationary replay), consistent
  with a sensor configured for 25 Hz scans.
- Full replay chain (raw capture -> handshake -> driver -> MCAP bag) is
  reproducible from this repository.
- Part 2 metrics (A* time, detection rates, % LIVRE/DESVIO/BLOQUEADO):
  to be measured.

## Limitations and future work

- The driving replays ran ~5-10% slower than real time (replay byte rate
  estimated at 185 kB/s; tune `RATE` for exact pacing if needed). Scan
  contents and internal timestamps are unaffected.
- The sensor streamed data immediately on connect during acquisition,
  which is unusual for this driver, it expects a sensor that answers its
  startup handshake. Validation against the real sensor is pending.
- `scan_to_grid` still consumes `/scan`; part 2 adapts it to the 4-layer
  `/cloud` (ground estimation, kerb and obstacle detection).
