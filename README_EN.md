<!--
File: README_EN.md
Purpose: Describe NexusCalib usage, data contracts, accuracy semantics, limitations, and privacy boundaries in English.
-->

# NexusCalib

NexusCalib is a C++17 multi-sensor extrinsic calibration toolkit. It supports LiDAR-to-camera, LiDAR-to-body, and camera-to-body workflows. The repository provides two complete anonymized reference configurations and a local sample-data contract, but it does not track or upload camera images, LiDAR point clouds, or other sensor captures.

[中文说明](README.md)

## Quick start

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake libeigen3-dev libyaml-cpp-dev libapriltag-dev
./run.sh check
```

When local sensor data is absent, `check` builds the project and runs unit tests while skipping sample regressions. When matching local data is available, it also validates both anonymized configurations and their RMSE baselines.

Direct CLI usage:

```bash
./run.sh build
./build/nexus_calib --config examples/config/vehicle_alpha.yaml
./build/nexus_calib examples/config/vehicle_beta.yaml
./build/nexus_calib --help
./build/nexus_calib --version
```

Runtime variables are `NEXUS_CONFIG`, `NEXUS_LOG_LEVEL`, `NEXUS_LOG_COLOR`, and `NEXUS_LOG_TIMESTAMP`.

## Configurations and samples

- `config/reference/` contains complete anonymized numerical configurations.
- `examples/config/` uses the same camera intrinsics as the corresponding reference configurations.
- The `README.md` files below `config/reference/` and `examples/config/` document the main, vehicle, camera, LiDAR, and board YAML contracts.
- `examples/data/` is a local-only data root. Its image and point-cloud contents are ignored by Git.
- `VEHICLE_ALPHA`, `VEHICLE_BETA`, `LAYOUT_A`, `LAYOUT_B`, and `SESSION_001` are anonymous identifiers.

The current build requires `use_image_num: 1`. BMP and PCD files are sorted by filename before selection. See [`examples/data/README.md`](examples/data/README.md) for the local directory layout.

## Coordinate system and units

The vehicle frame is right-handed: `+X` forward, `+Y` left, and `+Z` up, with the origin at the front axle center. Board geometry and LiDAR ROI values in YAML are millimetres. PCD coordinates, translations, and 3D RMSE values are metres. Reprojection errors are pixels.

## Output and accuracy

Results are written below `output/<vehicle>/SESSION_001/`. Extrinsic text files include the 4×4 transform, matched-pair count, 3D RMSE, and reprojection RMSE. The saved baselines apply only to matching local data and are regression guards, not end-to-end vehicle accuracy guarantees.

## Limitations

- Multi-image aggregation is not implemented in the current release.
- Sample sensor data is not distributed; sample runs and RMSE regressions require matching local data.
- LiDAR ROIs and board visibility must be reconfigured for a different platform.

## Privacy

The repository does not track or upload camera images, LiDAR point clouds, or other sensor captures. It also excludes device serial numbers, vendors, operators, capture times, internal project identifiers, and mappings back to private names. Verify the ignore rules and run the public-content scan before publishing changes.

## License

NexusCalib is licensed under the [Apache License 2.0](LICENSE). See [CONTRIBUTING.md](CONTRIBUTING.md) and [SECURITY.md](SECURITY.md) before contributing.
