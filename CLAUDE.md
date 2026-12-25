# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working in this repository.

## What this is

Go-RIO (Yang, Jang, Kim, ICRA 2025): 4D-radar-inertial odometry for ROS 1 Noetic. Ground-aware noise filtering
(Patchwork++ with uncertainty) and continuous velocity preintegration (Gaussian process over gyro and Doppler ego
velocity) feed a g2o pose graph. The code derives from 4DRadarSLAM. CPU only; the CUDA part of `fast_apdgicp` is optional.

## Layout

- `gorio/apps/preprocessing_nodelet_{ntu,msc}.cpp`: radar to body rotation, ego velocity (RANSAC on Doppler, lever arm),
  distance and radius filters, ground segmentation, DBSCAN labels. One nodelet per dataset (different message types).
- `gorio/apps/scan_matching_odometry_nodelet.cpp`: scan-to-keyframe registration (`FAST_APDGICP`), publishes `/odom`.
- `gorio/apps/radar_graph_slam_nodelet.cpp`: keyframes, GP preintegration edge (`enable_preintegration`), optimisation
  every 2 s of wall time. Takes at most one frame per 0.1 s of wall time, so it lags behind the bag and catches up later.
- `gorio/include/VelInt`: the GP preintegration (from UGPM). `gorio/include/patchworkpp`: ground segmentation; points
  more than 1 m below the ground plane are removed at the end of `estimate_ground`.
- `fast_apdgicp`: registration library. `docker/Dockerfile`: upstream image (Ceres 2.1.0, g2o 20241228_git, evo).

## Build and run

    catkin_make && source devel/setup.bash
    roslaunch gorio ntu_cp.launch enable_rviz:=false bag_path:=<folder>/      # expects <folder>/cp.bag
    roslaunch gorio msc_urban.launch bag_path:=<folder>/ bag:=URBAN_A0.bag
    rostopic pub -1 /command std_msgs/String "output_aftmapped"               # writes <result_prefix>.txt (TUM)
    rostopic pub -1 /command std_msgs/String "time"                           # timing statistics on stdout

There are no tests. Every parameter is a launch argument of `gorio/launch/*.launch`.

## Docker (replication)

`docker/Dockerfile.demo` is layered on the upstream image; usage is in its header. `docker/fetch_data.sh` downloads the
two public recordings, `docker/demo/run_demo.py` runs them headless in three variants and compares the ATE with the
paper (evo). `docker/patches/no_underground_removal.patch` is only used for the ablation build in `/catkin_ws_nofilter`.
Default demo: released configuration on the recordings found; `VARIANTS="FULL NO_GP NO_FILTER"`, `STRICT=1` and `BOND_TIMEOUT=1` are options.
