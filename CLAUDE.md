# CLAUDE.md

Kinematic-ICP (ICRA 2025): LiDAR odometry for wheeled robots on flat ground. Point-to-point ICP starts from the wheel odometry, and the correction is limited to a unicycle motion (forward distance and heading).

## Build and run

- ROS 2 (Humble or Jazzy): clone into a workspace, `rosdep install`, `colcon build`. CMake downloads KISS-ICP v1.2.0.
- `ros2 launch kinematic_icp offline_node.launch.py lidar_topic:=/lidar_points bag_filename:=<bag>` writes the poses as `<bag>_kinematic_icp_poses_tum.txt`. Add `use_2d_lidar:=true` for a `LaserScan` topic.
- `online_node.launch.py` is the same with live topics.
- The bag needs `/tf` (odom to base) and `/tf_static` (base to LiDAR).

## Architecture

- `cpp/kinematic_icp/registration`: ICP loop, unicycle motion model, regularisation. `fixed_regularization` is added to the normal equations as it is, so it equals 1/beta of Eq. 10 in the paper. Adaptive: Eq. 11.
- `cpp/kinematic_icp/correspondence_threshold`: maximum point distance, from the map resolution and the past corrections.
- `cpp/kinematic_icp/pipeline`: deskew, voxelise, register, update the map. Uses the KISS-ICP voxel map.
- `ros/src/.../server/LidarOdometryServer.cpp`: wheel motion from tf, calls the pipeline, publishes. Scans with almost no wheel motion (1e-3) are skipped.
- `ros/src/.../utils/TimeStampHandler.cpp`: scan start and end, point times scaled to 0..1.
- `ros/src/.../nodes`: offline node (reads the bag directly) and online node.
- There are no tests and no evaluation scripts upstream.

## Docker (replication files)

- `Dockerfile`: ROS 2 Jazzy, builds the package unchanged. `--build-arg APPLY_FIXES=1` applies `docker/suggested_fixes.patch`.
- `docker/run_demo.sh`: downloads the sample bag, runs the offline node (3D twice, 2D once), the comparison methods and the evaluation. Prints `[demo] RESULT: PASS` or `FAIL`.
- `docker/tools/compare_odometry.cpp`: the authors' library with different regularisation, KISS-ICP, and KISS-ICP with wheel odometry in 3D and 2D (the 2D version is our own).
- `docker/export_bag.py`, `docker/make_reference.py`, `docker/evaluate.py`: scans to a plain file, stand-in reference (not ground truth), RPE and ATE as in the paper.
