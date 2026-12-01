# agv_tag_nav - AprilTag navigation stack (ROS 2 Jazzy)

The navigation stack of the repository. **How it works, how to install and how to run: see the main [README](../../README.md).**

| Folder / file | What |
|---|---|
| `agv_tag_nav/tag_map_node.py`, `tag_detector.py`, `tag_localizer.py`, `tag_navigator.py`, `safety_stop.py` | the five nodes (map TFs, camera tag detection, localisation, route + driving, lidar safety stop) |
| `agv_tag_nav/graph.py`, `geom.py` | tag graph + Dijkstra, pose / TF maths |
| `launch/agv01_navigation.launch.py` | robot model (robot_state_publisher) + stack + RViz (`tag_map:=<yaml>`, or `layout:=ortho` / `grid` for the warehouse examples) |
| `launch/agv01_mapping.launch.py`, `slam_mapping.launch.py` | SLAM Toolbox mapping (with / without robot_state_publisher) |
| `launch/agv_tag_nav.launch.py` | the stack only (+ RViz); arguments `tag_map`, `footprint_length`, `footprint_width`, `rviz`, `use_sim_time` |
| `config/tag_map_warehouse_ortho.yaml` | example / default tag map: 282 tags, 444 lanes, all axis-aligned |
| `config/tag_map_warehouse_grid.yaml` | older warehouse map with diagonal lanes (backup) |
| `config/slam_agv01.yaml` | SLAM Toolbox parameters for `agv_01` |
| `maps/` | warehouse occupancy map (example, `warehouse.pgm/.yaml`) and previews of the tag grids |
| `rviz/` | RViz views (`agv_tag_nav.rviz`, `slam_mapping.rviz`) |
| `scripts/make_tag_ortho.py` | occupancy map -> orthogonal tag grid (tag map yaml, preview, printable tags with `--tags-out`) |
| `scripts/make_tag_grid.py` | the older generator (square lattice + diagonals) |
| `scripts/save_map.sh`, `stop_all.sh` | save the SLAM map; stop all leftover processes |

Inputs from the robot: `/camera_down/*`, `/camera/*` (image_raw + camera_info), `/scan`, TF `odom -> base_footprint`; output `/cmd_vel`.
Topics: goal `/agv/goal_node` (Int32 tag id, -1 cancels) or RViz `/goal_pose` / `/clicked_point`; status `/agv/status`; commands `/cmd_vel_nav` -> `safety_stop` -> `/cmd_vel`;
tag detections `/agv/tag_detections`; annotated camera images `/agv/front/tags_debug`, `/agv/down/tags_debug`; route `/agv/route_viz`; obstacle `/agv/obstacle`.
