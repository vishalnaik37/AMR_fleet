# START - command cheat-sheet (details and explanations: [README.md](README.md))

Every new terminal: `source ~/ros2_agv/install/setup.bash`. First time only: install the packages and build (ROS 2 Jazzy), see README section 2.
Start the robot's drivers first (cameras, lidar, wheel odometry, motors), see README section 3.

| What | Command |
|---|---|
| navigation (robot model + stack + RViz) | `ros2 launch agv_tag_nav agv01_navigation.launch.py tag_map:=<tag_map.yaml>` |
| without RViz / warehouse example map | `... agv01_navigation.launch.py rviz:=false` / no `tag_map:=` (`layout:=ortho` or `grid`) |
| goal from RViz | toolbar **2D Goal Pose** or **Publish Point**, click a tag |
| goal from the terminal | `ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 253}"`  (`-1` cancels) |
| status | `ros2 topic echo /agv/status` |
| drive by hand | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav` |
| map the site with SLAM | `ros2 launch agv_tag_nav agv01_mapping.launch.py`, then `src/agv_tag_nav/scripts/save_map.sh <name>` |
| build a tag map + printable tags | `python3 src/agv_tag_nav/scripts/make_tag_ortho.py --map <map.yaml> --name <name> --tags-out <folder>` |
| stop everything | `src/agv_tag_nav/scripts/stop_all.sh` |

## Tips
* The robot must see one tag to localise: start it on a tag. Wait for `localised from tag N` before sending goals.
* Only one goal is active: a new click replaces the old one.
* Print tags with the black square 0.20 m wide; lay them with the `id` label at the bottom (tag top edge = map +y).
* New files need `colcon build --symlink-install` again; edits to existing files do not.
