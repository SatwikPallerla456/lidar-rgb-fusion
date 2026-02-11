# ROS 2 Cone Fusion Workspace

This repository contains the ROS 2 workspace **src/** for the cone colour fusion pipeline.

➡️ Please read the main usage documentation here:
- `src/fusion_pkg/README.md`

## Quick run
```bash
# from the workspace root
colcon build --symlink-install
source install/setup.bash
ros2 launch fusion_pkg fusion_with_rviz.launch.py
```
