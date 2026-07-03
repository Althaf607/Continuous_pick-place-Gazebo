#!/bin/bash
set -e
cd ~/cont_pick_place
chmod +x src/ur5_pick_and_place/scripts/pick_and_place_node.py
source /opt/ros/humble/setup.bash
colcon build --packages-select ur5_pick_and_place --symlink-install
echo ""
echo "✅ Build complete!"
echo ""
echo "To launch:"
echo "  source /opt/ros/humble/setup.bash"
echo "  source ~/cont_pick_place/install/setup.bash"
echo "  ros2 launch ur5_pick_and_place pick_and_place.launch.py"
