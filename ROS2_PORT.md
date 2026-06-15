# ROS 2 Port Notes

This branch ports the CROW navigation packages from ROS 1 / catkin to ROS 2 / ament.

## Scope

- `inference`: `rospy` node converted to `rclpy`, model assets installed into package share, custom `FloatArray` message generated with `rosidl`.
- `wp_gen`: `rospy` node converted to `rclpy`, custom `CropLine` message generated with `rosidl`, launch/config converted to ROS 2.
- `controllers/nmpc`: `rospy` node converted to `rclpy`, Python package installed with `ament_cmake_python`.
- `controllers/ilqr`: `roscpp` node converted to `rclcpp`, `tf` usage replaced with `tf2`, custom `ControllerTime` message generated with `rosidl`.

## Build

```bash
cd ~/crow_ws
rosdep install --from-paths src --ignore-src -r -y
pip3 install -r src/CROW/requirements.txt
colcon build --symlink-install
source install/setup.bash
```

CasADi must be installed before building `controllers/ilqr`. If it is not under `/usr/local`, set `CASADI_PREFIX` so CMake can find `include/casadi/casadi.hpp` and `lib/libcasadi`.

## Launch

```bash
ros2 run inference RTInference.py
ros2 launch wp_gen wp_gen_test.launch.py
ros2 launch ilqr nav.launch.py
ros2 launch nmpc nav_crop.launch.py
```

The TerraSentia, world, and data recording packages are external dependencies and must also have ROS 2 launch files/nodes available.

## Validation Done During Port

- Python syntax compilation with `py -3 -m py_compile`.
- ROS 2 parameter YAML parsing with PyYAML.
- `package.xml` XML parsing.
- `git diff --check`.

The port was prepared on Windows, so `colcon build` and runtime tests were intentionally not executed here.
