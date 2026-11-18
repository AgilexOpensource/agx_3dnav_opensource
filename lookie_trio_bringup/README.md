# LookieTrio Bringup

ROS 2 Humble launch files and navigation resources for LookieTrio.
This package replaces `lookie_neo_bringup` and uses `lookie_trio_base`.

## Build

From the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to lookie_trio_bringup
source install/setup.bash
```

## Launch

Base and static transforms:

```bash
ros2 launch lookie_trio_bringup lookie_trio_bringup.launch.py
```

The base uses the defaults from `lookie_trio_base.launch.py`: CAN interface
`can0`, non-mini differential drive, `/cmd_vel`, `/odom`, and `base_link`.
The compatibility parameter names inside `lookie_trio_base` are unchanged.

Lidar and LIO for mapping or localization:

```bash
ros2 launch lookie_trio_bringup open_lidar.launch.py mode:=mapping
ros2 launch lookie_trio_bringup open_lidar.launch.py mode:=nav
```

SLAM Toolbox:

```bash
ros2 launch lookie_trio_bringup slam_toolbox.launch.py
```

Navigation:

```bash
ros2 launch lookie_trio_bringup robot1_trio_nav2.launch.py
```

Navigation requires odometry, `/scan`, and a relocalizer providing the map
transform and `/localization/valid`. The localization gate starts or pauses
Nav2 based on that validity signal.

The existing maps, differential-drive navigation limits, robot footprint,
and lidar extrinsics are retained. Verify the footprint and static transforms
in `config/nav2_params.yaml`, `config/nav2_mppi.yaml`, and
`launch/robot_tf.launch.py` against the physical robot before driving.
