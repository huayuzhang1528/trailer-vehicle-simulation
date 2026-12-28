# Trailer Vehicle Simulation

A four-wheel vehicle towing three trailers, simulated in ROS 2 and Gazebo. It has
independently steered front wheels, driven rear wheels, a 360-degree LiDAR and seven
cameras. It can be driven from the keyboard or drive itself to a goal point.

![Vehicle, trailer frames and LiDAR points in RViz](media/rviz_lidar.png)

## Demo videos

- [Startup in Gazebo and RViz](https://youtu.be/qQIZLZX9xNw)
- [Keyboard driving, one lap of the Silverstone track](https://youtu.be/igWutrGfC9U)
- [Autonomous drive to (20, 20)](https://youtu.be/5sYVj-f_y-U)

## How it works

| Part | What it does |
|---|---|
| Vehicle model | URDF with a chassis, two steering joints, four wheels and three trailers connected in a chain |
| Joint control | `ros2_control`: position commands for the two steering joints, velocity commands for the two rear wheels. No ready-made differential-drive or Ackermann controller is used |
| LiDAR | `/scan`, 360 samples, 0.12 to 8 m, 5 Hz |
| Cameras | One on each side of every trailer and one at the rear, 320 x 240 at 5 Hz, `/vehicle/NAME/image_raw` and `camera_info` |
| Goal controller | Reads `/odom`. Wheel speed is proportional to the distance error and steering angle to the heading error, both with limits |

## Result

The vehicle starts at the origin facing the x axis, turns towards (20, 20) and slows
down as it gets closer. It entered the 0.25 m goal region after 39.6 s of simulation
time, at (19.83, 19.82).

![Trajectory and position over time](media/pose_approach.png)

## Requirements

Ubuntu 22.04, ROS 2 Humble and Gazebo Classic 11, with `gazebo_ros2_control`,
`ros2_control` and `ros2_controllers`. The launch file also supports ROS 2 Jazzy with
Gazebo Harmonic.

## Build

```bash
mkdir -p ~/trailer_ws/src && cd ~/trailer_ws/src
git clone https://github.com/huayuzhang1528/trailer-vehicle-simulation.git
cd ~/trailer_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Run these in every terminal first:

```bash
source ~/trailer_ws/install/setup.bash
export ROS_DOMAIN_ID=67
```

**Keyboard driving.** Keys: `w` `s` speed, `a` `d` steering, `q` stop, `Esc` quit.

```bash
ros2 launch trailer_vehicle_sim sensors.launch.py static_test:=false world:=silverstone
ros2 run trailer_vehicle_sim teleop.py
```

**Autonomous drive.** Use one terminal per command. The second node saves the path to
`pose_log.csv`.

```bash
ros2 launch trailer_vehicle_sim sensors.launch.py static_test:=false world:=empty
ros2 run trailer_vehicle_sim p_controller_subscriber.py
ros2 run trailer_vehicle_sim p_controller_publisher.py
ros2 run trailer_vehicle_sim plot_pose.py --input pose_log.csv --output pose_plot.png
```

**Sensor check.** Checks every camera stream, the LiDAR scan and the TF frames.

```bash
ros2 launch trailer_vehicle_sim sensors.launch.py static_test:=true world:=sensor_check
ros2 run trailer_vehicle_sim verify_sensors.py --output sensor_results
```

Worlds: `silverstone`, `small_track`, `empty` and `sensor_check`.

## License

BSD, as declared in `package.xml`. The Silverstone track mesh comes from
[f1tenth-dev/simulator](https://github.com/f1tenth-dev/simulator) under Apache 2.0. See
`models/silverstone_track/`.
