# FishBot RF2O Odom Calibration

This package calibrates FishBot wheel odometry by comparing `/odom` with RF2O
laser odometry on `/odom_rf2o`.

The node publishes `/cmd_vel`, so run it with the robot on flat open ground.
By default it starts automatically after `/odom`, `/odom_rf2o`, and
`/fishbot_base_driver` parameters are available.

## Prerequisites

Start the base driver and RF2O first:

```bash
ros2 launch fishbot_driver base_laser.launch.py
ros2 run rf2o_laser_odometry rf2o_laser_odometry_node \
  --ros-args \
  -p laser_scan_topic:=/scan \
  -p odom_topic:=/odom_rf2o \
  -p base_frame_id:=base_link \
  -p odom_frame_id:=odom_rf2o \
  -p publish_tf:=false \
  -p freq:=10.0
```

Then confirm both odometry topics are publishing:

```bash
ros2 topic hz /odom
ros2 topic hz /odom_rf2o
```

## Run

Start the calibration node:

```bash
ros2 launch fishbot_odom_calibration rf2o_odom_calibrator.launch.py
```

To start in idle mode and trigger calibration manually:

```bash
ros2 launch fishbot_odom_calibration rf2o_odom_calibrator.launch.py start_on_launch:=false
ros2 service call /rf2o_odom_calibrator/start std_srvs/srv/Trigger
```

Stop at any time:

```bash
ros2 service call /rf2o_odom_calibrator/stop std_srvs/srv/Trigger
```

## Parameters

Default motion sequence:

- left turn 2 circles
- right turn 2 circles
- forward 0.5 m
- backward 0.5 m
- repeat once, for 2 trials total

Important parameters in `config/rf2o_odom_calibrator.yaml`:

- `trial_count`: number of repeated trials. Default is 2.
- `turns_per_trial`: left and right turns per trial. Default is 2.
- `straight_distance`: RF2O target for forward motion. Default is 0.5 m.
- `backward_distance`: RF2O target for backward motion. Default is 0.5 m.
- `angular_speed`, `linear_speed`: commanded calibration speeds.
- `max_topic_age`: stop the robot when an odometry topic is older than this.
- `topic_recovery_timeout`: wait this long for a stale topic to recover before
  aborting. When it recovers, the current motion segment restarts from zero.
- `base_driver_node`: base driver node used to read/write robot config.
- `write_robot_config`: write final calibration values back through
  `/fishbot_base_driver/set_parameters`. Default is true.
- `motor_mode`: usually read from `base_driver_node`; fallback value is
  `diff_2wd`.
- `use_imu`: also compare RF2O yaw with `/imu` yaw.
- `report_path`: JSON report path. Default is
  `/tmp/fishbot_odom_calibration_report.json`.

## Output

The report includes:

- `yaw_scale_left`, `yaw_scale_right`, `yaw_scale_avg`
- `forward_distance_scale`, `backward_distance_scale`, `distance_scale`
- left/right yaw scale difference
- per-segment wheel/RF2O differences printed during calibration
- reliability result and warnings
- suggested firmware values, write preview, and write result

FishBot firmware already applies odometry scale factors in
`fishbot_v2_idf/components/driver_motor/motor.c`:

- `diff_2wd`: `calib_2dx`, `calib_2dyaw`
- `diff_4wd`: `calib_4dx`, `calib_4dyaw`
- `mecanum`: `calib_mx`, `calib_myaw`

For `diff_2wd`, the node writes these parameters automatically through the base
driver parameter API when `write_robot_config` is true:

```json
"suggested_driver_values": {
  "calib_2dx": 1.064,
  "calib_2dyaw": 0.982
}
```

Each calibration run measures the residual distance and yaw error of the
currently calibrated wheel odometry. The suggested values therefore multiply
the current `calib_*` values by the newly measured scales. The robot must be
restarted after writing calibration values before another calibration run, so
that wheel odometry is using the same values reported by the driver.

The base driver forwards parameter updates to the robot firmware config protocol.

The report also includes `wheel_dis_2wd_equivalent` or
`wheel_dis_4wd_equivalent` for reference. The safer default is to update
`calib_*` first, because the current firmware is already structured around
those odometry scale factors.
