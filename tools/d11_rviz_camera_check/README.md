# RC2-D11: combined RViz configuration and camera check, in simulation

Owner: Tushar (RC2 engineering plan, "Simulation and digital twin", RViz row). Issue #143. Simulation only.

## `rc2_combined.rviz`
One configuration with:
- the robot model and TF;
- an axes marker on `lift_carriage_link`, so the lift is visible;
- the four camera images: base RGB `/base_camera/rgbd/image`, head RGB `/head_camera/rgbd/image`, and `/left_wrist_camera/image` and `/right_wrist_camera/image`;
- the MoveIt planning scene.

```bash
ros2 launch openamrobot_build1_scene build1.launch.py profile:=fast            # any profile, nav2 on or off
rviz2 -d tools/d11_rviz_camera_check/rc2_combined.rviz --ros-args -p use_sim_time:=true
```

The launch argument `rviz:=true` of the scene still opens `rviz/build1.rviz` (owner: the Build 1 scene). That file and the scene's launch are unchanged here.

To choose the configuration, start the scene with `rviz:=false` and RViz with the wrapper in this folder. `rviz_config` defaults to `build1` (Build 1's own file, the same parameters as `rviz:=true`); the combined configuration is opt-in:

```bash
ros2 launch openamrobot_build1_scene build1.launch.py profile:=fast rviz:=false nav2:=false
ros2 launch tools/d11_rviz_camera_check/launch/d11_rviz.launch.py                      # build1.rviz, as today
ros2 launch tools/d11_rviz_camera_check/launch/d11_rviz.launch.py rviz_config:=combined # rc2_combined.rviz, off by default
```

Make it the default only after the owner of `build1.launch.py` and `build1.rviz` decides to; this folder does not change them.

How it differs from `build1.rviz`, for the defects in #143:
- **Fixed frame `odom`.** With `nav2:=false` the TF tree has one root, `odom`, and `map` does not exist (defect 3). The navigation displays stay in `build1.rviz`.
- **No ground truth display.** Its frame `world` is not in TF (defect 1). Nothing is added to TF.
- **The planning scene needs `moveit:=true`.** With MoveIt off it is the only display without a publisher.
- **No MotionPlanning display.** #143 suggests trying without the MoveIt displays for the crash at exit (defect 2). The planning scene display stays, because D11 asks for it.

## `camera_check.py`
Checks that `camera_info` (intrinsics) and TF (extrinsics) agree with what Gazebo renders. For each camera:
1. Take five pixels: the centre, and four points 30 % of the width and height away from it.
2. Put each pixel at a depth along its ray: 0.8 m for the base and head cameras, 0.25 m for the wrist cameras.
3. Carry the point into the Gazebo world with TF and Gazebo's ground-truth pose of `base_footprint`.
4. Spawn a small unlit sphere there.
5. Compare the centroid of the changed pixels with the pixel chosen in step 1.

Output: `camera_check.json` (K, frame, transforms, every point), one image per point, and one overlay per camera. In the overlay, yellow crosses are the chosen pixels and green circles are the rendered centroids.

```bash
python3 tools/d11_rviz_camera_check/camera_check.py --out /tmp/d11_camera     # in the scene's ROS domain and Gazebo partition
```

What a pass means: the optical frames in the description, the Gazebo sensor poses and the `camera_info` that Gazebo publishes are consistent with each other. It is **not** a calibration of a real camera. The camera parameters in `build1_robot.urdf.xacro` are marked UNVERIFIED there.
