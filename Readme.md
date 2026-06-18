================================================================================
          SEEK AND GO MOBILE ROBOT SEARCH & NAV WORKSPACE GUIDE
================================================================================

--------------------------------------------------------------------------------
1. GENERAL PURPOSE OF THE PROJECT
--------------------------------------------------------------------------------
The project implements an autonomous "Search and Retrieve" (Seek and Go) behavior 
for a mobile robot in a Gazebo simulation. The robot must:
- Map and localize itself in the environment using SLAM.
- Rotate to search for a specific object requested by the user (e.g., 'vase').
- Perform computer vision detection using YOLOv8 on the camera stream to recognize the target.
- Extrapolate the target's relative depth using RGB-D sensor data.
- Drive towards the target dynamically and stop once it reaches the object.

--------------------------------------------------------------------------------
2. PROJECT PACKAGES & THEIR PURPOSE
--------------------------------------------------------------------------------
- `seek_and_go_world`: Contains the environment models and the simulator launch configuration.
- `nav2_mobile_robot`: Contains the robot's URDF/Xacro description, configuration files, 
  and launch files for localization, mapping (SLAM), and AMCL.
- `seek_and_go`: Holds the core ROS 2 Python nodes:
  - `yolov8.py`: Feeds the camera stream to a YOLOv8 network and publishes list of detections.
  - `seek_and_go.py`: Coordinates the visual servoing logic, rotating to find the target 
     and generating cmd_vel commands to reach the target using camera info & depth data.
- `yolo_msgs`: Defines custom message interfaces (`DetectedObject` & `DetectedObjectList`) 
  used to pass detection metadata between the perception node and the controller node.
- `realsense-ros`: A cloned local helper package providing the Intel RealSense URDF 
  description files (`realsense2_description`) for the depth camera model.

--------------------------------------------------------------------------------
3. RUNNING PROCESSES & THEIR PURPOSE
--------------------------------------------------------------------------------

1. `$ colcon build`
   - Purpose: Compiles CMake files, builds custom ROS 2 messages, installs Python scripts 
     and resource files into the workspace install directory.

2. `$ source install/setup.bash`
   - Purpose: Sources the workspace overlay. Adds the built packages to environment 
     paths so the ROS 2 command line tools (`ros2 run`, `ros2 launch`) can find them.

3. `$ sudo apt install ros-jazzy-slam-toolbox ros-jazzy-realsense2-description`
   - Purpose: Installs pre-compiled system packages. Sells ROS 2 SLAM Toolbox for 
     mapping, and the realsense description package for the camera URDF.

4. `$ ros2 launch seek_and_go_world seek_and_go_world.launch.py`
   - Purpose: Runs the Gazebo simulator, loads the world file, spawns the robot description, 
     publishes robot TF transforms, and launches `ros_gz_bridge` to connect ROS 2 topics 
     (Scan, Image, Depth, Odom, Cmd_vel) to Gazebo topics.

5. `$ ros2 launch nav2_mobile_robot slam.launch.py`
   - Purpose: Starts the `slam_toolbox` node to perform asynchronous mapping. Builds a 
     2D grid map from the Lidar scan and odom data and publishes `/map` and the `map -> odom` transform.

6. `$ ros2 run seek_and_go yolov8`
   - Purpose: Launches the object detector. Reads images from `/camera/image_raw`, 
     detects objects, draws bounding boxes, and publishes the list of detections.

7. `$ ros2 run seek_and_go seek_and_go`
   - Purpose: Starts the search-and-retrieve controller node. Listens to `/object_to_seek` 
     and coordinates robot search rotations and velocity commands to navigate to the target.

8. `$ ros2 topic pub /object_to_seek std_msgs/msg/String "{data: 'vase'}" --once`
   - Purpose: Sends a one-shot command string containing the name of the target object 
     to search for (e.g. `'vase'`).

9. `$ ros2 run rqt_image_view rqt_image_view`
   - Purpose: Launches a graphical utility showing the camera feedback, letting the 
     user visually monitor the YOLOv8 detections debug stream.

--------------------------------------------------------------------------------
4. STEP-BY-STEP RUNNING GUIDE
--------------------------------------------------------------------------------
To run the project, open separate terminals and run the commands in the order below.
Always run commands from the workspace root directory: `~/trinh/kiemtra/kiemtraws/objfind/`

Terminal 1: Build & Launch Gazebo Simulator
-------------------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
colcon build
source install/setup.bash
ros2 launch seek_and_go_world seek_and_go_world.launch.py
```

Terminal 2: Launch SLAM (Mapping & Localization)
------------------------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
source install/setup.bash
ros2 launch nav2_mobile_robot slam.launch.py
```

Terminal 3: Start YOLO Perception
---------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
source install/setup.bash
ros2 run seek_and_go yolov8
```

Terminal 4: Start Controller Node
---------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
source install/setup.bash
ros2 run seek_and_go seek_and_go
```

Terminal 5: Request the target object to seek
----------------------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
source install/setup.bash
ros2 topic pub /object_to_seek std_msgs/msg/String "{data: 'vase'}" --once
```

Terminal 6: View YOLO Debug Camera Stream
-----------------------------------------
```bash
cd ~/trinh/kiemtra/kiemtraws/objfind/
source install/setup.bash
ros2 run rqt_image_view rqt_image_view
```
================================================================================
