# kitti_to_ros2_bag

A ROS 2 (Humble+) C++ package and bash script to convert the **KITTI Odometry dataset** (grayscale images, calibrations, and ground truth poses) into ROS 2 MCAP bag files.

## Features

- Reads grayscale stereo images (`image_0` and `image_1`) using OpenCV and `cv_bridge`.
- Extracts intrinsic camera parameters from `calib.txt` and publishes them repeatedly as `sensor_msgs/CameraInfo`.
- Extracts ground truth poses from the pose files and publishes them as `nav_msgs/Odometry` and `tf2_msgs/TFMessage`.
- Automatically skips ground truth pose logic for test sequences (`11`-`21`) where they are not provided by KITTI.
- Writes all data into a performant `mcap` ROS 2 bag.
- Provides a bash script (`convert_all.sh`) to automatically batch-convert sequences 00 to 21.

## Dependencies

- ROS 2 (Humble, Iron, Jazzy or later)
- `rclcpp`
- `rosbag2_cpp`
- `rosbag2_storage_mcap`
- `sensor_msgs`
- `nav_msgs`
- `tf2_msgs`
- `geometry_msgs`
- `cv_bridge`
- OpenCV

If you encounter an error like `Could not load/open plugin with storage id 'mcap'`, you need to install the MCAP storage plugin for your ROS 2 distribution:

```bash
sudo apt install ros-$ROS_DISTRO-rosbag2-storage-mcap
```

## Building

Make sure you have sourced your ROS 2 environment, then compile the workspace using `colcon`:

```bash
mkdir -p ws/src
# Clone or move this repository into ws/src/kitti_to_ros2_bag
cd ws
colcon build --symlink-install
```

## Running the Bash Script (Batch Convert)

The easiest way to convert all sequences (00 to 21) is by using the provided `convert_all.sh` script.

1. Edit the script to point to your dataset directories:
   ```bash
   KITTI_BASE_DIR="/path/to/dataset/sequences"
   KITTI_POSE_DIR="/path/to/dataset/poses"
   OUTPUT_BAGS_DIR="./kitti_bags"
   ```
2. Source your workspace and run the script:
   ```bash
   source ws/install/setup.bash
   ./convert_all.sh
   ```

## Running the Node Manually

If you only want to convert a single sequence manually, use the `kitti_converter` executable:

```bash
source ws/install/setup.bash
ros2 run kitti_to_ros2_bag kitti_converter <sequence_dir> <pose_file> <output_bag_dir>
```

- `<sequence_dir>`: Path to the sequence directory (e.g., `.../dataset/sequences/00`).
- `<pose_file>`: Path to the corresponding ground truth poses file (e.g., `.../dataset/poses/00.txt`). **Pass `"none"` if no pose file is available** (e.g., sequences 11-21).
- `<output_bag_dir>`: Output path for the bag directory (will be generated).

## Output Topics

- `/kitti/camera_left/image_raw` (`sensor_msgs/msg/Image`)
- `/kitti/camera_left/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/kitti/camera_right/image_raw` (`sensor_msgs/msg/Image`)
- `/kitti/camera_right/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/kitti/odom` (`nav_msgs/msg/Odometry`)
- `/tf` (`tf2_msgs/msg/TFMessage`)
