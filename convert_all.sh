#!/bin/bash

# Ensure script stops on first error
set -e

KITTI_BASE_DIR="/home/qin/Downloads/data_odometry_gray/dataset/sequences"
KITTI_POSE_DIR="/home/qin/Downloads/data_odometry_poses/dataset/poses"
OUTPUT_BAGS_DIR="./kitti_bags"

mkdir -p "$OUTPUT_BAGS_DIR"

# Source ROS 2 environment
# Uncomment and update the line below if not already sourced
# source /opt/ros/humble/setup.bash
# source install/setup.bash

# Process sequences 00 to 21
for i in $(seq -w 0 21); do
    SEQ_DIR="$KITTI_BASE_DIR/$i"
    OUTPUT_BAG="$OUTPUT_BAGS_DIR/kitti_sequence_$i"

    # Sequences 11 to 21 don't have poses
    # Force base 10 interpretation to avoid octal error with 08/09
    if [ "$((10#$i))" -ge 11 ]; then
        POSE_FILE="none"
    else
        POSE_FILE="$KITTI_POSE_DIR/$i.txt"
    fi

    if [ -d "$SEQ_DIR" ]; then
        echo "Converting sequence $i..."
        ros2 run kitti_to_ros2_bag kitti_converter "$SEQ_DIR" "$POSE_FILE" "$OUTPUT_BAG"
        echo "Finished sequence $i"
    else
        echo "Sequence directory $SEQ_DIR does not exist. Skipping."
    fi
done

echo "All sequences processed."
