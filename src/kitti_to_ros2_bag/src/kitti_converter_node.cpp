#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <iomanip>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_cpp/writers/sequential_writer.hpp"
#include "rosbag2_storage/storage_options.hpp"

#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <opencv2/opencv.hpp>
#if __has_include("cv_bridge/cv_bridge.hpp")
#include "cv_bridge/cv_bridge.hpp"
#else
#include "cv_bridge/cv_bridge.h"
#endif

namespace fs = std::filesystem;

class KittiConverter {
public:
    KittiConverter(const std::string& sequence_dir, const std::string& pose_file, const std::string& output_bag)
        : sequence_dir_(sequence_dir), pose_file_(pose_file), output_bag_(output_bag) {
    }

    void convert() {
        // Init bag writer
        rosbag2_cpp::Writer writer;
        rosbag2_storage::StorageOptions storage_options;
        storage_options.uri = output_bag_;
        storage_options.storage_id = "mcap";
        rosbag2_cpp::ConverterOptions converter_options;
        converter_options.input_serialization_format = "cdr";
        converter_options.output_serialization_format = "cdr";

        writer.open(storage_options, converter_options);

        // Topics
        rosbag2_storage::TopicMetadata tm_left_img;
        tm_left_img.name = "/kitti/camera_left/image_raw";
        tm_left_img.type = "sensor_msgs/msg/Image";
        tm_left_img.serialization_format = "cdr";
        writer.create_topic(tm_left_img);

        rosbag2_storage::TopicMetadata tm_left_info;
        tm_left_info.name = "/kitti/camera_left/camera_info";
        tm_left_info.type = "sensor_msgs/msg/CameraInfo";
        tm_left_info.serialization_format = "cdr";
        writer.create_topic(tm_left_info);

        rosbag2_storage::TopicMetadata tm_right_img;
        tm_right_img.name = "/kitti/camera_right/image_raw";
        tm_right_img.type = "sensor_msgs/msg/Image";
        tm_right_img.serialization_format = "cdr";
        writer.create_topic(tm_right_img);

        rosbag2_storage::TopicMetadata tm_right_info;
        tm_right_info.name = "/kitti/camera_right/camera_info";
        tm_right_info.type = "sensor_msgs/msg/CameraInfo";
        tm_right_info.serialization_format = "cdr";
        writer.create_topic(tm_right_info);

        rosbag2_storage::TopicMetadata tm_odom;
        tm_odom.name = "/kitti/odom";
        tm_odom.type = "nav_msgs/msg/Odometry";
        tm_odom.serialization_format = "cdr";
        writer.create_topic(tm_odom);

        rosbag2_storage::TopicMetadata tm_tf;
        tm_tf.name = "/tf";
        tm_tf.type = "tf2_msgs/msg/TFMessage";
        tm_tf.serialization_format = "cdr";
        writer.create_topic(tm_tf);

        std::vector<double> timestamps = readTimestamps(sequence_dir_ + "/times.txt");
        if (timestamps.empty()) {
            std::cerr << "No timestamps found." << std::endl;
            return;
        }

        std::vector<std::vector<double>> P0, P1;
        readCalibration(sequence_dir_ + "/calib.txt", P0, P1);

        std::vector<std::vector<double>> poses;
        if (pose_file_ != "none" && fs::exists(pose_file_)) {
            poses = readPoses(pose_file_);
        } else {
            std::cout << "No poses file provided or found. Skipping poses." << std::endl;
        }

        std::string image_0_dir = sequence_dir_ + "/image_0";
        std::string image_1_dir = sequence_dir_ + "/image_1";

        rclcpp::Serialization<sensor_msgs::msg::Image> image_serializer;
        rclcpp::Serialization<sensor_msgs::msg::CameraInfo> camera_info_serializer;
        rclcpp::Serialization<nav_msgs::msg::Odometry> odom_serializer;
        rclcpp::Serialization<tf2_msgs::msg::TFMessage> tf_serializer;

        for (size_t i = 0; i < timestamps.size(); ++i) {
            if (i % 100 == 0) std::cout << "Processing frame " << i << " / " << timestamps.size() << std::endl;

            rclcpp::Time stamp(static_cast<int64_t>(timestamps[i] * 1e9));

            // Images
            std::stringstream ss;
            ss << std::setfill('0') << std::setw(6) << i << ".png";
            std::string img_name = ss.str();

            std::string img0_path = image_0_dir + "/" + img_name;
            std::string img1_path = image_1_dir + "/" + img_name;

            cv::Mat img0 = cv::imread(img0_path, cv::IMREAD_GRAYSCALE);
            cv::Mat img1 = cv::imread(img1_path, cv::IMREAD_GRAYSCALE);

            if (!img0.empty()) {
                auto msg0 = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", img0).toImageMsg();
                msg0->header.stamp = stamp;
                msg0->header.frame_id = "camera_left";
                
                auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();
                image_serializer.serialize_message(msg0.get(), serialized_msg.get());
                writer.write(serialized_msg, "/kitti/camera_left/image_raw", "sensor_msgs/msg/Image", stamp);

                sensor_msgs::msg::CameraInfo info0;
                info0.header = msg0->header;
                if (!P0.empty()) fillCameraInfo(info0, P0[0], img0.cols, img0.rows);
                auto serialized_info = std::make_shared<rclcpp::SerializedMessage>();
                camera_info_serializer.serialize_message(&info0, serialized_info.get());
                writer.write(serialized_info, "/kitti/camera_left/camera_info", "sensor_msgs/msg/CameraInfo", stamp);
            }

            if (!img1.empty()) {
                auto msg1 = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", img1).toImageMsg();
                msg1->header.stamp = stamp;
                msg1->header.frame_id = "camera_right";

                auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();
                image_serializer.serialize_message(msg1.get(), serialized_msg.get());
                writer.write(serialized_msg, "/kitti/camera_right/image_raw", "sensor_msgs/msg/Image", stamp);

                sensor_msgs::msg::CameraInfo info1;
                info1.header = msg1->header;
                if (!P1.empty()) fillCameraInfo(info1, P1[0], img1.cols, img1.rows);
                auto serialized_info = std::make_shared<rclcpp::SerializedMessage>();
                camera_info_serializer.serialize_message(&info1, serialized_info.get());
                writer.write(serialized_info, "/kitti/camera_right/camera_info", "sensor_msgs/msg/CameraInfo", stamp);
            }

            // Pose
            if (i < poses.size()) {
                const auto& p = poses[i];
                // p contains 12 elements of 3x4 transform matrix
                // P = [R t]
                //     [0 1]
                
                nav_msgs::msg::Odometry odom;
                odom.header.stamp = stamp;
                odom.header.frame_id = "map";
                odom.child_frame_id = "camera_left"; // KITTI pose is typically for left camera

                odom.pose.pose.position.x = p[3];
                odom.pose.pose.position.y = p[7];
                odom.pose.pose.position.z = p[11];

                // Convert rotation matrix to quaternion
                cv::Mat R = (cv::Mat_<double>(3, 3) << p[0], p[1], p[2],
                                                       p[4], p[5], p[6],
                                                       p[8], p[9], p[10]);
                cv::Mat t = (cv::Mat_<double>(3, 1) << p[3], p[7], p[11]);
                
                // compute quaternion from R
                double trace = R.at<double>(0,0) + R.at<double>(1,1) + R.at<double>(2,2);
                double qw, qx, qy, qz;
                if (trace > 0) {
                    double s = 0.5 / sqrt(trace + 1.0);
                    qw = 0.25 / s;
                    qx = (R.at<double>(2,1) - R.at<double>(1,2)) * s;
                    qy = (R.at<double>(0,2) - R.at<double>(2,0)) * s;
                    qz = (R.at<double>(1,0) - R.at<double>(0,1)) * s;
                } else {
                    if (R.at<double>(0,0) > R.at<double>(1,1) && R.at<double>(0,0) > R.at<double>(2,2)) {
                        double s = 2.0 * sqrt(1.0 + R.at<double>(0,0) - R.at<double>(1,1) - R.at<double>(2,2));
                        qw = (R.at<double>(2,1) - R.at<double>(1,2)) / s;
                        qx = 0.25 * s;
                        qy = (R.at<double>(0,1) + R.at<double>(1,0)) / s;
                        qz = (R.at<double>(0,2) + R.at<double>(2,0)) / s;
                    } else if (R.at<double>(1,1) > R.at<double>(2,2)) {
                        double s = 2.0 * sqrt(1.0 + R.at<double>(1,1) - R.at<double>(0,0) - R.at<double>(2,2));
                        qw = (R.at<double>(0,2) - R.at<double>(2,0)) / s;
                        qx = (R.at<double>(0,1) + R.at<double>(1,0)) / s;
                        qy = 0.25 * s;
                        qz = (R.at<double>(1,2) + R.at<double>(2,1)) / s;
                    } else {
                        double s = 2.0 * sqrt(1.0 + R.at<double>(2,2) - R.at<double>(0,0) - R.at<double>(1,1));
                        qw = (R.at<double>(1,0) - R.at<double>(0,1)) / s;
                        qx = (R.at<double>(0,2) + R.at<double>(2,0)) / s;
                        qy = (R.at<double>(1,2) + R.at<double>(2,1)) / s;
                        qz = 0.25 * s;
                    }
                }

                odom.pose.pose.orientation.w = qw;
                odom.pose.pose.orientation.x = qx;
                odom.pose.pose.orientation.y = qy;
                odom.pose.pose.orientation.z = qz;

                auto serialized_odom = std::make_shared<rclcpp::SerializedMessage>();
                odom_serializer.serialize_message(&odom, serialized_odom.get());
                writer.write(serialized_odom, "/kitti/odom", "nav_msgs/msg/Odometry", stamp);

                tf2_msgs::msg::TFMessage tf_msg;
                geometry_msgs::msg::TransformStamped tfs;
                tfs.header = odom.header;
                tfs.child_frame_id = odom.child_frame_id;
                tfs.transform.translation.x = odom.pose.pose.position.x;
                tfs.transform.translation.y = odom.pose.pose.position.y;
                tfs.transform.translation.z = odom.pose.pose.position.z;
                tfs.transform.rotation = odom.pose.pose.orientation;
                tf_msg.transforms.push_back(tfs);

                auto serialized_tf = std::make_shared<rclcpp::SerializedMessage>();
                tf_serializer.serialize_message(&tf_msg, serialized_tf.get());
                writer.write(serialized_tf, "/tf", "tf2_msgs/msg/TFMessage", stamp);
            }
        }
        std::cout << "Done!" << std::endl;
    }

private:
    std::string sequence_dir_;
    std::string pose_file_;
    std::string output_bag_;

    std::vector<double> readTimestamps(const std::string& path) {
        std::vector<double> times;
        std::ifstream file(path);
        if (file.is_open()) {
            double t;
            while (file >> t) {
                times.push_back(t);
            }
        }
        return times;
    }

    void readCalibration(const std::string& path, std::vector<std::vector<double>>& P0, std::vector<std::vector<double>>& P1) {
        std::ifstream file(path);
        if (!file.is_open()) return;

        std::string line;
        while (std::getline(file, line)) {
            if (line.rfind("P0:", 0) == 0) {
                P0.push_back(parseMatrixLine(line.substr(3)));
            } else if (line.rfind("P1:", 0) == 0) {
                P1.push_back(parseMatrixLine(line.substr(3)));
            }
        }
    }

    std::vector<double> parseMatrixLine(const std::string& line) {
        std::vector<double> values;
        std::stringstream ss(line);
        double v;
        while (ss >> v) {
            values.push_back(v);
        }
        return values;
    }

    std::vector<std::vector<double>> readPoses(const std::string& path) {
        std::vector<std::vector<double>> poses;
        std::ifstream file(path);
        if (!file.is_open()) return poses;

        std::string line;
        while (std::getline(file, line)) {
            poses.push_back(parseMatrixLine(line));
        }
        return poses;
    }

    void fillCameraInfo(sensor_msgs::msg::CameraInfo& info, const std::vector<double>& P, int width, int height) {
        info.width = width;
        info.height = height;
        info.distortion_model = "plumb_bob";
        info.d = std::vector<double>(5, 0.0);

        if (P.size() >= 12) {
            for (int i = 0; i < 12; ++i) {
                info.p[i] = P[i];
            }
            // Extract K from P (first 3x3)
            info.k[0] = P[0]; info.k[1] = P[1]; info.k[2] = P[2];
            info.k[3] = P[4]; info.k[4] = P[5]; info.k[5] = P[6];
            info.k[6] = P[8]; info.k[7] = P[9]; info.k[8] = P[10];

            info.r[0] = 1.0; info.r[1] = 0.0; info.r[2] = 0.0;
            info.r[3] = 0.0; info.r[4] = 1.0; info.r[5] = 0.0;
            info.r[6] = 0.0; info.r[7] = 0.0; info.r[8] = 1.0;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    if (argc < 4) {
        std::cerr << "Usage: kitti_converter <sequence_dir> <pose_file> <output_bag_dir>" << std::endl;
        return 1;
    }

    std::string sequence_dir = argv[1];
    std::string pose_file = argv[2];
    std::string output_bag = argv[3];

    KittiConverter converter(sequence_dir, pose_file, output_bag);
    converter.convert();

    rclcpp::shutdown();
    return 0;
}
