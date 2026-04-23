#include <memory>
#include <iostream>
#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_transport/reader_writer_factory.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "sensor_msgs/msg/imu.hpp" // Replace with your message type

#define PI 3.14159265358979323846

void read_bag(const std::string & bag_path) {
    // 1. Configure storage options
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_path;
    storage_options.storage_id = "mcap"; // or "sqlite3" depending on your bag format

    // 2. Create the reader
    auto reader = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
    reader->open(storage_options);

    // 3. Setup deserialization
    rclcpp::Serialization<sensor_msgs::msg::Imu> serialization;


    Eigen::Vector3d mean_acceleration(0.0, 0.0, 0.0);
    Eigen::Vector3d mean_angular_velocity(0.0, 0.0, 0.0);

    size_t count = 0;

    // 4. Iterate through messages
    while (reader->has_next()) {
        auto bag_message = reader->read_next();
        
        // Filter by topic if needed
        if (bag_message->topic_name == "/livox/imu") { // Replace with your topic name
            // Create a serialized message wrapper
            rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
            
            // Create a message instance to hold deserialized data
            auto ros_msg = std::make_shared<sensor_msgs::msg::Imu>();
            
            // Deserialize
            serialization.deserialize_message(&serialized_msg, ros_msg.get());
            
            // Process your data
            if(count == 0)
            {
                mean_acceleration.x() = ros_msg->linear_acceleration.x;
                mean_acceleration.y() = ros_msg->linear_acceleration.y;
                mean_acceleration.z() = ros_msg->linear_acceleration.z;
                mean_angular_velocity.x() = ros_msg->angular_velocity.x;
                mean_angular_velocity.y() = ros_msg->angular_velocity.y;
                mean_angular_velocity.z() = ros_msg->angular_velocity.z;
            }
            else
            {
                mean_acceleration.x() += ros_msg->linear_acceleration.x;
                mean_acceleration.y() += ros_msg->linear_acceleration.y;
                mean_acceleration.z() += ros_msg->linear_acceleration.z;
                mean_angular_velocity.x() += ros_msg->angular_velocity.x;
                mean_angular_velocity.y() += ros_msg->angular_velocity.y;
                mean_angular_velocity.z() += ros_msg->angular_velocity.z;
            }

            count++;
        }
    }
    mean_acceleration = mean_acceleration / count;
    mean_angular_velocity = mean_angular_velocity / count;


    Eigen::Vector3d cov_acc(0.0, 0.0, 0.0);
    Eigen::Vector3d cov_angular_vel(0.0, 0.0, 0.0);

    count = 0;

    reader->open(storage_options);
    while (reader->has_next()) {
        auto bag_message = reader->read_next();
        
        // Filter by topic if needed
        if (bag_message->topic_name == "/livox/imu") { // Replace with your topic name
            // Create a serialized message wrapper
            rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
            
            // Create a message instance to hold deserialized data
            auto ros_msg = std::make_shared<sensor_msgs::msg::Imu>();
            
            // Deserialize
            serialization.deserialize_message(&serialized_msg, ros_msg.get());

            cov_acc.x() += (ros_msg->linear_acceleration.x - mean_acceleration.x()) * (ros_msg->linear_acceleration.x - mean_acceleration.x());
            cov_acc.y() += (ros_msg->linear_acceleration.y - mean_acceleration.y()) * (ros_msg->linear_acceleration.y - mean_acceleration.y());
            cov_acc.z() += (ros_msg->linear_acceleration.z - mean_acceleration.z()) * (ros_msg->linear_acceleration.z - mean_acceleration.z());
            cov_angular_vel.x() += (ros_msg->angular_velocity.x - mean_angular_velocity.x()) * (ros_msg->angular_velocity.x - mean_angular_velocity.x());
            cov_angular_vel.y() += (ros_msg->angular_velocity.y - mean_angular_velocity.y()) * (ros_msg->angular_velocity.y - mean_angular_velocity.y());
            cov_angular_vel.z() += (ros_msg->angular_velocity.z - mean_angular_velocity.z()) * (ros_msg->angular_velocity.z - mean_angular_velocity .z());
            
            std::cout << " current acc: " << cov_acc.transpose() << " current angular vel: " << cov_angular_vel.transpose() << std::endl;
            count++;
        }
    }

    cov_acc = cov_acc / count;
    cov_angular_vel = cov_angular_vel / count;

    double gav = std::sqrt(mean_acceleration.squaredNorm());
    double theta_x_1 = std::acos(mean_acceleration.x() / gav);
    double theta_y_1 = std::acos(mean_acceleration.y() / gav);
    double theta_z_1 = std::acos(mean_acceleration.z() / gav);
    std::cout << "Mean Acceleration: " << mean_acceleration.transpose() << std::endl;
    std::cout << "theta_x_1: " << theta_x_1 * 180.0 / PI << " degrees" << std::endl;
    std::cout << "theta_y_1: " << theta_y_1 * 180.0 / PI << " degrees" << std::endl;
    std::cout << "theta_z_1: " << theta_z_1 * 180.0 / PI << " degrees" << std::endl;

    double theta_x_2 = std::atan2(mean_acceleration.y(), std::sqrt(mean_acceleration.x() * mean_acceleration.x() + mean_acceleration.z() * mean_acceleration.z()));
    double theta_y_2 = std::atan2(mean_acceleration.x(), std::sqrt(mean_acceleration.y() * mean_acceleration.y() + mean_acceleration.z() * mean_acceleration.z()));
    double theta_z_2 = std::atan2(mean_acceleration.z(), std::sqrt(mean_acceleration.x() * mean_acceleration.x() + mean_acceleration.y() * mean_acceleration.y()));

    std::cout << "theta_x_2: " << theta_x_2 * 180.0 / PI << " degrees" << std::endl;
    std::cout << "theta_y_2: " << theta_y_2 * 180.0 / PI << " degrees" << std::endl;
    std::cout << "theta_z_2: " << theta_z_2 * 180.0 / PI << " degrees" << std::endl;


    std::cout << "Covariance of Acceleration: " << cov_acc.transpose() << std::endl;
    std::cout << "Covariance of Angular Velocity: " << cov_angular_vel.transpose() << std::endl;

    Eigen::Matrix3d trans_x = Eigen::Matrix3d::Identity();
    trans_x << 1.0,            0.0,               0.0,
                0.0, std::cos(theta_x_2), -std::sin(theta_x_2),
                0.0, std::sin(theta_x_2), std::cos(theta_x_2);
    Eigen::Matrix3d trans_y = Eigen::Matrix3d::Identity();
    trans_y << std::cos(-theta_y_2),    0.0, std::sin(-theta_y_2),
                    0.0,                1.0,        0.0,
                -std::sin(-theta_y_2),  0.0, std::cos(-theta_y_2);

    Eigen::Matrix3d trans = trans_y * trans_x;
    std::cout << "transformation matrix: \n" << trans << std::endl;

}

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    
    std::string bag_path = "/home/xingqiao/dataset/imu_calib/rosbag2_2026_04_23-11_32_01/rosbag2_2026_04_23-11_32_01_0.mcap";
    read_bag(bag_path);
    
    rclcpp::shutdown();
    return 0;
}