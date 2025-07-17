#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>

// ROS 2 Headers
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

// LCM Headers (no change needed)
#include <lcm/lcm-cpp.hpp>
#include "lcm_communication/lcm_laser_data.hpp"
#include "lcm_communication/lcm_odom.hpp"
#include "lcm_communication/lcm_imu.hpp"

// 使用 using 声明简化代码
using namespace std::chrono_literals;

// 将所有节点逻辑封装在一个继承自 rclcpp::Node 的类中
class LcmToRos2Bridge : public rclcpp::Node {
public:
    LcmToRos2Bridge() : Node("lcm_to_ros2_bridge_node") {
        RCLCPP_INFO(this->get_logger(), "LCM to ROS 2 Bridge Node starting up...");

        // 初始化 LCM
        // udpm://239.255.76.67:7667?ttl=1 是一个多播地址
        std::string lcm_url = "udpm://239.255.76.67:7667?ttl=1";
        lcm_ = std::make_unique<lcm::LCM>(lcm_url);
        if (!lcm_->good()) {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize LCM on URL: %s", lcm_url.c_str());
            // 抛出异常或调用 rclcpp::shutdown()
            throw std::runtime_error("LCM initialization failed");
        }
        RCLCPP_INFO(this->get_logger(), "LCM initialized successfully on URL: %s", lcm_url.c_str());

        // 创建 ROS 2 发布者
        // 第二个参数是 QoS profile 的 history depth
        laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/laser_scan", 10);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

        // 订阅 LCM 频道
        // 注意，回调函数的第三个参数现在是 this 指针
        lcm_->subscribe("LCM_LINE_LASER", &LcmToRos2Bridge::handleLineLaserMessage, this);
        lcm_->subscribe("LCM_ODOM", &LcmToRos2Bridge::handleOdomMessage, this);
        lcm_->subscribe("LCM_IMU", &LcmToRos2Bridge::handleIMUMessage, this);
    }

    // 主运行循环
    void run() {
        RCLCPP_INFO(this->get_logger(), "Node is running and waiting for LCM messages...");
        while (rclcpp::ok()) {
            // handleTimeout 会阻塞等待消息，超时时间为 100 毫秒
            // 这使得循环可以在没有 LCM 消息时也能响应 Ctrl+C
            lcm_->handleTimeout(100);
        }
    }

private:
    // LCM 回调函数，现在是类的成员函数
    void handleLineLaserMessage(const lcm::ReceiveBuffer* rbuf, const std::string& chan,
                                const lcm_laser_data* msg) {
        (void)rbuf; // 避免 "unused parameter" 警告
        (void)chan; // 避免 "unused parameter" 警告

        auto laser_msg = sensor_msgs::msg::LaserScan();
        laser_msg.header.frame_id = "base_link";
        // LCM 时间戳是 int64_t 毫秒，转换为 rclcpp::Time
        // 直接从纳秒构造，避免浮点数精度问题
        laser_msg.header.stamp = rclcpp::Time(msg->timestamp * 1000000LL);

        laser_msg.angle_min = -0.5236;
        laser_msg.angle_max = 0.5236;
        laser_msg.angle_increment = 0.00872667;
        laser_msg.range_min = 0.0;
        laser_msg.range_max = 5.0;
        // laser_msg.time_increment is not strictly necessary for many applications

        laser_msg.ranges.reserve(121);
        for (size_t i = 0; i < 121; i++) {
            laser_msg.ranges.push_back(static_cast<float>(msg->range[i] / 1000.0));
        }

        laser_pub_->publish(laser_msg);
    }


    //这是里程计数据转发
    void handleOdomMessage(const lcm::ReceiveBuffer* rbuf, const std::string& chan,
                           const lcm_odom* msg) {

        RCLCPP_INFO(this->get_logger(), 
        "Received LCM odom: [ts: %ld, x: %.3f, y: %.3f, theta: %.3f, l_pulse: %ld, r_pulse: %ld]",
        msg->timestamp, 
        msg->x, 
        msg->y, 
        msg->theta, 
        msg->left_wheel_pulse, 
        msg->right_wheel_pulse);

        (void)rbuf; (void)chan;
        auto odom_msg = nav_msgs::msg::Odometry();
        odom_msg.header.stamp = rclcpp::Time(msg->timestamp * 1000000LL);
        odom_msg.header.frame_id = "base_link"; // 通常是 odom 或 map
        odom_msg.child_frame_id = "wheel_link"; // 通常是 base_link 或 base_footprint

        odom_msg.pose.pose.position.x = msg->x;
        odom_msg.pose.pose.position.y = msg->y;
        odom_msg.pose.pose.position.z = 0.0;

        auto q = yawToQuaternion(msg->theta);
        odom_msg.pose.pose.orientation.w = q.w;
        odom_msg.pose.pose.orientation.x = q.x;
        odom_msg.pose.pose.orientation.y = q.y;
        odom_msg.pose.pose.orientation.z = q.z;

        
        // 原始代码将脉冲数放在了twist里，这里保留该行为
        odom_msg.twist.twist.linear.x = msg->left_wheel_pulse;
        odom_msg.twist.twist.linear.y = msg->right_wheel_pulse;
    
        odom_pub_->publish(odom_msg);
    }

    void handleIMUMessage(const lcm::ReceiveBuffer* rbuf, const std::string& chan,
                          const lcm_imu* msg) {
        (void)rbuf; (void)chan;
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = rclcpp::Time(msg->timestamp * 1000000LL);
        imu_msg.header.frame_id = "imu_link";

        imu_msg.angular_velocity.x = msg->gyro_x;
        imu_msg.angular_velocity.y = msg->gyro_y;
        imu_msg.angular_velocity.z = msg->gyro_z;

        imu_msg.linear_acceleration.x = msg->acc_x;
        imu_msg.linear_acceleration.y = msg->acc_y;
        imu_msg.linear_acceleration.z = msg->acc_z;

        // 注意：IMU 消息的 orientation 字段是一个四元数 (w,x,y,z)
        // 原始代码将欧拉角 (roll, pitch, yaw) 错误地赋给了四元数的 (x,y,z)
        // 这是一个常见的错误。IMU 通常直接提供四元数。如果只提供欧拉角，需要转换。
        // 这里我假设你可能需要从欧拉角转换，但因为 IMU 没有提供 w，所以无法直接构成有效四元数。
        // 如果你的 IMU 原始数据确实只有欧拉角，你需要一个转换函数。
        // 为保持与原代码行为一致，这里暂时保留，但请注意这在语义上是不正确的。
        auto imu_ = eulerToQuaternion(msg->roll,msg->pitch,msg->yaw);

        imu_msg.orientation.x = imu_.x;
        imu_msg.orientation.y = imu_.y;
        imu_msg.orientation.z = imu_.z;
        imu_msg.orientation.w = imu_.w; 
        // 如果你的IMU没有提供姿态，应该将orientation_covariance[0]设为-1

        imu_pub_->publish(imu_msg);
    }

    // 辅助函数，现在是类的私有成员
    struct Quaternion { double w, x, y, z; };
    Quaternion yawToQuaternion(double yaw) {
        double halfYaw = yaw * 0.5;
        Quaternion q;
        q.w = cos(halfYaw);
        q.x = 0.0;
        q.y = 0.0;
        q.z = sin(halfYaw);
        return q;
    }

    // New helper function
    Quaternion eulerToQuaternion(double roll, double pitch, double yaw) {
        double cr = cos(roll * 0.5);
        double sr = sin(roll * 0.5);
        double cp = cos(pitch * 0.5);
        double sp = sin(pitch * 0.5);
        double cy = cos(yaw * 0.5);
        double sy = sin(yaw * 0.5);

        Quaternion q;
        q.w = cr * cp * cy + sr * sp * sy;
        q.x = sr * cp * cy - cr * sp * sy;
        q.y = cr * sp * cy + sr * cp * sy;
        q.z = cr * cp * sy - sr * sp * cy;
        return q;
    }

    // 成员变量
    std::unique_ptr<lcm::LCM> lcm_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
};


int main(int argc, char** argv) {
    // 初始化 ROS 2
    rclcpp::init(argc, argv);

    try {
        // 创建节点实例
        auto lcm_bridge_node = std::make_shared<LcmToRos2Bridge>();
        // 运行节点的主循环
        lcm_bridge_node->run();
    } catch (const std::exception& e) {
        // 使用一个临时的哑节点来记录致命错误
        auto logger = rclcpp::get_logger("lcm_to_ros2_bridge_main");
        RCLCPP_FATAL(logger, "Caught exception in main: %s", e.what());
    }

    // 关闭 ROS 2
    rclcpp::shutdown();
    return 0;
}