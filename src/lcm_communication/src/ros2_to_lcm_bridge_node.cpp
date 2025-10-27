#include <memory>
#include <vector>
#include <cmath>

// ROS 2 C++ 客户端库
#include "rclcpp/rclcpp.hpp"
// ROS 2 LaserScan 消息类型
#include "sensor_msgs/msg/laser_scan.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"

// LCM 库头文件保持不变
#include <lcm/lcm-cpp.hpp>
#include "lcm_communication/lcm_laser_data.hpp"
#include "lcm_communication/lcm_odom.hpp" 
#include "lcm_communication/lcm_imu.hpp" 
#include "lcm_communication/lcm_tof.hpp"
#include "lcm_communication/lcm_2d_laser_data.hpp"
// -----------------------------------------------------------------------------
// ROS 2 节点类
// -----------------------------------------------------------------------------
class BagToLcmNode : public rclcpp::Node
{
public:
    // 构造函数
    BagToLcmNode() : Node("ros2_to_lcm_bridge_node"), lcm_instance_("udpm://239.255.76.67:7667?ttl=1")
    {
        // 检查 LCM 是否成功初始化
        if (!lcm_instance_.good())
        {
            RCLCPP_ERROR(this->get_logger(), "LCM instance initialization failed!");
            // 抛出异常或使 rclcpp 关闭
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "LCM instance initialized successfully.");

        // 创建 ROS 2 订阅者
        // 参数: topic名称, QoS历史深度, 回调函数
        line_laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/laser_scan", 10, std::bind(&BagToLcmNode::lineLaserCallback, this, std::placeholders::_1));
        
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom",100,std::bind(&BagToLcmNode::odomCallback,this,std::placeholders::_1));
        
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("/imu",500,std::bind(&BagToLcmNode::imuCallback,this,std::placeholders::_1));

        tof_sub_ = this->create_subscription<sensor_msgs::msg::Range>("/tof",30,std::bind(&BagToLcmNode::tofCallback,this,std::placeholders::_1));

        laser_scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/pavo_scan_bottom", 30, std::bind(&BagToLcmNode::laserScanCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Node initialized. Subscribing to /laser_scan.");
        RCLCPP_INFO(this->get_logger(), "Node initialized. Subscribing to /odom.");
        RCLCPP_INFO(this->get_logger(), "Node initialized. Subscribing to /imu.");
        RCLCPP_INFO(this->get_logger(), "Node initialized. Subscribing to /tof.");
    }

private:
    // 订阅者的回调函数
    void lineLaserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // 创建 LCM 消息对象
        lcm_laser_data line_laser_scan_msg;

        // 时间戳转换
        // ROS 2 中 stamp 分为 sec 和 nanosec
        line_laser_scan_msg.timestamp = static_cast<int64_t>(msg->header.stamp.nanosec / 1000000);

        // 数据填充
        // 保持原有的逻辑，只复制前121个点
        for (size_t i = 0; i < 121; i++)
        {
            // 检查确保不会越界访问
            if (i < msg->ranges.size()) {
                line_laser_scan_msg.range[i] = msg->ranges[i] * 1000.0f;
            } else {
                // 如果原始数据不足121个点，用0填充剩余部分
                line_laser_scan_msg.range[i] = 0.0f;
            }
        }
        
        // 通过 LCM 发布消息    TODO 建议修改的是LCM_DTOF
        lcm_instance_.publish("LCM_LINE_LASER", &line_laser_scan_msg);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_)
    {
        lcm_odom lcm_odom_msg;

        lcm_odom_msg.timestamp = static_cast<int64_t>(odom_->header.stamp.nanosec / 1000000);
        lcm_odom_msg.x = odom_->pose.pose.position.x;
        lcm_odom_msg.y = odom_->pose.pose.position.y;

        const auto& q = odom_->pose.pose.orientation;
        lcm_odom_msg.theta = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        // 4. 轮子脉冲数

        lcm_odom_msg.left_wheel_pulse = static_cast<int32_t>(odom_->twist.twist.linear.x);
        lcm_odom_msg.right_wheel_pulse = static_cast<int32_t>(odom_->twist.twist.linear.y);

        lcm_instance_.publish("LCM_ODOM",&lcm_odom_msg);//建议修改的是LCM_2D_POSE
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu_)
    {
        lcm_imu lcm_imu_msg;
        std::cout<<"imu_timestamp: "<<imu_->header.stamp.nanosec<<std::endl;
        // 1. 时间戳转换
        lcm_imu_msg.timestamp = static_cast<int64_t>(imu_->header.stamp.nanosec / 1000000);
        std::cout << "IMU timestamp: " << lcm_imu_msg.timestamp << std::endl;

        lcm_imu_msg.acc_x = imu_->linear_acceleration.x;
        lcm_imu_msg.acc_y = imu_->linear_acceleration.y;
        lcm_imu_msg.acc_z = imu_->linear_acceleration.z;

        lcm_imu_msg.gyro_x = imu_->angular_velocity.x;
        lcm_imu_msg.gyro_y = imu_->angular_velocity.y;
        lcm_imu_msg.gyro_z = imu_->angular_velocity.z;

        auto& q = imu_->orientation;

        // Roll (x-axis rotation)
        double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
        lcm_imu_msg.roll = std::atan2(sinr_cosp, cosr_cosp);

        // Pitch (y-axis rotation)
        double sinp = 2 * (q.w * q.y - q.z * q.x);
        if (std::abs(sinp) >= 1)
            lcm_imu_msg.pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
        else
            lcm_imu_msg.pitch = std::asin(sinp);

        // Yaw (z-axis rotation)
        double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
        lcm_imu_msg.yaw = std::atan2(siny_cosp, cosy_cosp);

        // 通过 LCM 发布消息
        lcm_instance_.publish("LCM_IMU", &lcm_imu_msg);
    }

    void tofCallback(const sensor_msgs::msg::Range::SharedPtr tof_)
    {
        lcm_tof lcm_tof_msg;

        // 1. 时间戳转换
        lcm_tof_msg.timestamp = static_cast<int64_t>((tof_->header.stamp.sec) * 1000LL + tof_->header.stamp.nanosec / 1000000LL);

        // 2. 距离数据
        lcm_tof_msg.dist1 = tof_->range;

        // 3. 状态
        lcm_tof_msg.dist2 = tof_->min_range;

        lcm_tof_msg.dist3 = tof_->max_range;

        // 通过 LCM 发布消息
        lcm_instance_.publish("LCM_TOF", &lcm_tof_msg);
    }

    void laserScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // 创建 LCM 消息对象
        lcm_2d_laser_data laser_2d_scan_msg;
        // 时间戳转换
        // ROS 2 中 stamp 分为 sec 和 nanosec
        laser_2d_scan_msg.timestamp = static_cast<int64_t>(msg->header.stamp.sec * 1000 + msg->header.stamp.nanosec / 1000000);
        std::cout<<"laser_2d_scan_timestamp: "<<laser_2d_scan_msg.timestamp<<std::endl;
        laser_2d_scan_msg.frame_id = msg->header.frame_id;
        std::cout<<"laser_2d_scan_frame_id: "<< msg->header.frame_id <<std::endl;
        laser_2d_scan_msg.range_size = msg->ranges.size();
        std::cout<<"laser_2d_scan_ranges_size: "<<msg->ranges.size()<<std::endl;
        laser_2d_scan_msg.angle_increment = msg->angle_increment;
        std::cout << "laser_2d_scan_angle_increment: " << msg->angle_increment << std::endl;
        laser_2d_scan_msg.angle_min = msg->angle_min;
        std::cout << "laser_2d_scan_angle_min: " << msg->angle_min << std::endl;
        laser_2d_scan_msg.angle_max = msg->angle_max;
        std::cout << "laser_2d_scan_angle_max: " << msg->angle_max << std::endl;
        laser_2d_scan_msg.range_min = msg->range_min;
        std::cout <<"laser_2d_scan_range_min: "<< msg->range_min <<std::endl;
        laser_2d_scan_msg.range_max = msg->range_max;
        std::cout <<"laser_2d_scan_range_max: "<< msg->range_max <<std::endl;
        laser_2d_scan_msg.scan_time = msg->scan_time;
        std::cout<<"laser_2d_scan_scan_time: "<< msg->scan_time <<std::endl;//scan_time表示两次扫描之间的时间间隔
        laser_2d_scan_msg.time_increment = msg->time_increment;
        std::cout<<"laser_2d_scan_time_increment: "<< msg->time_increment <<std::endl;//time_increment表示每个测量点之间的时间间隔
        std::cout<<"---------------------------------"<<std::endl;
        // 数据填充
        int num_size = msg->ranges.size();
        // float angle_all = 0.0;
        for (size_t i = 0; i < num_size; i++)
        {
                laser_2d_scan_msg.ranges[i] = msg->ranges[i] ;
                // std::cout<<"lcm_laser_data_first_range: "<<laser_2d_scan_msg.ranges[i]<<std::endl;
                // angle_all += msg->angle_increment;

        }
        // std::cout<<"angle_all: "<<angle_all<<std::endl;
        lcm_instance_.publish("LCM_LASER_SCAN", &laser_2d_scan_msg);
    }

    // ROS 2 订阅者对象
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr line_laser_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr tof_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_sub_;
    // LCM 实例作为类的成员变量
    lcm::LCM lcm_instance_;
};

// -----------------------------------------------------------------------------
// 主函数
// -----------------------------------------------------------------------------
int main(int argc, char** argv)
{
    // 初始化 ROS 2
    rclcpp::init(argc, argv);

    // 创建并运行节点
    // rclcpp::spin 会阻塞程序，直到节点被关闭 (例如通过 Ctrl+C)
    rclcpp::spin(std::make_shared<BagToLcmNode>());

    // 关闭 ROS 2
    rclcpp::shutdown();

    return 0;
}


// 1. 创建订阅者对象
// 2. 设置订阅者的回调函数
// 3. 在回调函数中，将接收到的 ROS 2 消息转换为 LCM 消息格式