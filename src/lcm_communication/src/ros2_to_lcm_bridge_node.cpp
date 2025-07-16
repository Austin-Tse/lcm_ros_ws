#include <memory>
#include <vector>
#include <cmath>

// ROS 2 C++ 客户端库
#include "rclcpp/rclcpp.hpp"
// ROS 2 LaserScan 消息类型
#include "sensor_msgs/msg/laser_scan.hpp"

// LCM 库头文件保持不变
#include <lcm/lcm-cpp.hpp>
#include "lcm_communication/lcm_laser_data.hpp"
#include "lcm_communication/lcm_odom.hpp" // 未使用，可以移除
#include "lcm_communication/lcm_imu.hpp"  // 未使用，可以移除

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
        line_laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/laser_scan", 10, std::bind(&BagToLcmNode::lineLaserCallback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "Node initialized. Subscribing to /laser_scan.");
    }

private:
    // 订阅者的回调函数
    void lineLaserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // 创建 LCM 消息对象
        lcm_laser_data laser_scan_msg;

        // 时间戳转换
        // ROS 2 中 stamp 分为 sec 和 nanosec
        double time_in_seconds = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        laser_scan_msg.timestamp = static_cast<int64_t>(time_in_seconds * 1000);

        // 数据填充
        // 保持原有的逻辑，只复制前121个点
        for (size_t i = 0; i < 121; i++)
        {
            // 检查确保不会越界访问
            if (i < msg->ranges.size()) {
                laser_scan_msg.range[i] = msg->ranges[i] * 1000.0f;
            } else {
                // 如果原始数据不足121个点，用0填充剩余部分
                laser_scan_msg.range[i] = 0.0f;
            }
        }
        
        // 通过 LCM 发布消息
        lcm_instance_.publish("LCM_LINE_LASER", &laser_scan_msg);
    }

    // ROS 2 订阅者对象
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr line_laser_sub_;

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