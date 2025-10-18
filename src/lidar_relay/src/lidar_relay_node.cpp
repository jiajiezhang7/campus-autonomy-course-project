#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class LidarRelayNode : public rclcpp::Node
{
public:
    LidarRelayNode() : Node("lidar_relay_node")
    {
        // 订阅 /lidar_points 话题
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar_points", 10,
            std::bind(&LidarRelayNode::lidarCallback, this, std::placeholders::_1));

        // 发布到 /lidar_points2 话题
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_points2", 10);
    }

private:
    void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // 发布接收到的消息
        publisher_->publish(*msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarRelayNode>());
    rclcpp::shutdown();
    return 0;
}
