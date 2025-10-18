#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <thread>
#include <mutex>

class StatisticalOutlierRemovalNode : public rclcpp::Node
{
public:
  StatisticalOutlierRemovalNode()
  : Node("pc_filter_node")
  {
    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "lidar_points", 10, std::bind(&StatisticalOutlierRemovalNode::pointcloud_callback, this, std::placeholders::_1));
    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_cloud", 10);
  }

private:
  void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // Launch a new thread to handle the point cloud processing
    std::thread(&StatisticalOutlierRemovalNode::process_pointcloud, this, msg).detach();
  }

  void process_pointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(50);
    sor.setStddevMulThresh(1.0);
    sor.filter(*cloud_filtered);

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*cloud_filtered, output);
    output.header = msg->header;
    
    // Use a mutex to ensure thread safety when publishing the message
    std::lock_guard<std::mutex> lock(publisher_mutex_);
    publisher_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  std::mutex publisher_mutex_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StatisticalOutlierRemovalNode>());
  rclcpp::shutdown();
  return 0;
}
