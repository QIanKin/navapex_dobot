#include <cstddef>
#include <memory>

#include <custom_msg/msg/livox_pointcloud.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>

using InputCloud = custom_msg::msg::LivoxPointcloud;
using OutputCloud = livox_ros_driver2::msg::CustomMsg;

// 重映射背包自带的mid360驱动话题格式 
// 点云需转换格式
// imu直接重映射
class FastLio2Bridge : public rclcpp::Node
{
public:
    FastLio2Bridge() : Node("fast_lio2_bridge")
    {
        cloud_pub_ = create_publisher<OutputCloud>("/livox/lidar", rclcpp::QoS(20).reliable());
        cloud_sub_ = create_subscription<InputCloud>(
            "/livox_Lidar_node/xyz/pointcloud",
            rclcpp::SensorDataQoS(),
            [this](const InputCloud & input)
            { 
                forward_cloud(input); 
            });
    }

private:
    void forward_cloud(const InputCloud & input)
    {
        if (input.point_num != input.points.size()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Discarding Livox cloud: point_num does not match points.size()");
            return;
        }

        OutputCloud output;
        output.header = input.header;
        output.timebase = input.timebase;
        output.point_num = input.point_num;
        output.lidar_id = input.lidar_id;
        output.rsvd = input.rsvd;
        output.points.resize(input.points.size());

        for (std::size_t i = 0; i < input.points.size(); ++i) {
            const auto & source = input.points[i];
            auto & target = output.points[i];
            target.offset_time = source.offset_time;
            target.x = source.x;
            target.y = source.y;
            target.z = source.z;
            target.reflectivity = source.reflectivity;
            target.tag = source.tag;
            target.line = source.line;
        }

        cloud_pub_->publish(output);
    }

    rclcpp::Publisher<OutputCloud>::SharedPtr cloud_pub_;
    rclcpp::Subscription<InputCloud>::SharedPtr cloud_sub_;

};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastLio2Bridge>());
  rclcpp::shutdown();
  return 0;
}
