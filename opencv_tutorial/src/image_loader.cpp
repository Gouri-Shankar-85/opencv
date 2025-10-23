#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>

class ImagePublisher : public rclcpp::Node
{
public:
  ImagePublisher() : Node("image_loader")
  {
    this->declare_parameter<std::string>("image_path", ""); // Declare parameter with default value

    std::string image_path;
    this->get_parameter("image_path", image_path); // Get the parameter value

    if(image_path.empty())
    {
      RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter.");
      return;
    }

    // Load image using OpenCV
    cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

    if(cv_image_.empty())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to load image at path: %s", image_path.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Successfully loade image: %s", image_path.c_str());
    RCLCPP_INFO(this->get_logger(), "Image size: %d%d", cv_image_.cols, cv_image_.rows); 

    // Create publisher
    image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

    // Publish image at regular intervals
    timer_ = this->create_wall_timer
    (
      std::chrono::milliseconds(1000),
      std::bind(&ImagePublisher::publish_image, this)
    );

    RCLCPP_INFO(this->get_logger(), "Image publisher node initialized.");
    
  }
private:
  void publish_image()
  {
    if(cv_image_.empty())
    {
      return; // No image to publish
    }

    // Convert OpenCV image to ROS2 Image message
    std_msgs::msg::Header header;
    header.stamp = this->get_clock()->now();
    header.frame_id = "camera_frame";

    // Create cv_bridge image
    cv_bridge::CvImage cv_bridge_image;
    cv_bridge_image.header = header;
    cv_bridge_image.encoding = sensor_msgs::image_encodings::BGR8;
    cv_bridge_image.image = cv_image_;  

    // Convert to ROS2 Image message and publish
    auto ros_image = cv_bridge_image.toImageMsg();
    image_publisher_->publish(*ros_image);

    RCLCPP_INFO(this->get_logger(), "Published image at time: %d.%d", header.stamp.sec, header.stamp.nanosec);
  }

  cv::Mat cv_image_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;  
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImagePublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}