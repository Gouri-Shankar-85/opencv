#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>
#include<opencv2/imgproc.hpp>

class ImagePublisher : public rclcpp::Node
{
public:
    ImagePublisher() : Node("binary_threshold")
    {
        this->declare_parameter<std::string>("image_path", ""); 
        this->declare_parameter<int>("threshold_value", 240);

        std::string image_path;
        int threshold_value;

        this->get_parameter("image_path", image_path);
        this->get_parameter("threshold_value", threshold_value);

        if(image_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter !");
            return;
        }

        cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

        if(cv_image_.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load image path at : %s", image_path.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully loaded image: %s", image_path.c_str());
        RCLCPP_INFO(this->get_logger(), "Image size : %dx%d", cv_image_.cols, cv_image_.rows);

        apply_binary_threshold(threshold_value);

        image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        timer_ = this->create_wall_timer
        (
            std::chrono::milliseconds(1000),
            std::bind(&ImagePublisher::publish_image, this)
        );
        
        RCLCPP_INFO(this->get_logger(), "Image publisher node initialized");
    }

private:
    void apply_binary_threshold(int threshold_value)
    {
        cv::Mat gray_image;
        cv::cvtColor(cv_image_, gray_image, cv::COLOR_BGR2GRAY);
        
        cv::Mat binary_image;
        cv::threshold(gray_image, binary_image, threshold_value, 255, cv::THRESH_BINARY);

        //Convert back to BGR for publishing
        cv::cvtColor(binary_image, thresholded_image_, cv::COLOR_GRAY2BGR);

        RCLCPP_INFO(this->get_logger(), "Applied binary threshold with value: %d", threshold_value);
        RCLCPP_INFO(this->get_logger(), "White background preserved, colored objects converted to black");
    }

    void publish_image()
    {
        if(thresholded_image_.empty())
        {
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->get_clock()->now();
        header.frame_id = "camera_frame";

        cv_bridge::CvImage cv_bridge_image;
        cv_bridge_image.header = header;
        cv_bridge_image.encoding = sensor_msgs::image_encodings::BGR8;
        cv_bridge_image.image = thresholded_image_;

        auto ros_image = cv_bridge_image.toImageMsg();
        image_publisher_->publish(*ros_image);

        RCLCPP_INFO(this->get_logger(), "Published thresholded image");
    }

    cv::Mat cv_image_;
    cv::Mat thresholded_image_;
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
