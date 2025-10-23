#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>
#include<opencv2/imgproc.hpp>

class ImagePublisher : public rclcpp::Node
{
public:
    ImagePublisher() : Node("image_sharpen")
    {
        this->declare_parameter<std::string>("image_path", "");
        this->declare_parameter<double>("sharpen_strength", 1.0);

        std::string image_path;
        double sharpen_strength;

        this->get_parameter("image_path", image_path);
        this->get_parameter("sharpen_strength", sharpen_strength);

        if(image_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter");
            return;
        }

        cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

        if(cv_image_.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed o load image path at: %s", image_path.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully loaded image: %s", image_path.c_str());
        RCLCPP_INFO(this->get_logger(), "Image size: %dx%d", cv_image_.cols, cv_image_.rows);

        apply_sharpening_filter(cv_image_, sharpen_strength);

        image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        timer_ = this->create_wall_timer
        (
            std::chrono::milliseconds(1000),
            std::bind(&ImagePublisher::publish_image, this)
        );

        RCLCPP_INFO(this->get_logger(), "Image publisher node initialized with sharpening filter");
    }

private:
    void apply_sharpening_filter(const cv::Mat& input_image, double strength)
    {
        // cv::Mat blurred;
        // cv::GaussianBlur(input_image, blurred, cv::Size(0,0), 2.0);
        // cv::addWeighted(input_image, 1.0 + strength, blurred, -strength, 0, cv_image_);
        
        // cv::Mat kernel = (cv::Mat_<float>(3,3) <<
        //                   -1*strength, -1*strength, -1*strength,
        //                   -1*strength, 1+8*strength, -1*strength,
        //                   -1*strength, -1*strength, -1*strength);

        // cv::filter2D(input_image, cv_image_, -1, kernel);

        cv::Mat laplacian;
        cv::Laplacian(input_image, laplacian, CV_16S, 3);
        cv::Mat abs_laplacian;
        cv::convertScaleAbs(laplacian, abs_laplacian);
        cv::addWeighted(input_image, 1.0, abs_laplacian, strength, 0, cv_image_);

        RCLCPP_INFO(this->get_logger(), "Applied sharpening filter with strength: %.2f", strength);                    
    }

    void publish_image()
    {
        if(cv_image_.empty())
        {
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->get_clock()->now();
        header.frame_id = "camera_frame";

        cv_bridge::CvImage cv_bridge_image;
        cv_bridge_image.header = header;
        cv_bridge_image.encoding = sensor_msgs::image_encodings::BGR8;
        cv_bridge_image.image = cv_image_;
        
        auto ros_image = cv_bridge_image.toImageMsg();
        image_publisher_->publish(*ros_image);

        RCLCPP_INFO(this->get_logger(), "Published sharpened image at time: %d.%d", header.stamp.sec, header.stamp.nanosec);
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
