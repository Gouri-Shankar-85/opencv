#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>
#include<opencv2/imgproc.hpp>

class ImagePublisher : public rclcpp::Node
{
public:
    ImagePublisher(): Node("edge_detection")
    {
        this->declare_parameter<std::string>("image_path", "");
        this->declare_parameter<double>("canny_low_threshold", 50.0);
        this->declare_parameter<double>("canny_high_threshold", 150.0);
        this->declare_parameter<int>("hue_lower", 0);
        this->declare_parameter<int>("hue_upper", 10); 
        this->declare_parameter<int>("sat_lower", 120);
        this->declare_parameter<int>("sat_upper", 255);
        this->declare_parameter<int>("val_lower", 120);
        this->declare_parameter<int>("val_upper", 255);

        std::string image_path;
        int hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper;
        double canny_low_threshold, canny_high_threshold;

        this->get_parameter("image_path", image_path);
        this->get_parameter("canny_low_threshold", canny_low_threshold);        
        this->get_parameter("canny_high_threshold", canny_high_threshold);
        this->get_parameter("hue_lower", hue_lower);
        this->get_parameter("hue_upper", hue_upper);
        this->get_parameter("sat_lower", sat_lower);
        this->get_parameter("sat_upper", sat_upper);
        this->get_parameter("val_lower", val_lower);
        this->get_parameter("val_upper", val_upper);


        if(image_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter");
            return;
        }

        cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

        if(cv_image_.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load image at path: %s", image_path.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully loaded image at path: %s", image_path.c_str());
        RCLCPP_INFO(this->get_logger(), "Image size: %dx%d", cv_image_.cols, cv_image_.rows);

        apply_green_detection_with_canny(hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper, canny_low_threshold, canny_high_threshold);

        image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        timer_ = this->create_wall_timer
        (
            std::chrono::milliseconds(1000),
            std::bind(&ImagePublisher::publish_image, this)
        );

        RCLCPP_INFO(this->get_logger(), "Image Publisher node initialized");
    }

private:
    void apply_green_detection_with_canny(int hue_lower, int hue_upper, int sat_lower, int sat_upper, int val_lower, int val_upper, double canny_low_threshold, double canny_high_threshold)
    {
        cv::Mat hsv_image;
        cv::cvtColor(cv_image_, hsv_image, cv::COLOR_BGR2HSV);

        cv::Scalar range1(hue_lower, sat_lower, val_lower);
        cv::Scalar range2(hue_upper, sat_upper, val_upper);

        cv::Mat green_mask;
        cv::inRange(hsv_image, range1, range2, green_mask);

        cv::Mat edges;
        cv::Canny(green_mask, edges, canny_low_threshold, canny_high_threshold);

        // cv::cvtColor(edges, processed_image_, cv::COLOR_GRAY2BGR);

        processed_image_ = cv_image_.clone();

        processed_image_.setTo(cv::Scalar(0, 0, 0), edges > 0); //give border

        RCLCPP_INFO(this->get_logger(), "Applied green detection with Canny thresholds: %.1f, %.1f", canny_low_threshold, canny_high_threshold);
    }

    void publish_image()
    {
        if(processed_image_.empty())
        {
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->get_clock()->now();
        header.frame_id = "camera_frame";

        cv_bridge::CvImage cv_bridge_image;
        cv_bridge_image.header = header;
        cv_bridge_image.encoding = sensor_msgs::image_encodings::BGR8;
        cv_bridge_image.image = processed_image_;

        auto ros_image = cv_bridge_image.toImageMsg();
        image_publisher_->publish(*ros_image);

        RCLCPP_INFO(this->get_logger(), "Published green edge detected image");

    }

    cv::Mat cv_image_;
    cv::Mat processed_image_;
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