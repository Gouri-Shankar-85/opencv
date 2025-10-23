#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>
#include<opencv2/imgproc.hpp>

class ImagePublisher : public rclcpp::Node
{
public:
    ImagePublisher() : Node("red_color_detection")
    {
        this->declare_parameter<std::string>("image_path", "");
        this->declare_parameter<int>("hue_lower", 0);
        this->declare_parameter<int>("hue_upper", 10); 
        this->declare_parameter<int>("sat_lower", 120);
        this->declare_parameter<int>("sat_upper", 255);
        this->declare_parameter<int>("val_lower", 120);
        this->declare_parameter<int>("val_upper", 255);

        std::string image_path;
        int hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper;
        
        this->get_parameter("image_path", image_path);
        this->get_parameter("hue_lower", hue_lower);
        this->get_parameter("hue_upper", hue_upper);
        this->get_parameter("sat_lower", sat_lower);
        this->get_parameter("sat_upper", sat_upper);
        this->get_parameter("val_lower", val_lower);
        this->get_parameter("val_upper", val_upper);

        if(image_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter!");
            return;
        }

        cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

        if(cv_image_.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load image path at: %s", image_path.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully loaded image at: %s", image_path.c_str());
        RCLCPP_INFO(this->get_logger(), "Image size : %dx%d", cv_image_.cols, cv_image_.rows);

        apply_red_color_detection(hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper);

        image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        timer_ = this->create_wall_timer
        (
            std::chrono::milliseconds(1000),
            std::bind(&ImagePublisher::publish_image, this)
        );

        RCLCPP_INFO(this->get_logger(), "Red color detection node initialized");    
    }

private:
    void apply_red_color_detection(int hue_lower, int hue_upper, int sat_lower, int sat_upper, int val_lower, int val_upper)
    {
        //convert BGR TO HSV
        cv::Mat hsv_image;
        cv::cvtColor(cv_image_, hsv_image, cv::COLOR_BGR2HSV);

        //Define HSV range for red color
        cv::Scalar lower_red1(hue_lower, sat_lower, val_lower);
        cv::Scalar upper_red1(hue_upper, sat_upper, val_upper);

        //Create mask for lower range of red
        cv::Mat mask1;
        cv::inRange(hsv_image, lower_red1, upper_red1, mask1);

        cv::Scalar lower_red2(170, sat_lower, val_lower);
        cv::Scalar upper_red2(180, sat_upper, val_upper);

        cv::Mat mask2;
        cv::inRange(hsv_image, lower_red2, upper_red2, mask2);

        //combine both masks
        cv::Mat red_mask;
        cv::bitwise_or(mask1, mask2, red_mask);

        cv::Mat result;
        cv::bitwise_and(cv_image_, cv_image_, result, red_mask);

        red_detected_image_ = cv_image_.clone();
        red_detected_image_.setTo(cv::Scalar(255, 255, 255), ~red_mask);

        RCLCPP_INFO(this->get_logger(), "Applied red color detection using inRange function");
        RCLCPP_INFO(this->get_logger(), "HSV Range - H: [%d-%d, 170-180], S: [%d-%d], V: [%d-%d]", 
                   hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper);
    }

    void publish_image()
    {
        if(red_detected_image_.empty())
        {
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->get_clock()->now();
        header.frame_id = "cupper_frame";

        cv_bridge::CvImage cv_bridge_image;
        cv_bridge_image.header = header;
        cv_bridge_image.encoding = sensor_msgs::image_encodings::BGR8;
        cv_bridge_image.image = red_detected_image_;

        auto ros_image = cv_bridge_image.toImageMsg();
        image_publisher_->publish(*ros_image);

        RCLCPP_INFO(this->get_logger(), "Publisher red color detected image");
    }

    cv::Mat cv_image_;
    cv::Mat red_detected_image_;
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