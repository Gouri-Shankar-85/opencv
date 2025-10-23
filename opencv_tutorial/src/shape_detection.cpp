#include<rclcpp/rclcpp.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<cv_bridge/cv_bridge.h>
#include<opencv2/opencv.hpp>
#include<opencv2/imgcodecs.hpp>
#include<opencv2/imgproc.hpp>

class ShapeDetector : public rclcpp::Node
{
public:
    ShapeDetector(): Node("shape_detection")
    {
        this->declare_parameter<std::string>("image_path","");            
        this->declare_parameter<int>("hue_lower",35);
        this->declare_parameter<int>("hue_upper",85);
        this->declare_parameter<int>("sat_lower",50);
        this->declare_parameter<int>("sat_upper",255);
        this->declare_parameter<int>("val_lower",50);
        this->declare_parameter<int>("val_upper",255);
        this->declare_parameter<double>("min_area",500.0);  
        
        std::string image_path;
        int hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper;
        double min_area;

        this->get_parameter("image_path",image_path);
        this->get_parameter("hue_lower",hue_lower);
        this->get_parameter("hue_upper",hue_upper);
        this->get_parameter("sat_lower",sat_lower);
        this->get_parameter("sat_upper",sat_upper);
        this->get_parameter("val_lower",val_lower);
        this->get_parameter("val_upper",val_upper);
        this->get_parameter("min_area",min_area);

        if(image_path.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Image path parameter is empty. Please set the 'image_path' parameter");
            return;
        }

        cv_image_ = cv::imread(image_path, cv::IMREAD_COLOR);

        if(cv_image_.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load image_path at: %s", image_path.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully loaded image at path: %s", image_path.c_str());
        RCLCPP_INFO(this->get_logger(), "Image size is: %dx%d", cv_image_.cols, cv_image_.rows);

        detect_shapes(hue_lower, hue_upper, sat_lower, sat_upper, val_lower, val_upper, min_area);

        image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        timer_ = this->create_wall_timer
        (
            std::chrono::milliseconds(1000),
            std::bind(&ShapeDetector::publish_image, this)
        );

        RCLCPP_INFO(this->get_logger(), "Shape Detection node is initialized");
    }

private:
    void detect_shapes(int hue_lower, int hue_upper, int sat_lower, int sat_upper, int val_lower, int val_upper, double min_area)
    {
        processed_image_ = cv_image_.clone();

        //Step 1: Image Processing
        cv::Mat hsv_image, gray_image, blurred_image;
        cv::cvtColor(cv_image_, hsv_image, cv::COLOR_BGR2HSV);

        //Color Filtering
        cv::Scalar range1(hue_lower, sat_lower, val_lower);
        cv::Scalar range2(hue_upper, sat_upper, val_upper);
        cv::Mat color_mask;
        cv::inRange(hsv_image, range1, range2, color_mask);

        //Convert to grayscale for further processing
        cv::cvtColor(cv_image_, gray_image, cv::COLOR_BGR2GRAY);

        //Apply mask to grayscale image
        cv::Mat masked_gray;
        gray_image.copyTo(masked_gray, color_mask);

        //Noise reduction
        cv::GaussianBlur(masked_gray, blurred_image,cv::Size(5, 5), 1.5);

        //Step 2: Edge Detection
        cv::Mat edges;
        cv::Canny(blurred_image, edges, 50, 150);

        //Step 3: Contour Detection
        std::vector<std::vector<cv::Point>> contours;        
        std::vector<cv::Vec4i> heirarchy;
        cv::findContours(edges, contours, heirarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        RCLCPP_INFO(this->get_logger(), "Found %zu contours", contours.size());

        int shape_count = 0;

        //Step 4: Contour Analysis and Shape Classification
        for(size_t i=0; i < contours.size(); i++)
        {
            double area = cv::contourArea(contours[i]);

            //Filter by minimum area
            if(area < min_area)
                continue;
            
            //Step 5: Shape Approximation
            std::vector<cv::Point> approx;
            double epsilon = 0.02 * cv::arcLength(contours[i], true);
            cv::approxPolyDP(contours[i], approx, epsilon, true);

            //Step 6: Shape Classification
            std::string shape = classify_shape(approx, contours[i]);

            if(!shape.empty())
            {
                shape_count++;

                //Drwa contour
                cv::drawContours(processed_image_, contours, static_cast<int>(i), cv::Scalar(0, 255, 0), 2);

                //Get centroid for text placement
                cv::Moments M = cv::moments(contours[i]);
                if(M.m00 != 0)
                {
                    cv::Point2f centroid(M.m10/M.m00, M.m01/M.m00);

                    //Draw Shape Label
                    cv::putText(
                        processed_image_, shape,
                        cv::Point(static_cast<int>(centroid.x-20), static_cast<int>(centroid.y+5)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0 ,0), 2);

                    RCLCPP_INFO(this->get_logger(), "Detected %s with area: %.2f at (%.1f, %.1f)", 
                               shape.c_str(), area, centroid.x, centroid.y);
                }
            }
        }

        RCLCPP_INFO(this->get_logger(), "Total shapes detected: %d", shape_count);
    }

    std::string classify_shape(const std::vector<cv::Point>& approx, const std::vector<cv::Point>& contour)
    {
        int vertices = approx.size();
        
        if(vertices == 3)
        {
            return "Triangle";
        }
        else if(vertices == 4)
        {
            // More robust square vs rectangle detection
            // Method 1: Check side lengths of the approximated quadrilateral
            std::vector<double> side_lengths;
            for(size_t i = 0; i < 4; i++)
            {
                cv::Point p1 = approx[i];
                cv::Point p2 = approx[(i + 1) % 4];
                double length = cv::norm(p1 - p2);
                side_lengths.push_back(length);
            }
            
            // Check if all sides are approximately equal (square)
            double max_side = *std::max_element(side_lengths.begin(), side_lengths.end());
            double min_side = *std::min_element(side_lengths.begin(), side_lengths.end());
            double side_ratio = min_side / max_side;
            
            // Also check bounding rectangle aspect ratio as secondary validation
            cv::Rect bounding_rect = cv::boundingRect(approx);
            double aspect_ratio = static_cast<double>(std::min(bounding_rect.width, bounding_rect.height)) / 
                                 static_cast<double>(std::max(bounding_rect.width, bounding_rect.height));
            
            // Square: sides should be nearly equal AND aspect ratio should be close to 1
            if(side_ratio > 0.85 && aspect_ratio > 0.85)
            {
                return "Square";
            }
            else
            {
                return "Rectangle";
            }
        }
        else if(vertices == 5)
        {
            return "Pentagon";
        }
        else if(vertices > 6)
        {
            // Check if it's a circle using area and perimeter ratio
            double area = cv::contourArea(contour);
            double perimeter = cv::arcLength(contour, true);
            double circularity = 4 * CV_PI * area / (perimeter * perimeter);
            
            if(circularity > 0.7)
            {
                return "Circle";
            }
            else
            {
                return "Polygon";
            }
        }
        
        return ""; // Unknown shape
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

        RCLCPP_INFO(this->get_logger(), "Published shape detected image");
    }


        cv::Mat cv_image_;
        cv::Mat processed_image_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ShapeDetector>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}