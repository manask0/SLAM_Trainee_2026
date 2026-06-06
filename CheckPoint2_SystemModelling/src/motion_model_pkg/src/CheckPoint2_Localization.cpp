#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <cmath>

using std::placeholders::_1; // this _1 is used when we dont have the arguement, but can supply it later.



class LocalizationNode : public rclcpp::Node
{
public:
    LocalizationNode() : Node("localization_node")
    {
        wheel_sub_ = create_subscription<std_msgs::msg::Float32>(
            "/wheel_speed_avg", 10,
            std::bind(&LocalizationNode::wheelCallback, this, _1));

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", 10,
            std::bind(&LocalizationNode::imuCallback, this, _1));

        pose_pub_ = create_publisher<visualization_msgs::msg::Marker>(
            "/slam/predicted_pose", 10);


    }

private:

    
    double x_     = 0.0;   // metres
    double y_     = 0.0;   // metres
    double theta_ = 0.0;   // radians

    
    double omega_     = 0.0;   // yaw rate [rad/s]

    
    rclcpp::Time last_time_;
    bool first_msg_ = true;

    // ── ROS handles ───────────────────────────────────────────────────────
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr wheel_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr  imu_sub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pose_pub_;


   
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        omega_     = msg->angular_velocity.z;
    }


    
    void wheelCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {

        
        rclcpp::Time now = this->get_clock()->now();
        if (first_msg_) {
            last_time_ = now;
            first_msg_ = false;
            return;
        }
        double dt = (now - last_time_).seconds();
        last_time_ = now;

        

        double v = 2 * 3.14 * 0.2525*(msg->data)/60;
        
        x_     += v * std::cos(theta_) * dt;
        y_     += v * std::sin(theta_) * dt;
        theta_ += omega_ * dt;

        // Keep theta in [-pi, pi]
        theta_ = std::atan2(std::sin(theta_), std::cos(theta_));

        
        pose_pub_->publish(makeArrow(x_, y_, theta_, now));

        RCLCPP_INFO(get_logger(),
            "x=%.2f  y=%.2f  theta=%.3f  v=%.2f  omega=%.3f",
            x_, y_, theta_, v, omega_);
    }



    visualization_msgs::msg::Marker
    makeArrow(double x, double y, double theta, const rclcpp::Time & stamp)
    {
        visualization_msgs::msg::Marker m;

        m.header.frame_id = "map";
        m.header.stamp    = stamp;
        m.ns              = "predicted_pose";
        m.id              = 0;
        m.type            = visualization_msgs::msg::Marker::ARROW;
        m.action          = visualization_msgs::msg::Marker::ADD;


        m.scale.x = 1.0;   // arrow length
        m.scale.y = 0.2;   // shaft width
        m.scale.z = 0.2;   // head width

        m.color.r = 1.0f;
        m.color.g = 0.4f;
        m.color.b = 0.0f;
        m.color.a = 1.0f;


        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.position.z = 0.0;

 
        m.pose.orientation.x = 0.0;
        m.pose.orientation.y = 0.0;
        m.pose.orientation.z = std::sin(theta / 2.0);
        m.pose.orientation.w = std::cos(theta / 2.0);

        return m;
    }

};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}