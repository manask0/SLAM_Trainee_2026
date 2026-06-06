#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <vector>
#include <cmath>
 
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include "data_association.hpp"
class EKFNode : public rclcpp::Node{
    public:
        EKFNode():Node("ekf_node") {
        wheel_speed_mps_=0.0;
        omega_=0.0;
        initialised_=false;
        map_received_=false;
        
            state_ = Eigen::Vector3d::Zero();
            P_ = Eigen::Matrix3d::Identity() * 0.1;
            // Initial pose uncertainty
            // Process covariance matrix (variance for diagonal rows)
            // x, y, theta
            Q_ = Eigen::Matrix3d::Zero();
            Q_(0,0) = 0.05 * 0.05;
            Q_(1,1) = 0.05 * 0.05;   
            Q_(2,2) = 0.02 * 0.02;

            // Sensor noise (range, bearing)
            R_ = Eigen::Matrix2d::Zero();
            R_(0,0) = 0.5 * 0.5;
            R_(1,1) = (5.0 * M_PI / 180.0) * (5.0 * M_PI / 180.0);
            

            imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu", 10,
            std::bind(&EKFNode::imuCallback, this, std::placeholders::_1));
 
            wheel_sub_ = this->create_subscription<std_msgs::msg::Float64>(
            "/wheel_speed_avg", 10,
            std::bind(&EKFNode::wheelSpeedCallback, this, std::placeholders::_1));
 
            map_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
            "/ground_truth_cones", 10,
            std::bind(&EKFNode::mapCallback, this, std::placeholders::_1));

            pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>(
            "/ekf_pose", 10);



        }
    private :
    void mapCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
    {
        if (map_received_) return;
 
        map_landmarks_.clear();
        for (const auto& marker : msg->markers) {
            map_landmarks_.push_back({
                marker.pose.position.x,
                marker.pose.position.y
            });
        }
        map_received_ = true;

    }
    void wheelSpeedCallback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        wheel_speed_mps_ = msg->data * (2.0*M_PI/60.0) * 0.2525; // 0.2525m is radius
    }
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        omega_ = msg->angular_velocity.z;
        rclcpp::Time now = msg->header.stamp;
        if (!initialised_) {
            last_time_   = now;
            initialised_ = true;
            return;
        }
        double dt = (now - last_time_).seconds();
        last_time_ = now;
        predict(wheel_speed_mps_, omega_, dt);
        if (map_received_) measurementUpdate();
        publishPose();
    }
    void predict(double v, double omega, double dt)
    {
        double th = state_(2);
        state_(0) += v * std::cos(th) * dt; //x
        state_(1) += v * std::sin(th) * dt; //y
        state_(2) += omega * dt; // theta
        state_(2)  = std::atan2(std::sin(state_(2)), std::cos(state_(2))); //wraps theta between -pi and pi
 
        // Motion model Jacobian
        //  [ 1,  0,  -vsin(theta)dt ]
        //  [ 0,  1,   vcos(theta)dt ]
        //  [ 0,  0,       1        ]
        Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
        F(0,2) = -v * std::sin(th) * dt;
        F(1,2) =  v * std::cos(th) * dt;

        P_ = F * P_ * F.transpose() + Q_;
    }

    void measurementUpdate()
    {
        double X  = state_(0);
        double Y  = state_(1);
        double th = state_(2);
        std::vector<Eigen::Vector2d> observed_map_frame;
        std::vector<Eigen::Vector2d> observed_robot_frame;
        for (int i = 0; i < map_landmarks_.size(); i++) {
        double dx_map = map_landmarks_[i](0)-X;
        double dy_map = map_landmarks_[i](1)-Y;

        observed_map_frame.push_back({map_landmarks_[i](0), map_landmarks_[i](1)});
        double dx_rob =  dx_map * std::cos(th) + dy_map * std::sin(th);
        double dy_rob = -dx_map * std::sin(th) + dy_map * std::cos(th);
        observed_robot_frame.push_back({dx_rob, dy_rob});
        }

        std::vector<int> associations = associateConesProbabilistic(
            map_landmarks_,
            observed_map_frame,
            1.5, //Sigma for assoc
            0.1 //min likelihood for data assoc
        );
        for (int i = 0; i < associations.size(); ++i)
        {
            int j = associations[i];
            if (j < 0) continue;

            double lx = map_landmarks_[j](0);
            double ly = map_landmarks_[j](1);
 
            double dx = lx - X;
            double dy = ly - Y;
            double q  = dx*dx + dy*dy;
            double sq = std::sqrt(q);
 
            // Expected measurement
            Eigen::Vector2d h;
            h(0) = sq;
            h(1) = std::atan2(dy, dx) - th;
 
            // Actual measurement
            const Eigen::Vector2d& obs = observed_robot_frame[i];
            Eigen::Vector2d z;
            z(0) = obs.norm();
            z(1) = std::atan2(obs(1), obs(0));
 
            // Innovation and wrap bearing between -pi and pi
            Eigen::Vector2d y = z - h;
            y(1) = std::atan2(std::sin(y(1)), std::cos(y(1)));
 
            // Jacobian H

            Eigen::Matrix<double, 2, 3> H;
            H << -1*dx/sq,  -1*dy/sq,   0.0,
                   dy/q,    -1*dx/q,     -1.0;
 
            // Innovation covariance S (2×2)
            Eigen::Matrix2d S = H * P_ * H.transpose() + R_;
 
            // Kalman gain K (3×2)
            Eigen::Matrix<double, 3, 2> K = P_ * H.transpose() * S.inverse();
 
            // State update and wrap theta
            state_ += K * y;
            state_(2) = std::atan2(std::sin(state_(2)), std::cos(state_(2)));
 
            P_ = (Eigen::Matrix3d::Identity() - K * H) * P_;
 
            // Refresh for next cone in same update step
            X  = state_(0);
            Y  = state_(1);
            th = state_(2);
        }

    }

    void publishPose()
    {
        geometry_msgs::msg::Pose msg;
        msg.position.x = state_(0);
        msg.position.y = state_(1);
        msg.position.z = 0.0;

        double yaw = state_(2);
        msg.orientation.z = std::sin(yaw / 2.0);
        msg.orientation.w = std::cos(yaw / 2.0);

        pose_pub_->publish(msg);
}
 
    Eigen::Vector3d state_;
    Eigen::Matrix3d P_, Q_;
    Eigen::Matrix2d R_;
    double wheel_speed_mps_;
    double omega_;
    rclcpp::Time last_time_;
    bool initialised_;
    std::vector<Eigen::Vector2d> map_landmarks_;
    bool map_received_;
    
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr                      imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr                     wheel_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr       map_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EKFNode>());
    rclcpp::shutdown();
    return 0;
}
