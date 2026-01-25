
#include <cmath>                          // needed for calcualting distance
#include "rclcpp/rclcpp.hpp"              // ROS2 C++ API
#include "geometry_msgs/msg/twist.hpp"    // msg to stop each incase of dangerous condition
#include "std_msgs/msg/float32.hpp"       // msg to send the distance value   (used just for logging purpose)
#include "nav_msgs/msg/odometry.hpp"

// for laser scan
#include <limits>
#include <string>
#include "sensor_msgs/msg/laser_scan.hpp"

// for custom msg building
#include "assignment2_rt_msgs/msg/closest_obstacle.hpp"

// for srv to change threshold in real-time
#include "assignment2_rt_msgs/srv/set_threshold.hpp"

// for srv to get average cmd in real-time (of last cmds)
#include <deque>
#include <utility>
#include "assignment2_rt_msgs/srv/get_average_cmd.hpp"

// for srv to set target point
#include "assignment2_rt_msgs/srv/set_target_point.hpp"


// placeholders for std::bind
using std::placeholders::_1;              // Needed for std::bind to connect callbacks to subscribers/srvs/timers
using std::placeholders::_2;      // These mean “the 1st / 2nd ... argument passed to a certain function call.


//helpers
static double yaw_from_quat(double x, double y, double z, double w)
{
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}



class SafetyNode : public rclcpp::Node
{
public:
    SafetyNode()
    : rclcpp::Node("safety_node"),  // Node name: safety node
    have_cmd_(false)              // true, if user cmd(from UI_node) becomes available

    {
        // subscribers

        // Pose subscribers: listen and store the robot's positions
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&SafetyNode::odom_callback, this, _1)
        );

        // Laser scan subscriber: listen and store obstacle distances
        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&SafetyNode::scan_callback, this, _1)
        );


        // UI command subscribers: listen and store user-desired commands from UiNode
        sub_ui_cmd_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/ui_cmd_vel", 10,
            std::bind(&SafetyNode::ui_cmd_callback, this, _1)
        );

        // cmd_vel publisher: publish the cmd_vel
        pub_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
       
        // closest obstacle publisher: publish the closest obstacle
        pub_closest_ = this->create_publisher<assignment2_rt_msgs::msg::ClosestObstacle>(
        "/closest_obstacle", 10
        );

        // distance to target publisher: publish the distance to target
        pub_dist_to_target_ = this->create_publisher<std_msgs::msg::Float32>(
            "/distance_to_target", 10
        );


        // srv : threshold adjuster 
        srv_set_threshold_ = this->create_service<assignment2_rt_msgs::srv::SetThreshold>(
            "/set_threshold",
            std::bind(&SafetyNode::handle_set_threshold, this, _1, _2)
        );

        // srv : average cmd retriever 
        srv_get_avg_ = this->create_service<assignment2_rt_msgs::srv::GetAverageCmd>(
            "/get_avg_cmd_last5",
            std::bind(&SafetyNode::handle_get_avg, this, _1, _2)
        );


        // srv : target point setter 
        srv_set_target_ = this->create_service<assignment2_rt_msgs::srv::SetTargetPoint>(
            "/set_target_point",
            std::bind(&SafetyNode::handle_set_target, this, _1, _2)
        );
        
        // Timer callback: periodic control loop (20 Hz) to check safety and publish commands
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&SafetyNode::tick, this)
        );       // timer callback every 50 ms.

        // RCLCPP_INFO(this->get_logger(), "SafetyNode running: /ui_cmd_vel -> /cmd_vel");
        RCLCPP_INFO(this->get_logger(), "SafetyNode running(threshold = %.3f):Robot Starting pose: x=%.2f y=%.2f yaw=%.2f",
            threshold_, x_, y_, yaw_);
            
    }

private:

    // UI command callbacks 
    void ui_cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        last_cmd_ = *msg;
        have_cmd_ = true;

        new_cmd_received_ = true;   // for event-based safety logs

        // store the last 5 cmds for average calculation (for the srv handling the rqst)
        last5_cmds_.push_back({msg->linear.x, msg->angular.z});
        if (last5_cmds_.size() > 5) {
            last5_cmds_.pop_front();
        }
    }

    void tick()
    {
        if (new_cmd_received_) {
            // allow logging again for the next analyzed command
            unsafe_logged_ = false;
            new_cmd_received_ = false;
        }
        // Must have both scan + odom to make safety decisions
        if (!have_scan_ || !have_odom_) return;

        // log odometry data --- if necessary
        // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        //     "ODOM pose: x=%.2f y=%.2f yaw=%.2f",
        //     x_, y_, yaw_);


        // prep the custom msg
        assignment2_rt_msgs::msg::ClosestObstacle msg;
        msg.distance = std::isfinite(min_range_) ? static_cast<float>(min_range_)
                                : std::numeric_limits<float>::infinity();
        msg.direction = classify_direction(min_angle_);
        msg.threshold = static_cast<float>(threshold_);
        // publish the custom msg about  closest obstacle
        pub_closest_->publish(msg);

        // safety analysis
        const bool unsafe = std::isfinite(min_range_) && (min_range_ < threshold_);

        // Define two operating states :ormal and Rollback
        // Normal state
        if (state_ == State::NORMAL) {

            // forward user cmd to /cmd_vel
            // if safe (min_range >= threshold): forward cmd + update last_safe_pose
            // if unsafe (min_range < threshold):
                // unsafe but escape cmd → allow cmd
                // unsafe and not escape → stop/rollback
            const bool escape_allowed = unsafe && is_escape_command(last_cmd_);

            if (!unsafe) {
                // Update safe pose only when safe
                safe_x_ = x_;
                safe_y_ = y_;
                safe_yaw_ = yaw_;
                safe_pose_valid_ = true;

                // forward user command
                pub_cmd_->publish(last_cmd_);
                
                unsafe_logged_ = false;  // next unsafe event can log
                rollback_complete_logged_ = false;   // for event-based logging

                // publish distance to target
                double dx = x_ - target_x_;
                double dy = y_ - target_y_;
                double d  = std::sqrt(dx*dx + dy*dy);

                std_msgs::msg::Float32 msg;
                msg.data = static_cast<float>(d);
                pub_dist_to_target_->publish(msg);

                return;
            }

            // unsafe condition in NORMAL
            geometry_msgs::msg::Twist stop;

            if (escape_allowed) {
                // IMPORTANT: do NOT update safe pose while unsafe
                pub_cmd_->publish(last_cmd_);

                // Optional: log once per event or throttled
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                       "UNSAFE (d=%.2f<thr=%.2f) but ESCAPE command allowed (%s).",
                       min_range_, threshold_, classify_direction(min_angle_).c_str());
                return;
            }

            if (safe_pose_valid_) {
                state_ = State::ROLLBACK;
                rollback_reached_ = false;

                if (!unsafe_logged_) {

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "SCAN: min_range=%.2f m at angle=%.2f rad (%s)",
                    min_range_, min_angle_,
                    classify_direction(min_angle_).c_str());

                    RCLCPP_WARN(this->get_logger(),
                                "UNSAFE: min_range=%.2f < threshold=%.2f. Entering ROLLBACK.",
                                min_range_, threshold_);


                    unsafe_logged_ = true;
                }
                // reset any rollback log latches if you use them
                // rollback_complete_logged_ = false;
            }

            pub_cmd_->publish(stop);
            return;
        }

        // ROLLBACK state :
        if (state_ == State::ROLLBACK) {
            // publish rollback velocity that drives robot toward last_safe_pose
            // once reached → stop and go back to NORMAL
            
            auto cmd = compute_rollback_cmd();

        // log guarded with the latch variable
        if (rollback_reached_) {
            geometry_msgs::msg::Twist stop;
            pub_cmd_->publish(stop);
            state_ = State::NORMAL;

            if (!rollback_complete_logged_) {

                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "SCAN: min_range=%.2f m at angle=%.2f rad (%s)",
                    min_range_, min_angle_,
                    classify_direction(min_angle_).c_str());

                RCLCPP_INFO(this->get_logger(), "Rollback complete. Returning to NORMAL.");

                rollback_complete_logged_ = true;   // for event-based logging
            }

            rollback_reached_ = false;
            return;
        }

            pub_cmd_->publish(cmd);
            return;
        }   
    }

    // odom callback
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;

        const auto &q = msg->pose.pose.orientation;
        yaw_ = yaw_from_quat(q.x, q.y, q.z, q.w);

        have_odom_ = true;
    }

    // laser scan callback
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
    have_scan_ = true;

    double best = std::numeric_limits<double>::infinity();
    double best_angle = 0.0;

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
        const float r = msg->ranges[i];

        // Ignore invalid readings
        if (!std::isfinite(r) || r <= 0.0f) continue;

        if (r < best) {
        best = r;
        best_angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
        }
    }

    min_range_ = best;
    min_angle_ = best_angle;
    }

    void handle_set_threshold(
        const std::shared_ptr<assignment2_rt_msgs::srv::SetThreshold::Request> req,
        std::shared_ptr<assignment2_rt_msgs::srv::SetThreshold::Response> res)
    {
        if (!std::isfinite(req->threshold) || req->threshold <= 0.0f) {
            res->success = false;
            res->message = "Threshold must be a finite positive value.";
            return;
        }

        threshold_ = req->threshold;
        res->success = true;
        res->message = "Threshold updated to " + std::to_string(threshold_);

        RCLCPP_INFO(this->get_logger(), "Threshold updated via service: %.3f", threshold_);
    }

    void handle_get_avg(
    const std::shared_ptr<assignment2_rt_msgs::srv::GetAverageCmd::Request> /*req*/,
    std::shared_ptr<assignment2_rt_msgs::srv::GetAverageCmd::Response> res)
    {
        const size_t n = last5_cmds_.size();
        res->count = static_cast<uint32_t>(n);

        if (n == 0) {
            res->avg_linear = 0.0f;
            res->avg_angular = 0.0f;
            return;
        }

        double sum_v = 0.0;
        double sum_w = 0.0;

        for (const auto &p : last5_cmds_) {
            sum_v += p.first;
            sum_w += p.second;
        }

        res->avg_linear = static_cast<float>(sum_v / static_cast<double>(n));
        res->avg_angular = static_cast<float>(sum_w / static_cast<double>(n));
    }

    void handle_set_target(
        const std::shared_ptr<assignment2_rt_msgs::srv::SetTargetPoint::Request> req,
        std::shared_ptr<assignment2_rt_msgs::srv::SetTargetPoint::Response> res)
        {
        target_x_ = req->x;
        target_y_ = req->y;

        res->success = true;
        res->message = "Target updated";

        RCLCPP_INFO(this->get_logger(), "Target point updated to (%.2f, %.2f)",
                    target_x_, target_y_);
    }




    // direction identifier
    std::string classify_direction(double angle_rad) const
    {
        // "front" zone: +/- 20 degrees
        const double front = 20.0 * M_PI / 180.0;

        if (std::fabs(angle_rad) <= front) return "front";
        if (angle_rad > 0.0) return "left";
        return "right";
    }

    // clamp helper -1
    static double clamp(double v, double lo, double hi)
    {
        return std::max(lo, std::min(v, hi));
    }
    // clamp helper -2
    static double wrap_to_pi(double a)
    {
        while (a > M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    geometry_msgs::msg::Twist compute_rollback_cmd()
    {
        geometry_msgs::msg::Twist cmd;

        const double ex = safe_x_ - x_;
        const double ey = safe_y_ - y_;
        const double dist = std::sqrt(ex * ex + ey * ey);

        if (dist < dist_tol_) {
            rollback_reached_ = true;
            return cmd; // zeros
        }

        const double goal_yaw = std::atan2(ey, ex);
        const double e_yaw = wrap_to_pi(goal_yaw - yaw_);

        // Rotate-first controller
        if (std::fabs(e_yaw) > yaw_tol_) {
            cmd.linear.x = 0.0;
            cmd.angular.z = clamp(kw_ * e_yaw, -w_max_, w_max_);
            return cmd;
        }

        // Then drive forward to safe pose
        cmd.linear.x = clamp(kv_ * dist, 0.0, v_max_);
        cmd.angular.z = 0.0;
        return cmd;
    }

    //helper-3
    // To prevent deadlocks by assessing new ui-cmd
    bool is_escape_command(const geometry_msgs::msg::Twist &cmd) const
    {
        // If no meaningful command, don't treat it as escape
        const double EPS_V = 1e-3;
        const double EPS_W = 1e-3;

        const double v = cmd.linear.x;
        const double w = cmd.angular.z;

        if (std::fabs(v) < EPS_V && std::fabs(w) < EPS_W) return false;

        // Determine which side the closest obstacle is on
        const std::string dir = classify_direction(min_angle_);

        if (dir == "front") {
            // Obstacle ahead: escaping means moving backward
            return (v < -EPS_V);
        }
        if (dir == "left") {
            // Obstacle to the left: escaping means turning right (negative yaw rate)
            return (w < -EPS_W);
        }
        if (dir == "right") {
            // Obstacle to the right: escaping means turning left (positive yaw rate)
            return (w > EPS_W);
        }

        // Fallback: if unknown direction, allow only backward
        return (v < -EPS_V);
    }


    //for event based logging (to prevent flooding the terminal)
    bool unsafe_logged_{false};
    bool new_cmd_received_{false};
    bool rollback_complete_logged_{false};

    
    // state + last safe pose variables
    enum class State { NORMAL, ROLLBACK };
    State state_{State::NORMAL};

    double safe_x_{0.0}, safe_y_{0.0}, safe_yaw_{0.0};
    bool safe_pose_valid_{false};
    bool rollback_reached_{false};

    // rollback tuning (defaults)
    double kv_{0.8};          // how aggressively we drive back
    double kw_{1.8};          // how aggressively we rotate
    double v_max_{0.4};       // cap linear speed during rollback
    double w_max_{1.2};       // cap angular speed during rollback
    double dist_tol_{0.10};   // position tolerance to consider "returned"
    double yaw_tol_{0.25};    // rad tolerance for rotate-first

    // srv variables 
    rclcpp::Service<assignment2_rt_msgs::srv::GetAverageCmd>::SharedPtr srv_get_avg_;
    std::deque<std::pair<double,double>> last5_cmds_;   // (v, w)

    rclcpp::Service<assignment2_rt_msgs::srv::SetThreshold>::SharedPtr srv_set_threshold_;

    rclcpp::Service<assignment2_rt_msgs::srv::SetTargetPoint>::SharedPtr srv_set_target_;
    
    // publisher variables 
    rclcpp::Publisher<assignment2_rt_msgs::msg::ClosestObstacle>::SharedPtr pub_closest_;
    double threshold_{0.6};   // default for now (Step 4 will make it adjustable)


    // laser scan subscriber variables 
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    double min_range_{std::numeric_limits<double>::infinity()};
    double min_angle_{0.0};
    bool have_scan_{false};

    // odom subscriber variables 
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    double x_{0.0}, y_{0.0}, yaw_{0.0};
    bool have_odom_{false};

    
    // Target point (default pt)
    double target_x_{10.0};
    double target_y_{10.0};

    // Publisher for distance to target
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_dist_to_target_;


    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_ui_cmd_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
    rclcpp::TimerBase::SharedPtr timer_;

    geometry_msgs::msg::Twist last_cmd_;
    bool have_cmd_;
    // ********

};

// Instantiate safety_node and let the callback functions run
int main(int argc, char * * argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SafetyNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}