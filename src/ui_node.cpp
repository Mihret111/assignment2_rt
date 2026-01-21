#include <iostream>
#include <string>
#include <chrono>
#include <thread>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "util.h"

class UiNode : public rclcpp::Node
{
public:
    UiNode()
    : rclcpp::Node("ui_node"),
      command_duration_(1.0)
    {
        // Single robot in Gazebo: publish user intention here
        pub_ui_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/ui_cmd_vel", 10);

        RCLCPP_INFO(this->get_logger(),
                    "UI Node started. Publishing user commands to /ui_cmd_vel for %.1f s each.",
                    command_duration_);
    }

    void run()
    {
        while (rclcpp::ok())
        {
            std::cout << "\n======================================\n";
            std::cout << "      🤖 Gazebo Robot Command UI\n";
            std::cout << "======================================\n";
            std::cout << "Type velocities. Each command runs for " << command_duration_ << " s.\n";
            std::cout << "Type 'q' anytime when asked for velocity to quit.\n";

            double linear_vel = InquirelinearVelocity();
            if (!rclcpp::ok()) break;

            double angular_vel = InquireangularVelocity();
            if (!rclcpp::ok()) break;

            std::cout << "\n\t\t✨ Command received!\n\n";
            RCLCPP_INFO(this->get_logger(),
                        "UI Node: v=%.2f, w=%.2f for %.1f s",
                        linear_vel, angular_vel, command_duration_);

            send_vel_cmd(linear_vel, angular_vel, command_duration_);
        }
    }

private:
    double InquirelinearVelocity()
    {
        while (rclcpp::ok()) {
            std::string s;
            std::cout << "\n======================================\n";
            std::cout << "        🚀 Linear Velocity Input\n";
            std::cout << "======================================\n";
            std::cout << "Enter linear velocity v (m/s)\n";
            std::cout << "  ➤ Positive = forward\n";
            std::cout << "  ➤ Negative = backward\n";
            std::cout << "  ➤ Enter 'q' to quit\n";
            std::cout << "Linear velocity: ";
            std::cin >> s;

            if (!std::cin.good()) {
                std::cout << "\n\t\tInput error. Exiting.\n";
                rclcpp::shutdown();
                return 0.0;
            }

            if (s == "q" || s == "Q") {
                std::cout << "\n\t\tQuitting...\n";
                rclcpp::shutdown();
                return 0.0;
            }

            if (!isNumber(s)) {
                std::cout << "\n\t\tInvalid number. Try again.\n";
                continue;
            }

            return std::stod(s);
        }
        return 0.0;
    }

    double InquireangularVelocity()
    {
        while (rclcpp::ok()) {
            std::string s;
            std::cout << "\n======================================\n";
            std::cout << "        🔁 Angular Velocity Input\n";
            std::cout << "======================================\n";
            std::cout << "Enter angular velocity w (rad/s)\n";
            std::cout << "  ➤ Positive = left\n";
            std::cout << "  ➤ Negative = right\n";
            std::cout << "  ➤ Enter 'q' to quit\n";
            std::cout << "Angular velocity: ";
            std::cin >> s;

            if (!std::cin.good()) {
                std::cout << "\n\t\tInput error. Exiting.\n";
                rclcpp::shutdown();
                return 0.0;
            }

            if (s == "q" || s == "Q") {
                std::cout << "\n\t\tQuitting...\n";
                rclcpp::shutdown();
                return 0.0;
            }

            if (!isNumber(s)) {
                std::cout << "\n\t\tInvalid number. Try again.\n";
                continue;
            }

            return std::stod(s);
        }
        return 0.0;
    }

    void send_vel_cmd(double linear_vel, double angular_vel, double duration_seconds)
    {
        geometry_msgs::msg::Twist cmd_msg;
        cmd_msg.linear.x  = linear_vel;
        cmd_msg.angular.z = angular_vel;

        auto start = std::chrono::steady_clock::now();

        while (rclcpp::ok()) {
            auto now = std::chrono::steady_clock::now();
            std::chrono::duration<double> elapsed = now - start;
            if (elapsed.count() >= duration_seconds) break;

            pub_ui_cmd_->publish(cmd_msg);

            // 10 Hz publish rate (0.1s). Your old code used 200ms = 5Hz.
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        // stop command after duration
        cmd_msg.linear.x = 0.0;
        cmd_msg.angular.z = 0.0;
        pub_ui_cmd_->publish(cmd_msg);

        RCLCPP_INFO(this->get_logger(), "Command finished. Published stop to /ui_cmd_vel.");
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_ui_cmd_;
    double command_duration_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UiNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
