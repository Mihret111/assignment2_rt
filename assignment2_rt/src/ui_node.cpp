#include <iostream>
#include <string>
#include <chrono>
#include <thread>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "util.h"

// Service messages , clients for ui-node
#include "assignment2_rt_msgs/srv/set_threshold.hpp"
#include "assignment2_rt_msgs/srv/get_average_cmd.hpp"

// return value used to signal "go back to main menu"
constexpr double BACK_TO_MENU = std::numeric_limits<double>::quiet_NaN();


class UiNode : public rclcpp::Node
{
public:
    UiNode()
    : rclcpp::Node("ui_node"),
    command_duration_(1.0)
    // command_duration_(5.0)
    {
        // Single robot in Gazebo: publish user intention here
        pub_ui_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/ui_cmd_vel", 10);

        // Service clients
        client_set_thr_ = this->create_client<assignment2_rt_msgs::srv::SetThreshold>("/set_threshold");
        client_get_avg_ = this->create_client<assignment2_rt_msgs::srv::GetAverageCmd>("/get_avg_cmd_last5");
    }

    void run()
    {
        while (rclcpp::ok())
        {
            std::cout << "\n\t\t======================================\n";
            std::cout << "\t\t      🤖 Gazebo Robot Sim - UI\n";
            std::cout << "\t\t======================================\n";
            std::cout << "\n\t\tChoose an action:\n";
            std::cout << "\t\t  m  -> Move robot for " << command_duration_ << "s\n";
            std::cout << "\t\t  t  -> Set safety threshold\n";
            std::cout << "\t\t  a  -> Get average of last 5 user cmds\n";
            std::cout << "\t\t  q  -> Quit\n";
            std::cout << "\t\t--------------------------------------\n";
            std::cout << "Your choice: ";

            std::string choice;
            std::cin >> choice;

            if (!std::cin.good()) {
                std::cout << "\n\t\tInput error. Exiting.\n";
                break;
            }

            if (choice == "q" || choice == "Q") {
                std::cout << "\n\t\tQuitting...\n";
                break;
            }

            if (choice == "m" || choice == "M") {
                motion_mode_loop();
                continue;
            }

            if (choice == "t" || choice == "T") {
                handle_set_threshold_ui();
                continue;
            }

            if (choice == "a" || choice == "A") {
                handle_get_avg_ui();
                continue;
            }

            std::cout << "\n\t\tUnknown choice. Try again.\n";
        }
    }

private:
    double InquirelinearVelocity()
    {
        while (rclcpp::ok()) {
            std::string s;            
            std::cout << "\n ➤ Positive = forward, Negative = backward\n";
            std::cout << " 🚀Enter linear velocity (m/s): ";
            std::cin >> s;

            if (!std::cin.good()) {
                std::cout << "\n\t\tInput error. Exiting.\n";
                rclcpp::shutdown();
                return 0.0;
            }
            if (s == "b" || s == "B") {
                std::cout << "\n\t\t↩ Returning to main menu.\n";
                return BACK_TO_MENU;
            }

            if (s == "q" || s == "Q") {
                std::cout << "\n\t\tQuitting...\n";
                rclcpp::shutdown();
                return 0.0;
            }


            if (!isNumber(s)) {
                std::cout << "\n\t\tInvalid input. Try again.\n";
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
            std::cout << "\n ➤ Positive = CCW, Negative = CW\n";
            std::cout << " 🔁Enter angular velocity (rad/s): ";
            std::cin >> s;

            if (!std::cin.good()) {
                std::cout << "\n\t\tInput error. Exiting.\n";
                rclcpp::shutdown();
                return 0.0;
            }

            if (s == "b" || s == "B") {
                std::cout << "\n\t\t↩ Returning to main menu.\n";
                return BACK_TO_MENU;
            }

            if (s == "q" || s == "Q") {
                std::cout << "\n\t\tQuitting...\n";
                rclcpp::shutdown();
                return 0.0;
            }


            if (!isNumber(s)) {
                std::cout << "\nInvalid input. Try again.\n";
                continue;
            }

            return std::stod(s);
        }
        return 0.0;
    }

    void motion_mode_loop()
    {
        while (rclcpp::ok()) {
            std::cout << "\n\t\t======================================\n";
            std::cout << "\t\t          🕹️  MOTION MODE\n";
            std::cout << "\t\t======================================\n";
            std::cout << "\n\t\tEnter linear and angular velocity. (Executed for " << command_duration_ << " s)\n";
            std::cout << "\t\tType 'b' to go back to main menu, or 'q' to quit.\n";
            std::cout << "\t\t--------------------------------------\n";
            
            double v = InquirelinearVelocity();
            if (!rclcpp::ok()) return;
            if (std::isnan(v)) return;   // 'b' pressed

            double w = InquireangularVelocity();
            if (!rclcpp::ok()) return;
            if (std::isnan(w)) return;   // 'b' pressed

            // RCLCPP_INFO(this->get_logger(),
            //             "UI: motion command v=%.2f w=%.2f for %.1f s",
            //             v, w, command_duration_);

            send_vel_cmd(v, w, command_duration_);
        }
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

        // RCLCPP_INFO(this->get_logger(), "Command executed.");
        std::cout << "\nCommand Executed!";
        
    }

    // Service callbacks
    void handle_set_threshold_ui()
    {
        std::cout << "\nEnter new threshold (meters, > 0).\n> ";
        std::string s;
        std::cin >> s;

        if (!std::cin.good()) {
            std::cout << "Input error.\n";
            return;
        }
        if (!isNumber(s)) {
            std::cout << "Not a number.\n";
            return;
        }

        double thr = std::stod(s);       // converting the user's text input into a number ( std::stod= string to double)
        if (thr <= 0.0) {
            std::cout << "Threshold must be > 0.\n";
            return;
        }

        if (!client_set_thr_->wait_for_service(std::chrono::seconds(2))) {
            std::cout << "Service /set_threshold not available. check if SafetyNode is running.\n";
            return;
        }

        auto req = std::make_shared<assignment2_rt_msgs::srv::SetThreshold::Request>();
        req->threshold = static_cast<float>(thr);

        auto future = client_set_thr_->async_send_request(req);

        // Wait briefly for response 
        if (rclcpp::spin_until_future_complete(shared_from_this(), future, std::chrono::seconds(2))
            != rclcpp::FutureReturnCode::SUCCESS) {
            std::cout << "Service call failed or timed out.\n";
            return;
        }

        // ***********Get response
        auto res = future.get();
        std::cout << "Response: success=" << (res->success ? "true" : "false")
                    << " | message=" << res->message << "\n";
        }

        void handle_get_avg_ui()
        {
        if (!client_get_avg_->wait_for_service(std::chrono::seconds(2))) {
            std::cout << "Service /get_avg_cmd_last5 not available. Is safety node running?\n";
            return;
        }

        auto req = std::make_shared<assignment2_rt_msgs::srv::GetAverageCmd::Request>();
        auto future = client_get_avg_->async_send_request(req);

        if (rclcpp::spin_until_future_complete(shared_from_this(), future, std::chrono::seconds(2))
            != rclcpp::FutureReturnCode::SUCCESS) {
            std::cout << "Service call failed or timed out.\n";
            return;
        }

        auto res = future.get();
        std::cout << "\n--- Average of last 5 UI commands ---\n";
        std::cout << "count      : " << res->count << "\n";
        std::cout << "avg_linear : " << res->avg_linear << "\n";
        std::cout << "avg_angular: " << res->avg_angular << "\n";
    }


    

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_ui_cmd_;
    double command_duration_;

    // Service clients
    rclcpp::Client<assignment2_rt_msgs::srv::SetThreshold>::SharedPtr client_set_thr_;
    rclcpp::Client<assignment2_rt_msgs::srv::GetAverageCmd>::SharedPtr client_get_avg_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UiNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
