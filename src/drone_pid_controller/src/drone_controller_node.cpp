#include "rclcpp/rclcpp.hpp"
#include "drone_pid_controller/pid.hpp"

#include <chrono>

using namespace std::chrono_literals;

class DroneController : public rclcpp::Node
{
public:
    DroneController()
    : Node("drone_controller"),
      pid_x_(1.0, 0.0, 0.2, -10.0, 10.0),
      pid_y_(1.0, 0.0, 0.2, -10.0, 10.0),
      pid_z_(2.0, 0.0, 0.3, -20.0, 20.0)
    {
        RCLCPP_INFO(this->get_logger(), "Drone PID Controller Started");

        // Run control loop at 100 Hz
        timer_ = this->create_wall_timer(
            10ms,
            std::bind(&DroneController::controlLoop, this)
        );

        last_time_ = this->now();
    }

private:
    void controlLoop()
    {
        auto current_time = this->now();
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        if (dt <= 0.0)
            return;

        // Desired target positions
        double target_x = 5.0;
        double target_y = 3.0;
        double target_z = 10.0;

        // PID outputs (treated as acceleration commands)
        double acc_x = pid_x_.compute(target_x, pos_x_, dt);
        double acc_y = pid_y_.compute(target_y, pos_y_, dt);
        double acc_z = pid_z_.compute(target_z, pos_z_, dt);

        // Simple physics integration

        // Update velocities
        vel_x_ += acc_x * dt;
        vel_y_ += acc_y * dt;
        vel_z_ += acc_z * dt;

        double damping = 0.5;

        // Add damping
        vel_x_ -= damping * vel_x_ * dt;
        vel_y_ -= damping * vel_y_ * dt;
        vel_z_ -= damping * vel_z_ * dt;

        // Update positions
        pos_x_ += vel_x_ * dt;
        pos_y_ += vel_y_ * dt;
        pos_z_ += vel_z_ * dt;

        RCLCPP_INFO(this->get_logger(),
        "Position -> X: %.2f  Y: %.2f  Z: %.2f",
        pos_x_, pos_y_, pos_z_);
        }

    // PID controllers
    PID pid_x_;
    PID pid_y_;
    PID pid_z_;

    // Drone state variables
    double pos_x_ = 0.0;
    double pos_y_ = 0.0;
    double pos_z_ = 0.0;

    double vel_x_ = 0.0;
    double vel_y_ = 0.0;
    double vel_z_ = 0.0;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_time_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneController>());
    rclcpp::shutdown();
    return 0;
}