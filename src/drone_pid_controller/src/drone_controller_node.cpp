#include "rclcpp/rclcpp.hpp"

class DroneController : public rclcpp::Node
{
public:
    DroneController() : Node("drone_controller")
    {
        RCLCPP_INFO(this->get_logger(), "Drone PID Controller Node Started");
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneController>());
    rclcpp::shutdown();
    return 0;
}