#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <cmath>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::umamesimie::uma_simulate {

class Broadhelp 
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    Broadhelp()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) 
    {  
        register_input("/umamesimie/uma/Hp_remain", Hp_remain_);
        register_input("/umamesimie/uma/velocity_output", velocity_output_);
        register_input("/umamesimie/uma/completion_length", completion_length_);
    }
    void update() override {
        
    }
private:
    InputInterface<double> Hp_remain_;
    InputInterface<double> velocity_output_;
    InputInterface<double> completion_length_;

};

}// namespace rmcs_core::umamesimie::uma_simulate

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::umamesimie::uma_simulate::Broadhelp, rmcs_executor::Component)
        