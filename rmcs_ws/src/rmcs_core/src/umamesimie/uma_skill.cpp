#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <cmath>
#include <cstdint>
#include <rmcs_executor/component.hpp>
#include <vector>

namespace rmcs_core::umamesimie::uma_skill {

class UmaSkill
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    UmaSkill()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) 
        {
        
        skill_number_ = get_parameter_or("skill_number", 0);

        register_output("umamesimie/uma/skill", skill_);
    }

    void skill_load(){
    }
    
    void update() override {
        skill_load();
    }




private:

    int skill_number_;
    std::vector<double> skill_start_position, skill_factor_acceleration, skill_factor_speed, skill_factor_stamina_recovery, skill_factor_activation_time, skill_index_;
    std::vector<int> skill_activated;
    OutputInterface<double[100][6]> skill_;

};

}  // namespace rmcs_core::umamesimie::uma_skill

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::umamesimie::uma_skill::UmaSkill, rmcs_executor::Component)