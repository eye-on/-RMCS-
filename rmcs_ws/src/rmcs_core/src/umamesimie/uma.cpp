#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <cmath>
#include <cstdint>
#include <rmcs_executor/component.hpp>
#include <vector>

namespace rmcs_core::umamesimie::uma_simulate {

class UmaSimulate 
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    UmaSimulate()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) 
        {
        
        encounter_mode = get_parameter_or("encounter_mode", 0);
        track_length_ = get_parameter_or("track_length", 1600.0);
        unit_track_length_ = track_length_ / 24;

        register_input("umamesimie/uma/skill", skill_);

        register_output("/umamesimie/uma/Hp_remain", Hp_remain_);
        register_output("/umamesimie/uma/completion_length", completion_length_);
        register_output("/umamesimie/uma/velocity_output", velocity_output_);

        speed = get_parameter("speed").as_int();
        stamina = get_parameter("stamina").as_int();
        power = get_parameter("power").as_int();
        root = get_parameter("root").as_int();
        intelligence = get_parameter("intelligence").as_int();
        ground_adaptation_level = get_parameter("ground_adaptation_level").as_int();
        distance_adaptation_level = get_parameter("distance_adaptation_level").as_int();

        reference_velocity = 22 - track_length_ / 1000.0;

    }

    void skill_init(){
        for(int i =0; i < 100; i++){
            if((*skill_)[i][0] != 114514.0){
                skill_start_position.push_back((*skill_)[i][0]);
                skill_factor_acceleration.push_back((*skill_)[i][1]);
                skill_factor_speed.push_back((*skill_)[i][2]);
                skill_factor_stamina_recovery.push_back((*skill_)[i][3]);
                skill_factor_activation_time.push_back((*skill_)[i][4]);
                skill_activated.push_back(0);
                skill_index_ = i;
            }
        }
    }

    void skill_update(){
        for(int i =0; i < skill_index_ + 1; i++){
            if((completion_length >= skill_start_position[i]) && (skill_activated[i] == 0)){
                skill_velocity += skill_factor_speed[i];
                skill_acceleration += skill_factor_acceleration[i];
                skill_activated[i] = 1;
            }
        }

        for(int i =0; i < skill_index_ + 1; i++){
            if(skill_activated[i] == 1){
                skill_factor_activation_time[i] -= 0.001;
                if(skill_factor_activation_time[i] <= 0.0){
                    skill_velocity -= skill_factor_speed[i];
                    skill_acceleration -= skill_factor_acceleration[i];
                    skill_activated[i] = 2;
                }
            }
        }

        for(int i =0; i < skill_index_ + 1; i++){
            if(skill_factor_stamina_recovery[i] != 0.0 && skill_activated[i] == 2){
                Hp += skill_factor_stamina_recovery[i] * Hp_max;
                skill_activated[i] = 3;
            }
        }
    }

    double positional_awareness_velocity_factor() const {
        if(positional_awareness == 0){
            return 1.0;
        }else if(positional_awareness == 1){
            return 1.05;
        }
    }

    double positional_competition_Hp_factor() const {
        if((positional_competition == 0) && (anxiety == 0)){
            return 1.0;
        }else if((positional_competition == 0) && (anxiety == 1)){
            return 1.6;
        } else if((positional_competition == 1) && (anxiety == 0)){
            return 3.5;
        }else if((positional_competition == 1) && (anxiety == 1)){
            return 7.7;
        }
    }

    double positional_competition_velocity() const {
        if(positional_competition == 0){
            return 0.0;
        }else if(positional_competition == 1){
            return std::pow(500 * root, 0.6) * 0.0001;
        }
    }

    double anxiety_velocity_factor() const {
        if(anxiety == 0){
            return 1.0;
        }else if(anxiety == 1){
            return 1.04;
        }
    }

    double target_velocity_calculate(int stage) {
        intelligence_velocity = (double(intelligence) / 5500) * std::log10((0.1 * double(intelligence)) / 100) - 0.00325;
        if (stage < 2){
            return reference_velocity * (RT_speed[stage] + intelligence_velocity) * anxiety_velocity_factor() * positional_awareness_velocity_factor() + positional_competition_velocity() + skill_velocity;
        }else{
            return 1.05 * reference_velocity * (RT_speed[2] + 0.01) + 0.002 * distance_adaptation[distance_adaptation_level] * std::pow(500 * speed, 0.5) + std::pow(500 * root, 0.597) * 0.0001 + skill_velocity;
        }
    }

    void velocity_update(int stage) {
        double target_velocity = target_velocity_calculate(stage);
        double velocity_diff = target_velocity - velocity;
        if (velocity_diff > 0.0){
            velocity += std::min(velocity_diff, acceleration * 0.001);
        }else{
            velocity -= std::min(std::abs(velocity_diff), 1.2 * 0.001);
        }
    }

    void acceleration_update(int stage) {
        if(velocity < 0.85 * reference_velocity){
            acceleration = 24 + 0.0006 * ground_adaptation[ground_adaptation_level] * RT_acceleration[stage] * std::pow(500 * power, 0.5) + skill_acceleration;
        }else{
            acceleration = 0.0006 * ground_adaptation[ground_adaptation_level] * RT_acceleration[stage] * std::pow(500 * power, 0.5) + skill_acceleration;
        }
        
    }

    double Hp_calculate() const {
        return track_length_ + 0.8 * RT_stamina * double(stamina);
    }
    
    void Hp_update(int stage){
        if (stage < 2){
            Hp -= 20 * 0.001 * positional_competition_Hp_factor();
        }else{
            Hp -= 20 * (1 + 200 / std::pow(500 * root, 0.6)) * (std::pow((velocity - reference_velocity + 12), 2) / 144 ) * 0.001;
        }
    }

    void match_stage_update(){
        if(completion_length < track_length_ * 1 / 6 ){
            match_stage = 0;
        }else if((completion_length < track_length_ * 2 / 3 ) && (completion_length >= track_length_ * 1 / 6 )){
            match_stage = 1;
        }else{
            match_stage = 2;
        }
        number_of_track = static_cast<int>(completion_length / unit_track_length_) + 1;
    }

    void completion_length_update(){
        completion_length += velocity_output * 0.001;
    }

    void encounter_mode_update(){
        if(encounter_mode == 1){
            if(number_of_track  == 2){
                anxiety = 1;
            }   
            if(completion_length >= (150.0 + track_length_ / 4) / 2){
                positional_competition = 1;
            }
        }else if(encounter_mode == 2){
            if(number_of_track  == 6){
                anxiety = 1;
            }
            if(completion_length >= (150.0 + track_length_ / 4) / 2){
                positional_competition = 1;
            }
        }else if(encounter_mode == 3){
            if(completion_length >= (150.0 + track_length_ / 4) / 2){
                positional_competition = 1;
            }
        }else if(encounter_mode == 4){
            if(number_of_track  == 2){
                anxiety = 1;
            } 
        }
    }

    void anxiety_end(){
        if(anxiety == 1){
            anxiety_time -= 0.001;
            if(anxiety_time <= 0.0){
                anxiety = 0;
            }
        }
    }

    void positional_competition_end(){
        if(positional_competition == 1){
            positional_competition_time_value -= 0.001;
            if(completion_length >=  double(9 * track_length_ / 24)){
                positional_competition = 0;
            }

            if(positional_competition_time_value <= 0.0){
                positional_competition = 0;
            }
        }
    }

    void finish_match_update(){
        if(completion_length >= track_length_){
            finish_match = true;
            RCLCPP_INFO(get_logger(), "剩余耐力:%f", Hp_remain);
        }

        if(Hp_remain <= 0.0){
            finish_match = true;
            RCLCPP_INFO(get_logger(), "你耐没了，剩余距离:%f完成距离:%f",track_length_ - completion_length,completion_length);
        }
    }

    void broadcast_help(){
        *Hp_remain_ = Hp_remain;
        *velocity_output_ = velocity_output;
        *completion_length_ = completion_length;
    }

    void update() override {
        if(!finish_match){
            if(!init_){
                skill_init();
                velocity = 0.0;
                acceleration = 0.0;
                Hp = Hp_calculate();
                Hp_max = Hp_calculate();
                anxiety_probability = std::pow((6.5 / (10 * std::log10(0.1 * double(intelligence) + 1))),2);
                positional_competition_time = std::pow(700 * root, 0.5) * 0.012;
                init_ = true;
            }

            acceleration_update(match_stage);
            velocity_update(match_stage);
            Hp_update(match_stage);
            Hp_remain = Hp;
            velocity_output = velocity;

            if(!time_init){
                positional_competition_time_value = positional_competition_time;
                time_init = true;
            }   
            match_stage_update();
            completion_length_update();
            encounter_mode_update();
            anxiety_end();
            positional_competition_end();
            finish_match_update();
            broadcast_help();
            skill_update();
            t += 0.001;
            RCLCPP_INFO(get_logger(), "Hp:%f,velocity:%f,t:%f,completion_length:%f,match_stage:%d", Hp_remain, velocity_output, t, completion_length, match_stage);
        }
    }
private:
    int64_t speed = 0, stamina = 0, power = 0, root = 0, intelligence = 0;
    int64_t ground_adaptation_level = 0,distance_adaptation_level = 0;
    double velocity = 0.0, acceleration = 0.0, Hp = 0.0, Hp_max = 0.0;

    double intelligence_velocity = 0.0;
    double RT_stamina = 0.95;
    double RT_acceleration[3] = {1.0,1.0,0.996};
    double RT_speed[3] = {1.063,0.962,0.95};
    double ground_adaptation[2] = {1.0,1.05};
    double distance_adaptation[2] = {1.0,1.05};
    double reference_velocity;
    double t =0.0;

    bool init_ = false;

    int match_stage;
    double ramp_bool;// 0: not on ramp, 1: up ramp, -1: down ramp
    int positional_awareness;
    int positional_competition;
    int anxiety;
    double Hp_remain;
    double positional_competition_time;
    double anxiety_probability;
    double velocity_output;

    int skill_index_;
    double skill_velocity, skill_acceleration;
    std::vector<double> skill_start_position, skill_factor_acceleration, skill_factor_speed, skill_factor_stamina_recovery, skill_factor_activation_time;
    std::vector<int> skill_activated;

    double track_length_ = 1600.0;
    double completion_length = 0.0;
    int number_of_track = 0;
    double anxiety_time = 3.779;
    double unit_track_length_ = track_length_ / 24;
    bool time_init = false;
    double positional_competition_time_value = 0.0;
    int encounter_mode = 0;//0:红绿灯都不亮 1:红绿灯分开亮 2:红绿灯同时亮 3:只亮绿灯 4:只亮红灯

    bool finish_match = false;

    InputInterface<double[100][6]> skill_;

    OutputInterface<double> Hp_remain_;
    OutputInterface<double> velocity_output_;
    OutputInterface<double> completion_length_;
    

};

} // namespace rmcs_core::umamesimie::uma_simulate

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::umamesimie::uma_simulate::UmaSimulate, rmcs_executor::Component)