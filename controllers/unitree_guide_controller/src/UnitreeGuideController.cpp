//
// Created by tlab-uav on 24-9-6.
//

#include "unitree_guide_controller/UnitreeGuideController.h"

#include <algorithm>

#include <unitree_guide_controller/gait/WaveGenerator.h>
#include "unitree_guide_controller/robot/QuadrupedRobot.h"

namespace unitree_guide_controller
{
    using config_type = controller_interface::interface_configuration_type;

    controller_interface::InterfaceConfiguration UnitreeGuideController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

        conf.names.reserve(joint_names_.size() * command_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : command_interface_types_)
            {
                if (!command_prefix_.empty())
                {
                    conf.names.push_back(command_prefix_ + "/" + joint_name + "/" += interface_type);
                }
                else
                {
                    conf.names.push_back(joint_name + "/" += interface_type);
                }
            }
        }

        return conf;
    }

    controller_interface::InterfaceConfiguration UnitreeGuideController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

        conf.names.reserve(joint_names_.size() * state_interface_types_.size());
        for (const auto& joint_name : joint_names_)
        {
            for (const auto& interface_type : state_interface_types_)
            {
                conf.names.push_back(joint_name + "/" += interface_type);
            }
        }

        for (const auto& interface_type : imu_interface_types_)
        {
            conf.names.push_back(imu_name_ + "/" += interface_type);
        }

        return conf;
    }

    controller_interface::return_type UnitreeGuideController::
    update(const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        // auto now = std::chrono::steady_clock::now();
        // std::chrono::duration<double> time_diff = now - last_update_time_;
        // last_update_time_ = now;
        //
        // // Calculate the frequency
        // update_frequency_ = 1.0 / time_diff.count();
        // RCLCPP_INFO(get_node()->get_logger(), "Update frequency: %f Hz", update_frequency_);

        if (ctrl_component_.robot_model_ == nullptr)
        {
            return controller_interface::return_type::OK;
        }

        if (!ctrl_interfaces_.motion_command_.cmd_vel_active_ ||
            (time - last_cmd_vel_time_).seconds() > cmd_vel_timeout_)
        {
            ctrl_interfaces_.motion_command_.reset_twist();
        }

        ctrl_component_.robot_model_->update();
        ctrl_component_.wave_generator_->update();
        ctrl_component_.estimator_->update();

        if (mode_ == FSMMode::NORMAL)
        {
            current_state_->run(time, period);
            next_state_name_ = current_state_->checkChange();
            if (next_state_name_ != current_state_->state_name)
            {
                mode_ = FSMMode::CHANGE;
                next_state_ = getNextState(next_state_name_);
                RCLCPP_INFO(get_node()->get_logger(), "Switched from %s to %s",
                            current_state_->state_name_string.c_str(), next_state_->state_name_string.c_str());
            }
        }
        else if (mode_ == FSMMode::CHANGE)
        {
            current_state_->exit();
            current_state_ = next_state_;

            current_state_->enter();
            mode_ = FSMMode::NORMAL;

            if (auto_init_pending_ && current_state_->state_name == FSMStateName::FIXEDSTAND)
            {
                ctrl_interfaces_.motion_command_.requested_state_ = FSMStateName::TROTTING;
                auto_init_pending_ = false;
            }
        }

        return controller_interface::return_type::OK;
    }

    controller_interface::CallbackReturn UnitreeGuideController::on_init()
    {
        try
        {
            joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
            command_interface_types_ =
                auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
            state_interface_types_ =
                auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);

            // imu sensor
            imu_name_ = auto_declare<std::string>("imu_name", imu_name_);
            base_name_ = auto_declare<std::string>("base_name", base_name_);
            imu_interface_types_ = auto_declare<std::vector<std::string>>("imu_interfaces", state_interface_types_);
            command_prefix_ = auto_declare<std::string>("command_prefix", command_prefix_);
            feet_names_ =
                auto_declare<std::vector<std::string>>("feet_names", feet_names_);

            // pose parameters
            down_pos_ = auto_declare<std::vector<double>>("down_pos", down_pos_);
            stand_pos_ = auto_declare<std::vector<double>>("stand_pos", stand_pos_);
            stand_kp_ = auto_declare<double>("stand_kp", stand_kp_);
            stand_kd_ = auto_declare<double>("stand_kd", stand_kd_);
            cmd_vel_timeout_ = auto_declare<double>("cmd_vel_timeout", cmd_vel_timeout_);
            auto_init_ = auto_declare<bool>("auto_init", auto_init_);

            get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);
            RCLCPP_INFO(get_node()->get_logger(), "Controller Manager Update Rate: %d Hz", ctrl_interfaces_.frequency_);
        }
        catch (const std::exception& e)
        {
            fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }

        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn UnitreeGuideController::on_configure(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        gait_params_.period = auto_declare<double>("gait.period", 0.45);
        gait_params_.st_ratio = auto_declare<double>("gait.st_ratio", 0.5);
        {
            auto bias_vec = auto_declare<std::vector<double>>("gait.bias", {0.0, 0.5, 0.5, 0.0});
            gait_params_.bias = Vec4(bias_vec[0], bias_vec[1], bias_vec[2], bias_vec[3]);
        }
        gait_params_.gait_height = auto_declare<double>("gait.gait_height", 0.08);
        gait_params_.k_x = auto_declare<double>("gait.k_x", 0.005);
        gait_params_.k_y = auto_declare<double>("gait.k_y", 0.005);
        gait_params_.k_yaw = auto_declare<double>("gait.k_yaw", 0.005);

        trotting_params_.kp_body_x = auto_declare<double>("trotting.kp_body_x", 50.0);
        trotting_params_.kp_body_y = auto_declare<double>("trotting.kp_body_y", 50.0);
        trotting_params_.kp_body_z = auto_declare<double>("trotting.kp_body_z", 50.0);
        trotting_params_.kd_body_x = auto_declare<double>("trotting.kd_body_x", 10.0);
        trotting_params_.kd_body_y = auto_declare<double>("trotting.kd_body_y", 10.0);
        trotting_params_.kd_body_z = auto_declare<double>("trotting.kd_body_z", 10.0);
        trotting_params_.kp_orientation = auto_declare<double>("trotting.kp_orientation", 780.0);
        trotting_params_.kd_orientation_x = auto_declare<double>("trotting.kd_orientation_x", 70.0);
        trotting_params_.kd_orientation_y = auto_declare<double>("trotting.kd_orientation_y", 70.0);
        trotting_params_.kd_orientation_z = auto_declare<double>("trotting.kd_orientation_z", 70.0);
        trotting_params_.kp_swing_x = auto_declare<double>("trotting.kp_swing_x", 400.0);
        trotting_params_.kp_swing_y = auto_declare<double>("trotting.kp_swing_y", 400.0);
        trotting_params_.kp_swing_z = auto_declare<double>("trotting.kp_swing_z", 400.0);
        trotting_params_.kd_swing_x = auto_declare<double>("trotting.kd_swing_x", 10.0);
        trotting_params_.kd_swing_y = auto_declare<double>("trotting.kd_swing_y", 10.0);
        trotting_params_.kd_swing_z = auto_declare<double>("trotting.kd_swing_z", 10.0);
        trotting_params_.v_x_max = auto_declare<double>("trotting.v_x_max", 0.4);
        trotting_params_.v_x_min = auto_declare<double>("trotting.v_x_min", -0.4);
        trotting_params_.v_y_max = auto_declare<double>("trotting.v_y_max", 0.3);
        trotting_params_.v_y_min = auto_declare<double>("trotting.v_y_min", -0.3);
        trotting_params_.w_yaw_max = auto_declare<double>("trotting.w_yaw_max", 0.2);
        trotting_params_.w_yaw_min = auto_declare<double>("trotting.w_yaw_min", -0.2);
        trotting_params_.vel_rate_limit = auto_declare<double>("trotting.vel_rate_limit", 0.2);
        trotting_params_.pos_rate_limit = auto_declare<double>("trotting.pos_rate_limit", 0.05);
        trotting_params_.dd_pcd_x_limit = auto_declare<double>("trotting.dd_pcd_x_limit", 3.0);
        trotting_params_.dd_pcd_y_limit = auto_declare<double>("trotting.dd_pcd_y_limit", 3.0);
        trotting_params_.dd_pcd_z_limit = auto_declare<double>("trotting.dd_pcd_z_limit", 5.0);
        trotting_params_.d_wbd_x_limit = auto_declare<double>("trotting.d_wbd_x_limit", 40.0);
        trotting_params_.d_wbd_y_limit = auto_declare<double>("trotting.d_wbd_y_limit", 40.0);
        trotting_params_.d_wbd_z_limit = auto_declare<double>("trotting.d_wbd_z_limit", 10.0);
        trotting_params_.step_vel_threshold = auto_declare<double>("trotting.step_vel_threshold", 0.03);
        trotting_params_.step_pos_error_threshold = auto_declare<double>("trotting.step_pos_error_threshold", 0.08);
        trotting_params_.step_vel_error_threshold = auto_declare<double>("trotting.step_vel_error_threshold", 0.05);
        trotting_params_.step_yaw_threshold = auto_declare<double>("trotting.step_yaw_threshold", 0.05);
        trotting_params_.swing_kp = auto_declare<double>("trotting.swing_kp", 30.0);
        trotting_params_.swing_kd = auto_declare<double>("trotting.swing_kd", 2.5);
        trotting_params_.stance_kp = auto_declare<double>("trotting.stance_kp", 3.0);
        trotting_params_.stance_kd = auto_declare<double>("trotting.stance_kd", 1.5);

        balance_params_.alpha = auto_declare<double>("balance.alpha", 0.001);
        balance_params_.beta = auto_declare<double>("balance.beta", 0.1);
        balance_params_.friction_ratio = auto_declare<double>("balance.friction_ratio", 0.6);
        {
            auto s_diag = auto_declare<std::vector<double>>("balance.s_diagonal",
                {20.0, 20.0, 50.0, 450.0, 450.0, 450.0});
            balance_params_.s_diagonal = Vec6(s_diag.data());
        }
        {
            auto w_diag = auto_declare<std::vector<double>>("balance.w_diagonal",
                {10.0, 10.0, 4.0, 10.0, 10.0, 4.0, 10.0, 10.0, 4.0, 10.0, 10.0, 4.0});
            balance_params_.w_diagonal = Vec12(w_diag.data());
        }
        {
            auto u_diag = auto_declare<std::vector<double>>("balance.u_diagonal",
                {3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0});
            balance_params_.u_diagonal = Vec12(u_diag.data());
        }

        estimator_params_.low_pass_cutoff_freq = auto_declare<double>("estimator.low_pass_cutoff_freq", 3.0);

        if (gait_params_.period <= 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "gait.period must be positive, got %f", gait_params_.period);
            return CallbackReturn::ERROR;
        }
        if (gait_params_.st_ratio <= 0 || gait_params_.st_ratio >= 1) {
            RCLCPP_ERROR(get_node()->get_logger(), "gait.st_ratio must be in (0, 1), got %f", gait_params_.st_ratio);
            return CallbackReturn::ERROR;
        }
        if (balance_params_.friction_ratio <= 0 || balance_params_.friction_ratio >= 1) {
            RCLCPP_ERROR(get_node()->get_logger(), "balance.friction_ratio must be in (0, 1), got %f",
                         balance_params_.friction_ratio);
            return CallbackReturn::ERROR;
        }
        if (trotting_params_.v_x_max < trotting_params_.v_x_min) {
            RCLCPP_ERROR(get_node()->get_logger(), "trotting.v_x_max (%f) must be >= v_x_min (%f)",
                         trotting_params_.v_x_max, trotting_params_.v_x_min);
            return CallbackReturn::ERROR;
        }
        if (trotting_params_.v_y_max < trotting_params_.v_y_min) {
            RCLCPP_ERROR(get_node()->get_logger(), "trotting.v_y_max (%f) must be >= v_y_min (%f)",
                         trotting_params_.v_y_max, trotting_params_.v_y_min);
            return CallbackReturn::ERROR;
        }
        if (trotting_params_.w_yaw_max < trotting_params_.w_yaw_min) {
            RCLCPP_ERROR(get_node()->get_logger(), "trotting.w_yaw_max (%f) must be >= w_yaw_min (%f)",
                         trotting_params_.w_yaw_max, trotting_params_.w_yaw_min);
            return CallbackReturn::ERROR;
        }
        if (estimator_params_.low_pass_cutoff_freq <= 0) {
            RCLCPP_ERROR(get_node()->get_logger(), "estimator.low_pass_cutoff_freq must be positive, got %f",
                         estimator_params_.low_pass_cutoff_freq);
            return CallbackReturn::ERROR;
        }

        ctrl_component_.gait_params = gait_params_;
        ctrl_component_.trotting_params = trotting_params_;
        ctrl_component_.balance_params = balance_params_;
        ctrl_component_.estimator_params = estimator_params_;

        ctrl_component_.estimator_ = std::make_shared<Estimator>(ctrl_interfaces_, ctrl_component_);

        last_cmd_vel_time_ = get_node()->now();

        cmd_vel_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg)
            {
                ctrl_interfaces_.motion_command_.linear_x_ = msg->linear.x;
                ctrl_interfaces_.motion_command_.linear_y_ = msg->linear.y;
                ctrl_interfaces_.motion_command_.angular_z_ = msg->angular.z;
                ctrl_interfaces_.motion_command_.cmd_vel_active_ = true;
                last_cmd_vel_time_ = get_node()->now();
            });

        robot_mode_subscription_ = get_node()->create_subscription<std_msgs::msg::Int32>(
            "/robot_mode", 10, [this](const std_msgs::msg::Int32::SharedPtr msg)
            {
                ctrl_interfaces_.motion_command_.requested_state_ = modeRequestToState(msg->data);
            });

        robot_description_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg)
            {
                ctrl_component_.robot_model_ = std::make_shared<QuadrupedRobot>(
                    ctrl_interfaces_, msg->data, feet_names_, base_name_, stand_pos_);
                ctrl_component_.balance_ctrl_ = std::make_shared<BalanceCtrl>(
                    ctrl_component_.robot_model_, ctrl_component_.balance_params);
            });

        ctrl_component_.wave_generator_ = std::make_shared<WaveGenerator>(
            gait_params_.period, gait_params_.st_ratio, gait_params_.bias);

        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    UnitreeGuideController::on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
    {
        // clear out vectors in case of restart
        ctrl_interfaces_.clear();

        // assign command interfaces
        for (auto& interface : command_interfaces_)
        {
            std::string interface_name = interface.get_interface_name();
            if (const size_t pos = interface_name.find('/'); pos != std::string::npos)
            {
                command_interface_map_[interface_name.substr(pos + 1)]->push_back(interface);
            }
            else
            {
                command_interface_map_[interface_name]->push_back(interface);
            }
        }

        // assign state interfaces
        for (auto& interface : state_interfaces_)
        {
            if (interface.get_prefix_name() == imu_name_)
            {
                ctrl_interfaces_.imu_state_interface_.emplace_back(interface);
            }
            else
            {
                state_interface_map_[interface.get_interface_name()]->push_back(interface);
            }
        }

        // Create FSM List
        state_list_.passive = std::make_shared<StatePassive>(ctrl_interfaces_);
        state_list_.fixedDown = std::make_shared<StateFixedDown>(ctrl_interfaces_, down_pos_, stand_kp_, stand_kd_);
        state_list_.fixedStand = std::make_shared<StateFixedStand>(ctrl_interfaces_, stand_pos_, stand_kp_, stand_kd_);
        state_list_.swingTest = std::make_shared<StateSwingTest>(ctrl_interfaces_, ctrl_component_);
        state_list_.freeStand = std::make_shared<StateFreeStand>(ctrl_interfaces_, ctrl_component_);
        state_list_.balanceTest = std::make_shared<StateBalanceTest>(ctrl_interfaces_, ctrl_component_);
        state_list_.trotting = std::make_shared<StateTrotting>(ctrl_interfaces_, ctrl_component_);

        // Initialize FSM
        current_state_ = state_list_.fixedDown;
        current_state_->enter();
        next_state_ = current_state_;
        next_state_name_ = current_state_->state_name;
        mode_ = FSMMode::NORMAL;
        if (auto_init_)
        {
            ctrl_interfaces_.motion_command_.requested_state_ = FSMStateName::FIXEDSTAND;
            auto_init_pending_ = true;
        }
        else
        {
            ctrl_interfaces_.motion_command_.requested_state_ = FSMStateName::FIXEDDOWN;
            auto_init_pending_ = false;
        }
        ctrl_interfaces_.motion_command_.reset_twist();

        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn UnitreeGuideController::on_deactivate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        release_interfaces();
        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    UnitreeGuideController::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    UnitreeGuideController::on_error(const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn
    UnitreeGuideController::on_shutdown(const rclcpp_lifecycle::State& /*previous_state*/)
    {
        return CallbackReturn::SUCCESS;
    }

    std::shared_ptr<FSMState> UnitreeGuideController::getNextState(const FSMStateName stateName) const
    {
        switch (stateName)
        {
        case FSMStateName::INVALID:
            return state_list_.invalid;
        case FSMStateName::PASSIVE:
            return state_list_.passive;
        case FSMStateName::FIXEDDOWN:
            return state_list_.fixedDown;
        case FSMStateName::FIXEDSTAND:
            return state_list_.fixedStand;
        case FSMStateName::FREESTAND:
            return state_list_.freeStand;
        case FSMStateName::TROTTING:
            return state_list_.trotting;
        case FSMStateName::SWINGTEST:
            return state_list_.swingTest;
        case FSMStateName::BALANCETEST:
            return state_list_.balanceTest;
        default:
            return state_list_.invalid;
        }
    }

    FSMStateName UnitreeGuideController::modeRequestToState(const int mode_request)
    {
        switch (mode_request)
        {
        case 1:
            return FSMStateName::PASSIVE;
        case 2:
            return FSMStateName::FIXEDDOWN;
        case 3:
            return FSMStateName::FIXEDSTAND;
        case 4:
            return FSMStateName::TROTTING;
        case 5:
            return FSMStateName::FREESTAND;
        case 6:
            return FSMStateName::SWINGTEST;
        case 7:
            return FSMStateName::BALANCETEST;
        default:
            return FSMStateName::INVALID;
        }
    }
}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(unitree_guide_controller::UnitreeGuideController, controller_interface::ControllerInterface);
