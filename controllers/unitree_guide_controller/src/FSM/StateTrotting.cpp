//
// Created by tlab-uav on 24-9-18.
//

#include "unitree_guide_controller/FSM/StateTrotting.h"

#include <unitree_guide_controller/common/mathTools.h>
#include <unitree_guide_controller/control/CtrlComponent.h>
#include <unitree_guide_controller/control/Estimator.h>
#include <unitree_guide_controller/gait/WaveGenerator.h>

StateTrotting::StateTrotting(CtrlInterfaces &ctrl_interfaces,
                             CtrlComponent &ctrl_component) : FSMState(FSMStateName::TROTTING, "trotting",
                                                                       ctrl_interfaces),
                                                              ctrl_component_(ctrl_component),
                                                              estimator_(ctrl_component.estimator_),
                                                              robot_model_(ctrl_component.robot_model_),
                                                              balance_ctrl_(ctrl_component.balance_ctrl_),
                                                              wave_generator_(ctrl_component.wave_generator_),
                                                              gait_generator_(ctrl_component) {
    const auto& tp = ctrl_component.trotting_params;
    const auto& gp = ctrl_component.gait_params;

    gait_height_ = gp.gait_height;
    Kpp = Vec3(tp.kp_body_x, tp.kp_body_y, tp.kp_body_z).asDiagonal();
    Kdp = Vec3(tp.kd_body_x, tp.kd_body_y, tp.kd_body_z).asDiagonal();
    kp_w_ = tp.kp_orientation;
    Kd_w_ = Vec3(tp.kd_orientation_x, tp.kd_orientation_y, tp.kd_orientation_z).asDiagonal();
    Kp_swing_ = Vec3(tp.kp_swing_x, tp.kp_swing_y, tp.kp_swing_z).asDiagonal();
    Kd_swing_ = Vec3(tp.kd_swing_x, tp.kd_swing_y, tp.kd_swing_z).asDiagonal();

    v_x_limit_ << tp.v_x_min, tp.v_x_max;
    v_y_limit_ << tp.v_y_min, tp.v_y_max;
    w_yaw_limit_ << tp.w_yaw_min, tp.w_yaw_max;
    dt_ = 1.0 / ctrl_interfaces_.frequency_;
}

void StateTrotting::enter() {
    pcd_ = estimator_->getPosition();
    pcd_(2) = -estimator_->getFeetPos2Body()(2, 0);
    v_cmd_body_.setZero();
    yaw_cmd_ = estimator_->getYaw();
    Rd = rotz(yaw_cmd_);
    w_cmd_global_.setZero();

    gait_generator_.restart();
}

void StateTrotting::run(const rclcpp::Time &/*time*/, const rclcpp::Duration &/*period*/) {
    pos_body_ = estimator_->getPosition();
    vel_body_ = estimator_->getVelocity();

    B2G_RotMat = estimator_->getRotation();
    G2B_RotMat = B2G_RotMat.transpose();

    getUserCmd();
    calcCmd();

    gait_generator_.setGait(vel_target_.segment(0, 2), w_cmd_global_(2), gait_height_);
    gait_generator_.generate(pos_feet_global_goal_, vel_feet_global_goal_);

    calcTau();
    calcQQd();

    if (checkStepOrNot()) {
        wave_generator_->status_ = WaveStatus::WAVE_ALL;
    } else {
        wave_generator_->status_ = WaveStatus::STANCE_ALL;
    }

    calcGain();
}

void StateTrotting::exit() {
    wave_generator_->status_ = WaveStatus::SWING_ALL;
}

FSMStateName StateTrotting::checkChange() {
    switch (ctrl_interfaces_.motion_command_.requested_state_) {
        case FSMStateName::PASSIVE:
            return FSMStateName::PASSIVE;
        case FSMStateName::FIXEDSTAND:
            return FSMStateName::FIXEDSTAND;
        default:
            return FSMStateName::TROTTING;
    }
}

void StateTrotting::getUserCmd() {
    /* Movement */
    v_cmd_body_(0) = saturation(
        ctrl_interfaces_.motion_command_.linear_x_,
        Vec2(v_x_limit_(0), v_x_limit_(1)));
    v_cmd_body_(1) = saturation(
        ctrl_interfaces_.motion_command_.linear_y_,
        Vec2(v_y_limit_(0), v_y_limit_(1)));
    v_cmd_body_(2) = 0;

    /* Turning */
    d_yaw_cmd_ = saturation(
        ctrl_interfaces_.motion_command_.angular_z_,
        Vec2(w_yaw_limit_(0), w_yaw_limit_(1)));
    d_yaw_cmd_past_ = d_yaw_cmd_;
}

void StateTrotting::calcCmd() {
    const auto& tp = ctrl_component_.trotting_params;

    /* Movement */
    vel_target_ = B2G_RotMat * v_cmd_body_;

    vel_target_(0) =
            saturation(vel_target_(0), Vec2(vel_body_(0) - tp.vel_rate_limit, vel_body_(0) + tp.vel_rate_limit));
    vel_target_(1) =
            saturation(vel_target_(1), Vec2(vel_body_(1) - tp.vel_rate_limit, vel_body_(1) + tp.vel_rate_limit));

    pcd_(0) = saturation(pcd_(0) + vel_target_(0) * dt_,
                         Vec2(pos_body_(0) - tp.pos_rate_limit, pos_body_(0) + tp.pos_rate_limit));
    pcd_(1) = saturation(pcd_(1) + vel_target_(1) * dt_,
                         Vec2(pos_body_(1) - tp.pos_rate_limit, pos_body_(1) + tp.pos_rate_limit));

    vel_target_(2) = 0;

    /* Turning */
    yaw_cmd_ = yaw_cmd_ + d_yaw_cmd_ * dt_;
    Rd = rotz(yaw_cmd_);
    w_cmd_global_(2) = d_yaw_cmd_;
}

void StateTrotting::calcTau() {
    const auto& tp = ctrl_component_.trotting_params;

    pos_error_ = pcd_ - pos_body_;
    vel_error_ = vel_target_ - vel_body_;

    Vec3 dd_pcd = Kpp * pos_error_ + Kdp * vel_error_;
    Vec3 d_wbd = kp_w_ * rotMatToExp(Rd * G2B_RotMat) +
                 Kd_w_ * (w_cmd_global_ - estimator_->getGyroGlobal());

    dd_pcd(0) = saturation(dd_pcd(0), Vec2(-tp.dd_pcd_x_limit, tp.dd_pcd_x_limit));
    dd_pcd(1) = saturation(dd_pcd(1), Vec2(-tp.dd_pcd_y_limit, tp.dd_pcd_y_limit));
    dd_pcd(2) = saturation(dd_pcd(2), Vec2(-tp.dd_pcd_z_limit, tp.dd_pcd_z_limit));

    d_wbd(0) = saturation(d_wbd(0), Vec2(-tp.d_wbd_x_limit, tp.d_wbd_x_limit));
    d_wbd(1) = saturation(d_wbd(1), Vec2(-tp.d_wbd_y_limit, tp.d_wbd_y_limit));
    d_wbd(2) = saturation(d_wbd(2), Vec2(-tp.d_wbd_z_limit, tp.d_wbd_z_limit));

    const Vec34 pos_feet_body_global = estimator_->getFeetPos2Body();
    Vec34 force_feet_global =
            -balance_ctrl_->calF(dd_pcd, d_wbd, B2G_RotMat, pos_feet_body_global, wave_generator_->contact_);


    Vec34 pos_feet_global = estimator_->getFeetPos();
    Vec34 vel_feet_global = estimator_->getFeetVel();

    for (int i(0); i < 4; ++i) {
        if (wave_generator_->contact_(i) == 0) {
            force_feet_global.col(i) =
                    Kp_swing_ * (pos_feet_global_goal_.col(i) - pos_feet_global.col(i)) +
                    Kd_swing_ * (vel_feet_global_goal_.col(i) - vel_feet_global.col(i));
        }
    }

    Vec34 force_feet_body_ = G2B_RotMat * force_feet_global;

    std::vector<KDL::JntArray> current_joints = robot_model_->current_joint_pos_;
    for (int i = 0; i < 4; i++) {
        KDL::JntArray torque = robot_model_->getTorque(force_feet_body_.col(i), i);
        for (int j = 0; j < 3; j++) {
            ctrl_interfaces_.joint_torque_command_interface_[i * 3 + j].get().set_value(torque(j));
        }
    }
}

void StateTrotting::calcQQd() {
    const std::vector<KDL::Frame> pos_feet_body = robot_model_->getFeet2BPositions();

    Vec34 pos_feet_target, vel_feet_target;
    for (int i(0); i < 4; ++i) {
        pos_feet_target.col(i) = G2B_RotMat * (pos_feet_global_goal_.col(i) - pos_body_);
        vel_feet_target.col(i) = G2B_RotMat * (vel_feet_global_goal_.col(i) - vel_body_);
    }

    Vec12 q_goal = robot_model_->getQ(pos_feet_target);
    Vec12 qd_goal = robot_model_->getQd(pos_feet_body, vel_feet_target);
    for (int i = 0; i < 12; i++) {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(q_goal(i));
        ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(qd_goal(i));
    }
}

void StateTrotting::calcGain() const {
    const auto& tp = ctrl_component_.trotting_params;
    for (int i(0); i < 4; ++i) {
        if (wave_generator_->contact_(i) == 0) {
            // swing gain
            for (int j = 0; j < 3; j++) {
                ctrl_interfaces_.joint_kp_command_interface_[i * 3 + j].get().set_value(tp.swing_kp);
                ctrl_interfaces_.joint_kd_command_interface_[i * 3 + j].get().set_value(tp.swing_kd);
            }
        } else {
            // stable gain
            for (int j = 0; j < 3; j++) {
                ctrl_interfaces_.joint_kp_command_interface_[i * 3 + j].get().set_value(tp.stance_kp);
                ctrl_interfaces_.joint_kd_command_interface_[i * 3 + j].get().set_value(tp.stance_kd);
            }
        }
    }
}

bool StateTrotting::checkStepOrNot() {
    const auto& tp = ctrl_component_.trotting_params;
    if (fabs(v_cmd_body_(0)) > tp.step_vel_threshold ||
        fabs(v_cmd_body_(1)) > tp.step_vel_threshold ||
        fabs(pos_error_(0)) > tp.step_pos_error_threshold ||
        fabs(pos_error_(1)) > tp.step_pos_error_threshold ||
        fabs(vel_error_(0)) > tp.step_vel_error_threshold ||
        fabs(vel_error_(1)) > tp.step_vel_error_threshold ||
        fabs(d_yaw_cmd_) > tp.step_yaw_threshold) {
        return true;
    }
    return false;
}
