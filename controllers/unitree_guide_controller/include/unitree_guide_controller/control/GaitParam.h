#ifndef GAITPARAM_H
#define GAITPARAM_H

#include <unitree_guide_controller/common/mathTypes.h>

struct GaitParams {
    double period = 0.45;
    double st_ratio = 0.5;
    Vec4 bias = Vec4(0, 0.5, 0.5, 0);
    double gait_height = 0.08;
    double k_x = 0.005;
    double k_y = 0.005;
    double k_yaw = 0.005;
};

struct TrottingParams {
    double kp_body_x = 50.0;
    double kp_body_y = 50.0;
    double kp_body_z = 50.0;
    double kd_body_x = 10.0;
    double kd_body_y = 10.0;
    double kd_body_z = 10.0;
    double kp_orientation = 780.0;
    double kd_orientation_x = 70.0;
    double kd_orientation_y = 70.0;
    double kd_orientation_z = 70.0;
    double kp_swing_x = 400.0;
    double kp_swing_y = 400.0;
    double kp_swing_z = 400.0;
    double kd_swing_x = 10.0;
    double kd_swing_y = 10.0;
    double kd_swing_z = 10.0;
    double v_x_max = 0.4;
    double v_x_min = -0.4;
    double v_y_max = 0.3;
    double v_y_min = -0.3;
    double w_yaw_max = 0.2;
    double w_yaw_min = -0.2;
    double vel_rate_limit = 0.2;
    double pos_rate_limit = 0.05;
    double dd_pcd_x_limit = 3.0;
    double dd_pcd_y_limit = 3.0;
    double dd_pcd_z_limit = 5.0;
    double d_wbd_x_limit = 40.0;
    double d_wbd_y_limit = 40.0;
    double d_wbd_z_limit = 10.0;
    double step_vel_threshold = 0.03;
    double step_pos_error_threshold = 0.08;
    double step_vel_error_threshold = 0.05;
    double step_yaw_threshold = 0.05;
    double swing_kp = 30.0;
    double swing_kd = 2.5;
    double stance_kp = 3.0;
    double stance_kd = 1.5;
};

struct BalanceParams {
    double alpha = 0.001;
    double beta = 0.1;
    double friction_ratio = 0.6;
    Vec6 s_diagonal = Vec6(20, 20, 50, 450, 450, 450);
    Vec12 w_diagonal = Vec12(10, 10, 4, 10, 10, 4, 10, 10, 4, 10, 10, 4);
    Vec12 u_diagonal = Vec12(3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3);
};

struct EstimatorParams {
    double low_pass_cutoff_freq = 3.0;
};

#endif //GAITPARAM_H