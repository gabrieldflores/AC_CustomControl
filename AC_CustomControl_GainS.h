#pragma once
#include "AC_CustomControl_Backend.h"
#include <AP_Math/AP_Math.h>

class AC_CustomControl_GainS : public AC_CustomControl_Backend
{
public:
    AC_CustomControl_GainS(AC_CustomControl      &fe,
                               AP_AHRS_View*         &ahrs,
                               AC_AttitudeControl*   &atti,
                               AP_MotorsMulticopter* &motors,
                               float                  dt);

    void      reset()  override;
    Vector3f  update() override;
    AP_Float gain;
    
    static const struct AP_Param::GroupInfo var_info[];

private:
    // Configurações PID
     float kp_phi_1 = 3000, ki_phi_1 = 500, kd_phi_1 = 1200;
     float kp_theta_1 = 3000, ki_theta_1 = 500, kd_theta_1 = 1200;
     float kp_psi_1 = 1200, ki_psi_1 = 350, kd_psi_1 = 600;

     float kp_phi_2 = 3000/10, ki_phi_2 = 500/10, kd_phi_2 = 1200/10;
     float kp_theta_2 = 3000/10, ki_theta_2 = 500/10, kd_theta_2 = 1200/10;
     float kp_psi_2 = 1200/10, ki_psi_2 = 350/10, kd_psi_2 = 600/10;

     float MOTOR_MAX = 6000.0f;

    // Estados do controlador
    float iphi{}, itheta{}, ipsi{};
    float ephi_prev{}, etheta_prev{}, epsi_prev{};

    // Função auxiliar PID
    static float pid(float err, float& I, float& prev,
                    float kp, float ki, float kd,
                    float dt, float imax);
};
