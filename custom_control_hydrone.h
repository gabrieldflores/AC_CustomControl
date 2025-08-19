#pragma once
#include "AC_CustomControl_Backend.h"
#include <AP_Math/AP_Math.h>

class CustomControlHydrone : public AC_CustomControl_Backend
{
public:
    CustomControlHydrone(AC_CustomControl      &fe,
                               AP_AHRS_View*         &ahrs,
                               AC_AttitudeControl*   &atti,
                               AP_MotorsMulticopter* &motors,
                               //AP_InertialNav*       &inav,
                               float                  dt);

    void      reset()  override;
    Vector3f  update() override;

private:
    // Configurações PID
    static constexpr float kp_phi = 3000, ki_phi = 500, kd_phi = 1200;
    static constexpr float kp_theta = 3000, ki_theta = 500, kd_theta = 1200;
    static constexpr float kp_psi = 1200, ki_psi = 350, kd_psi = 600;
    static constexpr float MOTOR_MAX = 6000.0f;

    // Estados do controlador
    float iphi{}, itheta{}, ipsi{};
    float ephi_prev{}, etheta_prev{}, epsi_prev{};

    // Função auxiliar PID
    static float pid(float err, float& I, float& prev,
                    float kp, float ki, float kd,
                    float dt, float imax);
};
