//
#include "AC_CustomControl_config.h"
#include <AP_Logger/AP_Logger.h>
#include <AP_AHRS/AP_AHRS.h>

#if AP_CUSTOMCONTROL_PID_ENABLED

#include "AC_CustomControl_GainS.h"
#include "AC_AttitudeControl/AC_AttitudeControl_Multi.h"
#include <AP_Scheduler/AP_Scheduler.h>

const AP_Param::GroupInfo AC_CustomControl_GainS::var_info[] = {
    AP_GROUPINFO("GAIN", 1, AC_CustomControl_GainS, gain, 3000.0f),
    AP_GROUPEND
};

AC_CustomControl_GainS::AC_CustomControl_GainS(
        AC_CustomControl      &fe,
        AP_AHRS_View*         &ahrs,
        AC_AttitudeControl*   &atti,
        AP_MotorsMulticopter* &motors,
        float                  dt) :
    AC_CustomControl_Backend(fe, ahrs, atti, motors, dt)
{
    reset();
    AP_Param::setup_object_defaults(this, var_info);
}

void AC_CustomControl_GainS::reset()
{
    //ix=iy=iz=iphi=itheta=ipsi = 0;
    //ex_prev=ey_prev=ez_prev=ephi_prev=etheta_prev=epsi_prev = 0;
    iphi = itheta = ipsi = 0;
    ephi_prev = etheta_prev = epsi_prev = 0;
}

// Função PID
float AC_CustomControl_GainS::pid(float err,float& I,float& prev,
                                      float kp,float ki,float kd,
                                      float dt,float imax)
{
    I += err*dt;
    I  = constrain_float(I,-imax/ki, imax/ki);
    float D = (err-prev)/dt;
    prev = err;
    return kp*err + ki*I + kd*D;
}

Vector3f AC_CustomControl_GainS::update()
{
    const float dt = AP::scheduler().get_last_loop_time_s();
    
    Location loc;
    float relative_alt = 0.0f; // declara fora do if, valor inicial padrão
    //float latitude_deg = 0.0f;
    //float longitude_deg = 0.0f;

    if (_ahrs->get_location(loc)) {
        relative_alt = loc.relative_alt;// / 1.0e7f; // lon em graus
        //latitude_deg  = loc.lat / 1.0e7f;
        // loc.lng / 1.0e7f;
    }
    
    char msg[50];
    snprintf(msg, sizeof(msg), "Longitude: %.7f", relative_alt);
    //gcs().send_text(MAV_SEVERITY_INFO, "%s", msg);
    
    float z_atual_neg; // _neg porque é z para baixo
    _ahrs->get_relative_position_D_home(z_atual_neg);   // em metros, z para baixo positivo
    float z_atual = -z_atual_neg;
    
    float kp_phi;        float ki_phi;        float kd_phi;
    float kp_theta;      float ki_theta;      float kd_theta;
    float kp_psi;        float ki_psi;        float kd_psi;
    iphi = itheta = ipsi = 0;
    
    //kp_phi = gain * kp_phi_1;        ki_phi = gain * ki_phi_1;        kd_phi = gain * kd_phi_1;
    //kp_theta = gain * kp_theta_1;    ki_theta = gain * ki_theta_1;    kd_theta = gain * kd_theta_1;
    //kp_psi = gain * kp_psi_1;        ki_psi = gain * ki_psi_1;        kd_psi = gain * kd_psi_1;

    //z_atual = z_atual + 1;
    if (z_atual>40) {
        kp_phi = kp_phi_1;        ki_phi = ki_phi_1;        kd_phi = kd_phi_1;
        kp_theta = kp_theta_1;    ki_theta = ki_theta_1;    kd_theta = kd_theta_1;
        kp_psi = kp_psi_1;        ki_psi = ki_psi_1;        kd_psi = kd_psi_1;
	}
    if (z_atual<=40) {
        kp_phi = kp_phi_2;        ki_phi = ki_phi_2;        kd_phi = kd_phi_2;
        kp_theta = kp_theta_2;    ki_theta = ki_theta_2;    kd_theta = kd_theta_2;
        kp_psi = kp_psi_2;        ki_psi = ki_psi_2;        kd_psi = kd_psi_2;
	}
    
    Quaternion atual;
    _ahrs->get_quat_body_to_ned(atual);
    Vector3f atual_euler;
    atual.to_euler(atual_euler.x, atual_euler.y, atual_euler.z);

    Vector3f target_euler = _att_control->get_att_target_euler_rad(); 
    

    /* ── 3. PIDs Atitude ─────────────── */
    float tau_roll  = pid(target_euler.x   - atual_euler.x, iphi,   ephi_prev,
                          kp_phi,ki_phi,kd_phi, dt, 5000);
    float tau_pitch = pid(target_euler.y - atual_euler.y, itheta, etheta_prev,
                          kp_theta,ki_theta,kd_theta, dt, 5000);
    
    float yaw_error = target_euler.z - atual_euler.z;

    float tau_yaw = pid(yaw_error, ipsi, epsi_prev, kp_psi, ki_psi, kd_psi, dt, 2000);

    /* ── 4. Logica dos 4 motores ── */
    float m0 =   - tau_pitch + tau_yaw;
    float m1 =   + tau_roll  - tau_yaw;
    float m2 =   + tau_pitch + tau_yaw;
    float m3 =   - tau_roll  - tau_yaw;

    // Normaliza -1,-1. 
    Vector3f out;

    /*if (latitude_deg > -35.36){
        out.x = -(m1 - m3)/(2.0f*MOTOR_MAX);   // τroll  → −1…+1
    }
    else {
        out.x = (m1 - m3)/(2.0f*MOTOR_MAX);   // τroll  → −1…+1
    }*/
    
    out.x = (m1 - m3)/(2.0f*MOTOR_MAX);   // τroll  → −1…+1
    out.y = (m2 - m0)/(2.0f*MOTOR_MAX);   // τpitch
    out.z = (m0 - m1 + m2 - m3)/(4.0f*MOTOR_MAX); // τyaw
    out.x = constrain_float(out.x,-1,1);
    out.y = constrain_float(out.y,-1,1);
    out.z = constrain_float(out.z,-1,1);
    
    gcs().send_named_float("PWM1", out.x);

    return out;   
}

#endif
