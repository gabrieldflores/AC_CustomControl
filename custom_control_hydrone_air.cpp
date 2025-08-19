//
#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_PID_ENABLED

#include "custom_control_hydrone.h"
#include "AC_AttitudeControl/AC_AttitudeControl_Multi.h"
#include <AP_Scheduler/AP_Scheduler.h>
//

CustomControlHydrone::CustomControlHydrone(
        AC_CustomControl      &fe,
        AP_AHRS_View*         &ahrs,
        AC_AttitudeControl*   &atti,
        AP_MotorsMulticopter* &motors,
        //AP_InertialNav*       &inav, // testando pegar posicao
        float                  dt) :
    AC_CustomControl_Backend(fe, ahrs, atti, motors, dt)
{
    reset();
}

void CustomControlHydrone::reset()
{
    //ix=iy=iz=iphi=itheta=ipsi = 0;
    //ex_prev=ey_prev=ez_prev=ephi_prev=etheta_prev=epsi_prev = 0;
    iphi = itheta = ipsi = 0;
    ephi_prev = etheta_prev = epsi_prev = 0;
}

// Função PID
float CustomControlHydrone::pid(float err,float& I,float& prev,
                                      float kp,float ki,float kd,
                                      float dt,float imax)
{
    I += err*dt;
    I  = constrain_float(I,-imax/ki, imax/ki);
    float D = (err-prev)/dt;
    prev = err;
    return kp*err + ki*I + kd*D;
}

Vector3f CustomControlHydrone::update()
{
    const float dt = AP::scheduler().get_last_loop_time_s();
    
    /* ── 1. Leitura dos dados ─────────────────────── */

    //float roll_atual = _ahrs->get_roll_rad();
    //float pitch_atual = _ahrs->get_pitch_rad();
    //float yaw_atual = _ahrs->get_yaw_rad();
    // _get_secondary_attitude //comando para retornar ângulos atuais
    //Vector3f atual= _ahrs->_get_secondary_attitude
    
    //z_atual = _inav->get_position_z_up_cm();
    
    //Vector3f pos_atual;
    //_ahrs->get_relative_position_NED_home(pos_atual);
    //float z_atual = 0.0f;  
    //float z_atual_down;       
    float z_home;
    _ahrs->get_relative_position_D_home(z_home);  
                                
	//if (_ahrs->get_relative_position_D_home(z_atual_down)) {
    //    z_atual = -z_atual_down;               	
    //} 
    
    Quaternion atual;
    _ahrs->get_quat_body_to_ned(atual);
    Vector3f atual_euler;
    atual.to_euler(atual_euler.x, atual_euler.y, atual_euler.z);

    //Quaternion attitude_target = _atti_control->get_attitude_target_quat();
    
    // Converter quaternion target para Euler
    //Vector3f target_euler;
    //attitude_target.to_euler(target_euler.x, target_euler.y, target_euler.z);
    //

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

    /* ── 5. Normalização dos sinais de controle ── */
    // Normaliza Fz, por 4*motor_max, pois ele depende dos 4 motores
 
    //float Fz = (m0+m1+m2+m3)/4.0f / MOTOR_MAX;   // Normaliza 0-1
    //Fz = constrain_float(Fz,0,1);
    //_motors->set_throttle(Fz);

    // Normaliza -1,-1. 
    Vector3f out;
    //out.x = 0;
    //out.y = 0;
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
