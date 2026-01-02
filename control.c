#include "pch.h"

//#define _ATTITUDE_THETA_EST

#define ROLL_ANGLE_LIMIT 20.0f

static uint32_t total_control_surface = 0;


static PWM_TO_CONTROL_DEFLECTION control_surface_group[12];
static PWM_PACKET_UNALIGNED pwm_control;	
static CONTROL ctrl;
static float dT = 0.01f;
//static float dT_inv = 100.0f;
static COMMANDED_TARGET Target[MAXIMUM_WAYPOINT_NUMBER];
static LANDING_APPROACH Approach;
COMMAND_PATH Segment[16];


STACK control_task_stack[CONTROL_TASK_STACK];
void Control_Task(void *arg)
{
  //	FLIGHTSENSOR uStrain;
  //	ESTIMATION est;
  //	uint32_t manual_auto_mode_prev = manual_auto_mode;
  //	uint32_t mode_switching = manual_auto_mode ^ manual_auto_mode_prev;
  
  //	memset(&ctrl,0,sizeof(CONTROL));
  //	memset(&uStrain,0,sizeof(FLIGHTSENSOR));
  
  UINT32 mode_switching = 0;
  UINT32 auto_manual_prev = 0;
  UINT32 state_switching = 0;
  UINT32 state_prev = 0;
  UINT32 gps_capture_prev = 0;
  UINT32 roll_measurement_mode= ROLL_ESTIMATION;
  INT32 change_to_hold = 0; //0 : not change, 1 : change to hold
  F32 indicated_airspeed_control = 0.0f;
  F32 phi_control = 0.0f;
  F32 altitude_control = 0.0f;
  F32 accel_D = 0.0f;
  //	F32 phi_difference = 0.0f;
  //	UINT32 waypoint_update = 0;
  //	UINT32 waypoint_update_prev = 0;
  //	UINT32 waypoint_refresh = 0;
  INT32 Ns = 0; //Number of segments in the command path
  F32 dL = 1.0f;
  F32 L1 = 80.0f;
  F32 high_speed_protection_feedforward_elevator = 0.0f;
  INT32   idx_seg_found, idx_pt_found, idx_seg_near, idx_pt_near;
  //	INT32 reference_point_found = 0;
  GAIN gain;
  
  FILTER phi_filtered;
  FILTER L1_filter;
  FILTER phi_estimation_roll_rate;
  FILTER phi_estimation_yaw_rate;
  FILTER theta_estimation_pitch_rate;
  FILTER theta_estimation_accel_x;
  FILTER hdot_estimation_accel_z;
  FILTER hdot_estimation_vd;
  FILTER h_estimation_vD;
  FILTER h_estimation_altitude;
  FILTER vair_estimation_ax_g;
  
  ORB_POSITION position;
  ORB_ATTITUDE attitude;
  ORB_VELOCITY velocity;
  ORB_CONTROL control;
  ORB_COMMAND command;
  ORB_PWM pwm;
  ORB_PWM pwm_auto;
  ORB_MODE mode;
  ORB_TARGET target;
  ORB_AIRDATA airdata;
  ORB_ACCEL accel;
  ORB_GYRO gyro;
  ORB_ATTITUDE_EST attitude_est;
  ORB_WIND wind;
  ORB_BIAS bias;
  ORB_POSITION_EST position_est;
  ORB_VELOCITY_EST velocity_est;
  ORB_MISSION mission;
  
  F32 position_north_center_for_auto_crab = 0.0f;
  F32 position_east_center_for_auto_crab = 0.0f;
  
  
  
  Task_Start_Delay(3);
  dT = Get_Task_Period_Seconds();
  //	dT_inv = 1/dT;
  
  Approach.LATgnd = 37.604049;      // KAU Taxiway
  Approach.LONgnd = 126.865658;      // KAU Taxiway
  //        Approach.LATgnd = 37.604472;      // Grass near KAU Runway
  //        Approach.LONgnd = 126.864909;      // Grass near KAU Runway	
  //Approach.LATgnd       =  37.603617;      // KAU Main Runway 50m from Mark 14
  //Approach.LONgnd       = 126.865844;      // KAU Main Runway 50m from Mark 14
  
  
  Approach.Hgnd = 15.0f;
  Approach.psi_runway = -D2R32(43.3306f);
  Approach.gamma0 = D2R32(3.0f);
  Approach.gamma_initial = D2R32(3.0f);
  Approach.H_flare = 5.0f;
  Approach.H_thrust_cut = 0.5f*Approach.H_flare;    // was just 1 m
  Approach.alpha0 = 0.6f;
  Approach.Rs = 90.0f;
  Approach.Rf = 90.0f;
  Approach.Rabort = 100.0f;
  Approach.H_final_straight = 15.0f;    // This value may be changed if deep stall landing is enabled  in setup_landing_plan();
  Approach.S_vt_deep_stall = 20.0f;        // extension distance from landing point to virtual target under ground for Deep-Stall landing
  Approach.Vair_nominal_deep_stall = 7.5;         // nominal airspeed during deep stall for Pulsar
  Approach.gamma_air_nominal_deep_stall = -D2R32(37.5f);   // nominal flight path angle during deep stall
  Approach.L_straight = 100.0f;       // length of straight line just before deep stall
  Approach.gamma_straight = D2R32(3.0f);     // approximate flight path angle during gliding on straight path just before deep stall
  Approach.de_cmd_nominal_deep_stall = -D2R32(35.0f);   // nominal tail-plane (elevator) deflection for deep stall engagement
  Approach.dr_cmd_nominal_deep_stall = -D2R32(5.0f);    //
  Approach.V_before_deep_stall = 9.0f;
  Approach.dT_deep_stall = 3.0f;         // Time it takes for elevator to deflect to "de_cmd_nominal_deep_stall"  : 3.5 --> 2.0 (2018.3.7)  --> 3.0 (2018.4.9)
  
  
  memset(&gain,0,sizeof(GAIN));
  
  Initialize_Filter(&phi_filtered,5.0f,	0.0f,	dT,LPF);
  Initialize_Filter(&L1_filter,	1.0f,	L1,		dT,LPF);
  
  Orb_Advertise((PVOID)&position,TYPE_POSITION);
  Orb_Advertise((PVOID)&attitude,TYPE_ATTITUDE);
  Orb_Advertise((PVOID)&velocity,TYPE_VELOCITY);
  Orb_Advertise((PVOID)&control,TYPE_CONTROL);
  Orb_Advertise((PVOID)&mode,TYPE_MODE);
  Orb_Advertise((PVOID)&pwm,TYPE_PWM);
  Orb_Advertise((PVOID)&pwm_auto,TYPE_PWM_AUTO);
  Orb_Advertise((PVOID)&command,TYPE_COMMAND);
  Orb_Advertise((PVOID)&target,TYPE_TARGET);
  Orb_Advertise((PVOID)&airdata,TYPE_AIRDATA);
  Orb_Advertise((PVOID)&attitude_est,TYPE_ATTITUDE_EST);
  Orb_Advertise((PVOID)&accel,TYPE_ACCEL);
  Orb_Advertise((PVOID)&gyro,TYPE_GYRO);
  Orb_Advertise((PVOID)&wind,TYPE_WIND);
  Orb_Advertise((PVOID)&bias,TYPE_BIAS);
  Orb_Advertise((PVOID)&position_est,TYPE_POSITION_EST);
  Orb_Advertise((PVOID)&velocity_est,TYPE_VELOCITY_EST);
  Orb_Advertise((PVOID)&mission,TYPE_MISSION);
  
  Initialize_Filter(&phi_estimation_roll_rate,2.0f,0.0f,dT,HPF_INTEG);
  Initialize_Filter(&phi_estimation_yaw_rate,2.0f,0.0f,dT,LPF);
  Initialize_Filter(&theta_estimation_pitch_rate,4.0f,0.0f,dT,HPF_INTEG);
  Initialize_Filter(&theta_estimation_accel_x,4.0f,0.0f,dT,LPF);
  Initialize_Filter(&hdot_estimation_accel_z,2.0f,0.0f,dT,HPF_INTEG);
  Initialize_Filter(&hdot_estimation_vd,2.0f,0.0f,dT,LPF);
  Initialize_Filter(&h_estimation_vD,2.0f,0.0f,dT,HPF_INTEG);
  Initialize_Filter(&h_estimation_altitude,2.0f,0.0f,dT,LPF);
  Initialize_Filter(&vair_estimation_ax_g,0.5f,0.0f,dT,HPF_INTEG);
  
  
  
  //maximum angle, minimum angle, pwm value at maximum angle, pwm value at minimum angle, neutral pwm value, pwm channel number
  Initialize_Control_Surface(AILERON,30.0f,-30.0f, 1900.0f, 1100.0f, 1500.0f, PWM_CHANNEL_1);
  Initialize_Control_Surface(ELEVATOR,11.0f,-14.0f, 1324.0f, 1791.0f, 1520.0f, PWM_CHANNEL_2);
  Initialize_Control_Surface(THROTTLE,1.0f,0.0f, 1900.0f, 1098.0f, 1520.0f, PWM_CHANNEL_3);
  Initialize_Control_Surface(RUDDER,18.0f,-22.0f, 1136.0f, 1892.0f, 1514.0f, PWM_CHANNEL_4);
  
  auto_manual_prev = mode.auto_manual;
  
  while(1)
  {
    Orb_Subscribe((PVOID)&position);
    Orb_Subscribe((PVOID)&attitude);
    Orb_Subscribe((PVOID)&velocity);
    Orb_Subscribe((PVOID)&pwm);
    Orb_Subscribe((PVOID)&mode);
    Orb_Subscribe((PVOID)&target);
    Orb_Subscribe((PVOID)&command);
    Orb_Subscribe((PVOID)&airdata);
    Orb_Subscribe((PVOID)&accel);
    Orb_Subscribe((PVOID)&gyro);
    Orb_Subscribe((PVOID)&wind);
    Orb_Subscribe((PVOID)&bias);
    Orb_Subscribe((PVOID)&mission);
    if(mode.waypoint_update==1)
    {
      memcpy(&Target[0],&target.target[0],sizeof(COMMANDED_TARGET)*target.number_of_waypoints);
    }
    
    pwm_control.pwm_channel_1 = pwm.packet.pwm_channel_1;
    pwm_control.pwm_channel_2 = pwm.packet.pwm_channel_2;
    pwm_control.pwm_channel_3 = pwm.packet.pwm_channel_3;
    pwm_control.pwm_channel_4 = pwm.packet.pwm_channel_4;
    pwm_control.pwm_channel_5 = pwm.packet.pwm_channel_5;
    pwm_control.pwm_channel_6 = pwm.packet.pwm_channel_6;
    pwm_control.pwm_channel_7 = pwm.packet.pwm_channel_7;
    pwm_control.pwm_channel_8 = pwm.packet.pwm_channel_8;
    pwm_control.pwm_channel_9 = pwm.packet.pwm_channel_9;
    pwm_control.pwm_channel_10 = pwm.packet.pwm_channel_10;
    pwm_control.pwm_channel_11 = pwm.packet.pwm_channel_11;
    pwm_control.pwm_channel_12 = pwm.packet.pwm_channel_12;
    
    Convert_PWM_To_Angle();
    
    if(position.gps_capture!=RESET && gps_capture_prev ==0)
    {
      command.altitude_ground = position.alitude;
      target.number_of_waypoints=Setup_Target_Points(1,position.latitude_reference,position.longitude_reference);
      memcpy(&target.target[0],&Target[0],sizeof(COMMANDED_TARGET)*target.number_of_waypoints);
    }
    gps_capture_prev=position.gps_capture;
    
    
    //auto-manual switching detection
    mode.auto_manual = pwm.manual_auto_mode;
    mode_switching = mode.auto_manual^auto_manual_prev;
    auto_manual_prev = mode.auto_manual;
    
    
    mode.micro_sd_flag = Set_Micro_SD_State_From_Dial((UINT32)pwm_control.pwm_channel_7);
    //get state from dial position
    if(mode_switching)
    {
      mode.state = Get_State_From_Dial((UINT32)pwm_control.pwm_channel_7,mode_switching);
      switch(mode.auto_manual)
      {
      case AUTO:
        break;
      case MANUAL:
        mode.state = ZERO_STATE;
        break;
      }
    }
    state_switching = mode.state^state_prev;
    state_prev = mode.state;
    
    gyro.p = gyro.p-bias.p_bias;
    gyro.q = gyro.q-bias.q_bias;
    gyro.r = gyro.r-bias.r_bias;
    
    indicated_airspeed_control = airdata.indicated_airspeed;//+Filter(&vair_estimation_ax_g,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est));
    
    
    Set_Control_Gain(indicated_airspeed_control,&gain,40.0f,245.0f,Get_Dial_Position((UINT32)pwm_control.pwm_channel_7));//-bias.p_bias-bias.r_bias
    attitude_est.phi_est = Filter(&phi_estimation_roll_rate,gyro.p) + indicated_airspeed_control*GRAVITY_ACCELERATION_DIV_FLOAT*Filter(&phi_estimation_yaw_rate,gyro.r);
    //		phi_difference = fabsf(attitude_est.phi_est-attitude.phi);
    //		if(phi_difference>D2R32(30.0f) && roll_measurement_mode == ROLL_ESTIMATION)
    //		{
    //			roll_measurement_mode = ROLL_SENSOR;
    //		}
    //		if(phi_difference<D2R32(25.0f) && roll_measurement_mode == ROLL_SENSOR)
    //		{
    //			roll_measurement_mode = ROLL_ESTIMATION;
    //		}
    
    switch(roll_measurement_mode)
    {
    case ROLL_SENSOR:
      phi_control = attitude.phi;
      break;
    case ROLL_ESTIMATION:
      phi_control = attitude_est.phi_est;
      break;
    }
    
#ifdef _ATTITUDE_THETA_EST
    if(fabsf(accel.x)<GRAVITY_ACCELERATION_FLOAT)
    {
      
      attitude_est.theta_est = Filter(&theta_estimation_pitch_rate,
                                      (gyro.q-bias.q_bias)*cosf(phi_control)-gyro.r*sinf(phi_control))+
        Filter(&theta_estimation_accel_x,asinf(-accel.x/accel.z));
    }
#else
    attitude_est.theta_est = attitude.theta;
#endif
    
    attitude_est.psi_est = atan2f(velocity.velocity_east-wind.wind_east,velocity.velocity_north-wind.wind_north);   // 기수각 추정
    attitude_est.psi_est = unwrap(attitude_est.psi_est);
    
    
    body2ned_Z(accel.x,accel.y,accel.z,attitude_est.phi_est,attitude_est.theta_est,&accel_D);
    accel_D = accel_D+GRAVITY_ACCELERATION_FLOAT;
    //		FILTER hdot_estimation_accel_z;
    //	FILTER hdot_estimation_vd;
    //	FILTER h_estimation_vD;
    //	FILTER h_estimatino_altitude;
    
    velocity_est.velocity_down_est = Filter(&hdot_estimation_vd,velocity.velocity_down)+Filter(&hdot_estimation_accel_z,accel_D);
    position_est.position_down_est = Filter(&h_estimation_vD,velocity_est.velocity_down_est)+Filter(&h_estimation_altitude,-position.alitude);
    altitude_control = -position_est.position_down_est;
    
    Filter(&phi_filtered,phi_control);
    L1 = Filter(&L1_filter,8.0f*velocity.speed_over_ground);
    command.nonlinear_guidance_logic_l1 = L1;
    if(state_switching)
    {
      target.reference_point_found = 0;
      if(position.alitude<115.0f)
      {
        command.altitude_command = 115.0f;
      }
      else
      {
        command.altitude_command = position.alitude;
      }
      
      command.altitude_command_update = command.altitude_command;
      command.airspeed_command = indicated_airspeed_control;
      command.airspeed_command_update = AIRSPEED_NOMINAL;
      switch(mode.state)
      {
      case GROUND_ACCEL:
        
        break;
      case WAYPOINT_CIRCUM:
        break;
      case AUTO_CRAB:
        Convert_LL_to_NE(target.target[target.current_waypoint_number].latitude,
                         target.target[target.current_waypoint_number].longitude,
                         &target.target[target.current_waypoint_number].position_north, 
                         &target.target[target.current_waypoint_number].position_east, 
                         position.latitude_reference, position.longitude_reference);
        
        
        position_north_center_for_auto_crab = target.target[target.current_waypoint_number].position_north;
        position_east_center_for_auto_crab = target.target[target.current_waypoint_number].position_east;
        command.altitude_command = position.alitude;
        break;
      case INITIAL_APPROACH:
      retry_landing_plan:
        command.airspeed_command = AIRSPEED_LANDING;
        command.airspeed_command_update = AIRSPEED_LANDING;
        Convert_LL_to_NE(Approach.LATgnd, Approach.LONgnd, &Approach.pNgnd, &Approach.pEgnd, position.latitude_reference, position.longitude_reference);
        Approach.H_at_start = position.alitude;
        Approach.gamma_initial = Approach.gamma0; // + 1.0*D2R; //temp_delta_gamma;
        setup_landing_plan(position.position_north, position.position_east, position.alitude, 
                           velocity.velocity_north, velocity.velocity_east, 
                           wind.wind_north, wind.wind_east, 
                           command.airspeed_command, phi_filtered.out);
        Ns = setup_path(3, Approach.PSIs_best, Approach.StartDirection, Approach.L_best, Approach.PSIf_best, Approach.FinishDirection, Approach.Rs, Approach.Rf);
        generate_segment_info(position.position_north, position.position_east, 0.0, 
                              velocity.velocity_north, velocity.velocity_east, 0.0, 
                              Ns, dL);
        idx_seg_found = 0;
        idx_pt_found = 0;
        break;
      case FINAL_APPROACH:
        break;
      case RETRY_LANDING_PLAN:
        mode.state = INITIAL_APPROACH;
        state_prev = mode.state;
        goto retry_landing_plan;
        break;
      }
    }
    if(attitude.ahrs_status == AHRS_NOT_VALID)
    {
      mode.auto_manual = MANUAL;
    }
    
    
    
    switch(mode.auto_manual)
    {
    case MANUAL:		
      target.reference_point_found = 0;
      ctrl.da_cmd = ctrl.da_from_rc;
      ctrl.de_cmd = ctrl.de_from_rc;
      ctrl.dr_cmd = ctrl.dr_from_rc;
      ctrl.pow_cmd = ctrl.pow_from_rc;
      break;
    case AUTO:
      if(indicated_airspeed_control > 16.0f)
      {
        if(high_speed_protection_feedforward_elevator > D2R32(-3.0f))
        {
          high_speed_protection_feedforward_elevator = high_speed_protection_feedforward_elevator + D2R32(-0.5f)*dT;
        }
      }
      else
      {
        high_speed_protection_feedforward_elevator = 0.0f;
      }	
      switch(mode.state)
      {
      case ZERO_STATE:
        ctrl.da_cmd = ctrl.da_from_rc;
        ctrl.pow_cmd = ctrl.pow_from_rc;
        if(attitude.ahrs_status == AHRS_VALID)
        {
          command.phi_command = -ctrl.dr_from_rc*1.5f;
          command.theta_command = -ctrl.de_from_rc*1.5f+D2R32(5.6f);
          ctrl.dr_cmd=Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p,mode_switching, ctrl.dr_cmd);
          ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd, 0.0f);
        }
        else
        {
          ctrl.dr_cmd = ctrl.dr_from_rc;
          ctrl.de_cmd = ctrl.de_from_rc;
        }
        break;
      case GROUND_ACCEL:
        command.phi_command = 0.0f;
        command.theta_command = D2R32(5.0f);
        ctrl.dr_cmd=Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, mode_switching, ctrl.dr_cmd);
        ctrl.pow_cmd = Rate_Limit_Power_Command(1.0,mode_switching,dT);
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd,high_speed_protection_feedforward_elevator);
        if(indicated_airspeed_control>10.0f)
        {
          mode.state = TAKEOFF_ASCEND;
        }
        break;
      case TAKEOFF_ASCEND:
        command.phi_command = 0.0f;
        command.theta_command = D2R32(10.0f);
        ctrl.pow_cmd = 1.0f;
        ctrl.dr_cmd=Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, 0, ctrl.dr_cmd);
        ctrl.de_cmd = Theta_Tracking(command.theta_command,attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd,high_speed_protection_feedforward_elevator);
        if(position.alitude>command.altitude_ground+10)
        {
          mode.state = WAYPOINT_CIRCUM;
        }
        break;
      case WAYPOINT_CIRCUM:
        target.current_waypoint_number = Waypoint_Circum_Navigation(target.number_of_waypoints,position.latitude,position.longitude,
                                                                    position.position_north,position.position_east,
                                                                    velocity.velocity_north,velocity.velocity_east,
                                                                    state_switching | mode.waypoint_update,
                                                                    Get_System_Time(),
                                                                    &command.sin_eta,
                                                                    indicated_airspeed_control,
                                                                    wind.wind_north,wind.wind_east,
                                                                    gain.kpsic_p,
                                                                    command.altitude_command-altitude_control,
                                                                    &command.phi_command,&command.psi_course_command,&command.altitude_command,position.alitude);
        if(mode.waypoint_update==1)
        {
          mode.waypoint_update = 0;
        }
        if(target.current_waypoint_number == target.number_of_waypoints)
        {
          mode.state = CIRCLE_AROUND_HOME;
        }
        command.altitude_command = Rate_Limit_H_Cmd(command.altitude_command_update,mode.altitude_command_update | state_switching,altitude_control,dT);
        
        mode.current_waypoint_number = target.current_waypoint_number;
        command.airspeed_command = Rate_Limit_Vair_Cmd(command.airspeed_command_update,mode.airspeed_command_update | state_switching,indicated_airspeed_control,dT);
        
        command.theta_command = Speed_Tracking_A(command.airspeed_command,indicated_airspeed_control,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est),gain.kv_p,gain.kv_i,gain.kv_d,state_switching,command.theta_command);
        
        ctrl.pow_cmd = Altitude_Tracking_A(command.altitude_command,altitude_control,gain.kalt_p,gain.kalt_i,
                                           state_switching | mode.altitude_command_update,ctrl.pow_cmd,indicated_airspeed_control,1.0f,0.15f);
        
        
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd, high_speed_protection_feedforward_elevator);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, 0, ctrl.dr_cmd);
        mode.altitude_command_update = 0;
        mode.airspeed_command_update = 0;
        
        
        
        break;
      case MISSION:
        target.current_waypoint_number = Waypoint_Mission_Navigation(mission.total_number_of_waypoints,
                                                                     position.latitude, position.longitude,
                                                                     velocity.velocity_north, velocity.velocity_east,
                                                                     mission.latitude, mission.longitude,
                                                                     &command.phi_command, &command.psi_course_command,
                                                                     gain.kpsic_p,
                                                                     mode.is_mission_updated,
                                                                     mode.mission_end_point_setting,
                                                                     &change_to_hold);
        if(change_to_hold==1)
        {
          mode.state = HOLD;
          change_to_hold = 0;
        }
        command.altitude_command = Rate_Limit_H_Cmd(command.altitude_command_update,mode.altitude_command_update | state_switching,altitude_control,dT);
        
        mode.current_waypoint_number = target.current_waypoint_number;
        command.airspeed_command = Rate_Limit_Vair_Cmd(command.airspeed_command_update,mode.airspeed_command_update | state_switching,indicated_airspeed_control,dT);
        
        command.theta_command = Speed_Tracking_A(command.airspeed_command,indicated_airspeed_control,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est),gain.kv_p,gain.kv_i,gain.kv_d,state_switching,command.theta_command);
        
        ctrl.pow_cmd = Altitude_Tracking_A(command.altitude_command,altitude_control,gain.kalt_p,gain.kalt_i,
                                           state_switching | mode.altitude_command_update,ctrl.pow_cmd,indicated_airspeed_control,1.0f,0.15f);
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd, high_speed_protection_feedforward_elevator);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, 0, ctrl.dr_cmd);
        
        mode.altitude_command_update = 0;
        mode.airspeed_command_update = 0;
        break;
      case HOLD:
        Circum_Hold_Navigation(position.position_north, position.position_east,
                               velocity.velocity_north, velocity.velocity_east,
                               wind.wind_north,wind.wind_east,
                               &command.phi_command, &command.sin_eta,
                               state_switching);
        command.altitude_command = Rate_Limit_H_Cmd(command.altitude_command_update,mode.altitude_command_update | state_switching,altitude_control,dT);
        
        mode.current_waypoint_number = target.current_waypoint_number;
        command.airspeed_command = Rate_Limit_Vair_Cmd(command.airspeed_command_update,mode.airspeed_command_update | state_switching,indicated_airspeed_control,dT);
        
        command.theta_command = Speed_Tracking_A(command.airspeed_command,indicated_airspeed_control,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est),gain.kv_p,gain.kv_i,gain.kv_d,state_switching,command.theta_command);
        
        ctrl.pow_cmd = Altitude_Tracking_A(command.altitude_command,altitude_control,gain.kalt_p,gain.kalt_i,
                                           state_switching | mode.altitude_command_update,ctrl.pow_cmd,indicated_airspeed_control,1.0f,0.15f);
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd, high_speed_protection_feedforward_elevator);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, 0, ctrl.dr_cmd);
        
        mode.altitude_command_update = 0;
        mode.airspeed_command_update = 0;
        break;
      case AUTO_CRAB:	 
        command.phi_command = Create_Phi_Cmd_Under_Strong_Wind(position_north_center_for_auto_crab,position_east_center_for_auto_crab,
                                                               position.position_north,position.position_east,
                                                               velocity.velocity_north,velocity.velocity_east,
                                                               atan2f(wind.wind_east,wind.wind_north),
                                                               state_switching,
                                                               &target.current_latitude,&target.current_longitude,
                                                               position.latitude_reference,position.longitude_reference,
                                                               gain.kpsic_p,&command.psi_course_command);
        command.altitude_command = Rate_Limit_H_Cmd(command.altitude_command_update,mode.altitude_command_update | state_switching,altitude_control,dT);
        
        command.airspeed_command = Rate_Limit_Vair_Cmd(command.airspeed_command_update,mode.airspeed_command_update | state_switching,indicated_airspeed_control,dT);
        
        
        ctrl.pow_cmd = Altitude_Tracking_A(command.altitude_command,altitude_control,gain.kalt_p,gain.kalt_i,
                                           state_switching | mode.altitude_command_update,ctrl.pow_cmd,indicated_airspeed_control,1.0f,0.15f);
        
        command.theta_command = Speed_Tracking_A(command.airspeed_command,indicated_airspeed_control,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est),gain.kv_p,gain.kv_i,gain.kv_d,state_switching,command.theta_command);
        
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd, high_speed_protection_feedforward_elevator);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d, gain.kr_p, 0, ctrl.dr_cmd);
        mode.altitude_command_update = 0;	
        mode.airspeed_command_update = 0;
        
        break;
        
      case CIRCLE_AROUND_HOME:
        break;
        
      case INITIAL_APPROACH:
        target.reference_point_found = nonlinear_path_following_guidance(&command.an_command, &idx_seg_found, &idx_pt_found, Ns, dL, L1, 
                                                                         position.position_north, position.position_east, 
                                                                         velocity.velocity_north, velocity.velocity_east, 
                                                                         attitude.psi_course, 
                                                                         &target.reference_position_north, &target.reference_position_east,
                                                                         &idx_seg_near, &idx_pt_near);
        command.phi_command = Convert_An_cmd_to_Phi_Cmd(command.an_command,velocity.speed_over_ground,indicated_airspeed_control,wind.wind);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d,gain.kr_p, 0, ctrl.dr_cmd);
        
        switch(idx_seg_found)
        {
        case 0:
          Approach.D_remaining = Approach.Rf*fabs(Approach.PSIf_best) + Approach.L_best + (Approach.Rs*fabs(Approach.PSIs_best) - dL*((float)idx_pt_found)) + L1;
          break;
        case 1:
          Approach.D_remaining = Approach.Rf*fabs(Approach.PSIf_best) + (Approach.L_best - dL*((float)idx_pt_found)) + L1;
          break;
        case 2:
          Approach.D_remaining = (Approach.Rf*fabs(Approach.PSIf_best) - dL*((float)idx_pt_found)) + L1;
          break;
        case 3:
          Approach.D_remaining = L1 - dL*((float)idx_pt_found);
          break;
        }
        Approach.H_above_gnd_cmd = Approach.H_final_straight + Approach.D_remaining*tanf(Approach.gamma_initial);   // height above ground based on the triangle
        command.altitude_command = Approach.Hgnd + Approach.H_above_gnd_cmd;
        if (command.altitude_command > Approach.H_at_start)
        {
          command.altitude_command = Approach.H_at_start;
          Approach.H_above_gnd_cmd = Approach.H_at_start - Approach.Hgnd;
        }
        command.airspeed_command = Rate_Limit_Vair_Cmd(command.airspeed_command_update,mode.airspeed_command_update | state_switching,indicated_airspeed_control,dT);
        mode.airspeed_command_update = 0;
        
        command.theta_command = Speed_Tracking_A(command.airspeed_command,indicated_airspeed_control,accel.x-GRAVITY_ACCELERATION_FLOAT*sinf(attitude_est.theta_est),gain.kv_p,gain.kv_i,gain.kv_d,state_switching,command.theta_command);
        ctrl.pow_cmd = Altitude_Tracking_A(command.altitude_command,altitude_control,gain.kalt_p,gain.kalt_i,state_switching,ctrl.pow_cmd,indicated_airspeed_control,1.0f,0.15f);
        ctrl.de_cmd = Theta_Tracking(command.theta_command, attitude_est.theta_est, gyro.q, gain.ktheta_p, gain.ktheta_i, gain.kq_p, mode_switching, ctrl.de_cmd,high_speed_protection_feedforward_elevator);
        if (Approach.D_remaining < 0.0f)
        {
          mode.state = FINAL_APPROACH;
          
        }
        if(target.reference_point_found!=1)
        {
          mode.state = RETRY_LANDING_PLAN;
        }
        break;
      case FINAL_APPROACH:
        target.reference_point_found = nonlinear_path_following_guidance(&command.an_command, &idx_seg_found, &idx_pt_found, Ns, dL, L1, 
                                                                         position.position_north, position.position_east, 
                                                                         velocity.velocity_north, velocity.velocity_east, 
                                                                         attitude.psi_course, 
                                                                         &target.reference_position_north, &target.reference_position_east,
                                                                         &idx_seg_near, &idx_pt_near);
        command.phi_command = Convert_An_cmd_to_Phi_Cmd(command.an_command,velocity.speed_over_ground,indicated_airspeed_control,wind.wind);
        ctrl.dr_cmd = Phi_Tracking(command.phi_command, phi_control, gyro.p, gyro.r, gain.kphi_p, gain.kphi_i, gain.kphi_d,gain.kr_p, 0, ctrl.dr_cmd);
        
        break;
      }
      break;
    }
    
    
    Convert_Angle_To_PWM();
    pwm_auto.packet.pwm_header_msb = 0x7e;
    pwm_auto.packet.pwm_header_lsb = 0x81;
    
    pwm_auto.packet.pwm_channel_1 = pwm_control.pwm_channel_1;
    pwm_auto.packet.pwm_channel_2 = pwm_control.pwm_channel_2;
    pwm_auto.packet.pwm_channel_3 = pwm_control.pwm_channel_3;
    pwm_auto.packet.pwm_channel_4 = pwm_control.pwm_channel_4;
    pwm_auto.packet.pwm_channel_5 = pwm_control.pwm_channel_5;
    pwm_auto.packet.pwm_channel_6 = pwm_control.pwm_channel_6;
    pwm_auto.packet.pwm_channel_7 = pwm_control.pwm_channel_7;
    pwm_auto.packet.pwm_channel_8 = pwm_control.pwm_channel_8;
    pwm_auto.packet.pwm_channel_9 = pwm_control.pwm_channel_9;
    pwm_auto.packet.pwm_channel_10 = pwm_control.pwm_channel_10;
    pwm_auto.packet.pwm_channel_11 = pwm_control.pwm_channel_11;
    pwm_auto.packet.pwm_channel_12 = pwm_control.pwm_channel_12;
    
    PWM_Packet_Generate_Checksum((uint8_t*)&pwm_auto.packet);
    
    control.aileron = ctrl.da_cmd;
    control.elevator = ctrl.de_cmd;
    control.throttle = ctrl.pow_cmd;
    control.rudder = ctrl.dr_cmd;
    
    if(mode.is_mission_updated !=0 && mode.state==MISSION)
    {
      mode.is_mission_updated = 0;
    }
    
    Orb_Publish((PVOID)&pwm_auto);
    Orb_Publish((PVOID)&target);
    Orb_Publish((PVOID)&command);
    Orb_Publish((PVOID)&mode);
    Orb_Publish((PVOID)&control);
    Orb_Publish((PVOID)&attitude_est);
    Orb_Publish((PVOID)&position_est);
    Orb_Publish((PVOID)&velocity_est);
    
    //printf("%d %d %d\r\n",(INT32)(ctrl.de_cmd*R2D_FLOAT),(INT32)(ctrl.pow_cmd*R2D_FLOAT),(INT32)(ctrl.dr_cmd*R2D_FLOAT));
    
    ////do not erase.
    /*		ENTER_CRITICALSECTION();
    memcpy((void*)&pwm_control,(void*)&pwm_packet_share,sizeof(PWM_PACKET_UNALIGNED));
    memcpy((void*)&uStrain,(void*)&ahrs_data,sizeof(FLIGHTSENSOR));
    memcpy((void*)&est,(void*)&estimation,sizeof(ESTIMATION));
    LEAVE_CRITICALSECTION();
    
    Convert_PWM_To_Angle();
    
    mode_switching = manual_auto_mode ^ manual_auto_mode_prev;
    manual_auto_mode_prev = manual_auto_mode;
    
    switch(manual_auto_mode)
    {
  case MANUAL:
    ctrl.da_cmd = ctrl.da_from_rc;
    ctrl.de_cmd = ctrl.de_from_rc;
    ctrl.dr_cmd = ctrl.dr_from_rc;
    ctrl.pow_cmd = ctrl.pow_from_rc;
    break;
    
  case AUTO:
    switch(state)
    {
  case ZERO_STATE:
    ctrl.pow_cmd = 0.0f;
    ctrl.da_cmd = 0.0f;
    ctrl.dr_cmd = 0.0f;
    ctrl.de_cmd = 0.0f;
    break;
    default:
    ctrl.theta_cmd = ctrl.de_from_rc;
    ctrl.phi_cmd = ctrl.da_from_rc;
    ctrl.de_cmd = Theta_Tracking(ctrl.theta_cmd,uStrain.theta,uStrain.Q_Rps,0.7f,0.1f,0.01f,mode_switching,ctrl.de_cmd);
    ctrl.da_cmd = Phi_Tracking( ctrl.phi_cmd, est.phi, uStrain.P_Rps, uStrain.R_Rps, 0.7f, 0.7f, 0.01f, mode_switching, ctrl.de_cmd);
    ctrl.dr_cmd = ctrl.dr_from_rc;
    ctrl.pow_cmd = ctrl.pow_from_rc;
    break;
  }
    break;
  }
    Convert_Angle_To_PWM();
    Send_PWM();*/
    
    Wait_Task();
  }
}

UINT32 Set_Micro_SD_State_From_Dial(UINT32 dial_pwm)
{
  static UINT32 dial_position = DIAL_POSITION_6;
  static UINT32 micro_sd_state = MICRO_SD_ENABLE;
  if(dial_pwm < SEVEN)
  {
    dial_position = DIAL_POSITION_0;
  }
  else
  {
    dial_position = DIAL_POSITION_6;
  }
  
  switch(dial_position)
  {
  case DIAL_POSITION_0:
    micro_sd_state = MICRO_SD_DISABLE;
    break;
  case DIAL_POSITION_6:
    micro_sd_state = MICRO_SD_ENABLE;
    break;
  default:
    micro_sd_state = MICRO_SD_ENABLE;
    break;
  }
  return micro_sd_state;
}


UINT32 Get_State_From_Dial(UINT32 dial_pwm, UINT32 mode_switching)
{
  UINT32 dial_position = DIAL_POSITION_0;
  UINT32 state = ZERO_STATE;
  if(dial_pwm >=SEVEN && dial_pwm<EIGHT)
  {
    dial_position = DIAL_POSITION_0;
  }
  else if(dial_pwm>=EIGHT && dial_pwm<TEN)
  {
    dial_position = DIAL_POSITION_1;
  }
  else if(dial_pwm>=TEN && dial_pwm<ELEVEN)
  {
    dial_position = DIAL_POSITION_2;
  }
  else if(dial_pwm>=ELEVEN && dial_pwm<ONE)
  {
    dial_position = DIAL_POSITION_3;
  }
  else if(dial_pwm>=ONE && dial_pwm<TWO)
  {
    dial_position = DIAL_POSITION_4;
  }
  else if(dial_pwm>=TWO && dial_pwm<FOUR)
  {
    dial_position = DIAL_POSITION_5;
  }
  else
  {
    dial_position = DIAL_POSITION_6;
  }
  if(mode_switching!=0)
  {
    switch(dial_position)
    {
    case DIAL_POSITION_0:
      state = ZERO_STATE;
      break;
    case DIAL_POSITION_1:
      state = ZERO_STATE;
      break;
    case DIAL_POSITION_2:
      state = WAYPOINT_CIRCUM;
      break;
    case DIAL_POSITION_3:
      state = AUTO_CRAB;
      break;
    case DIAL_POSITION_4:
      state = WAYPOINT_CIRCUM;
      break;
    case DIAL_POSITION_5:
      state = INITIAL_APPROACH;
      break;
    case DIAL_POSITION_6:
      state = ZERO_STATE;
      break;
    default:
      state = ZERO_STATE;
      break;
    }
  }
  return state;
}

UINT32 Get_Dial_Position(UINT32 dial_pwm)
{
  UINT32 dial_position = 0;
  if(dial_pwm >=SEVEN && dial_pwm<EIGHT)
  {
    dial_position = DIAL_POSITION_0;
  }
  else if(dial_pwm>=EIGHT && dial_pwm<TEN)
  {
    dial_position = DIAL_POSITION_1;
  }
  else if(dial_pwm>=TEN && dial_pwm<ELEVEN)
  {
    dial_position = DIAL_POSITION_2;
  }
  else if(dial_pwm>=ELEVEN && dial_pwm<ONE)
  {
    dial_position = DIAL_POSITION_3;
  }
  else if(dial_pwm>=ONE && dial_pwm<TWO)
  {
    dial_position = DIAL_POSITION_4;
  }
  else if(dial_pwm>=TWO && dial_pwm<FOUR)
  {
    dial_position = DIAL_POSITION_5;
  }
  else
  {
    dial_position = DIAL_POSITION_6;
  }
  return dial_position;
}

void Initialize_Control_Surface(CONTROL_SURFACE surface_type,
                                float positive_angle_degree, float negative_angle_degree,
                                float positive_angle_pwm, float negative_angle_pwm, float neutral_pwm, PWM_CHANNEL_ENUM pwm_channel)
{	
  PWM_TO_CONTROL_DEFLECTION *deflection;
  deflection = (PWM_TO_CONTROL_DEFLECTION *)&control_surface_group[total_control_surface];
  
  deflection->control_surface_type = surface_type;
  
  if(surface_type != THROTTLE)
  {
    deflection->positive_angle_radian = positive_angle_degree*D2R_FLOAT;
    deflection->negative_angle_radian = negative_angle_degree*D2R_FLOAT;
    deflection->positive_angle_pwm = positive_angle_pwm;
    deflection->negative_angle_pwm = negative_angle_pwm;
    deflection->neutral_pwm = neutral_pwm;
    
    deflection->positive_control_to_pwm_gradient = (deflection->positive_angle_pwm - deflection->neutral_pwm)/deflection->positive_angle_radian;	
    deflection->negative_control_to_pwm_gradient = (deflection->negative_angle_pwm-deflection->neutral_pwm)/deflection->negative_angle_radian;
    
    if(positive_angle_pwm>negative_angle_pwm)
    {
      deflection->direction = NORMAL;
      deflection->positive_pwm_to_positive_control_gradient = (deflection->positive_angle_radian)/(deflection->positive_angle_pwm-deflection->neutral_pwm);
      deflection->negative_pwm_to_negative_control_gradient = (deflection->negative_angle_radian)/(deflection->negative_angle_pwm-deflection->neutral_pwm);
    }
    if(positive_angle_pwm<negative_angle_pwm)
    {
      deflection->direction = REVERSE;
      deflection->negative_pwm_to_positive_control_gradient = (deflection->positive_angle_radian)/(deflection->positive_angle_pwm-deflection->neutral_pwm);
      deflection->positive_pwm_to_negative_control_gradient = (deflection->negative_angle_radian)/(deflection->negative_angle_pwm-deflection->neutral_pwm);
    }
  }
  else
  {
    deflection->neutral_pwm = (positive_angle_pwm+negative_angle_pwm)*0.5f;
    deflection->positive_angle_radian = positive_angle_degree;
    deflection->negative_angle_radian = negative_angle_degree;
    deflection->positive_angle_pwm = positive_angle_pwm;
    deflection->negative_angle_pwm = negative_angle_pwm;
    deflection->direction = NORMAL;
    deflection->positive_pwm_to_positive_control_gradient = (deflection->positive_angle_radian-0.5)/(deflection->positive_angle_pwm-deflection->neutral_pwm);
    deflection->negative_pwm_to_negative_control_gradient = (deflection->negative_angle_radian-0.5)/(deflection->negative_angle_pwm-deflection->neutral_pwm);
    deflection->positive_control_to_pwm_gradient = 1/deflection->positive_pwm_to_positive_control_gradient;
  }
  
  switch(pwm_channel)
  {
  case PWM_CHANNEL_1:
    deflection->pwm_channel = &pwm_control.pwm_channel_1;
    break;
  case PWM_CHANNEL_2:
    deflection->pwm_channel = &pwm_control.pwm_channel_2;
    break;
  case PWM_CHANNEL_3:
    deflection->pwm_channel = &pwm_control.pwm_channel_3;
    break;
  case PWM_CHANNEL_4:
    deflection->pwm_channel = &pwm_control.pwm_channel_4;
    break;
  case PWM_CHANNEL_5:
    deflection->pwm_channel = &pwm_control.pwm_channel_5;
    break;
  case PWM_CHANNEL_6:
    deflection->pwm_channel = &pwm_control.pwm_channel_6;
    break;
  case PWM_CHANNEL_7:
    deflection->pwm_channel = &pwm_control.pwm_channel_7;
    break;
  case PWM_CHANNEL_8:
    deflection->pwm_channel = &pwm_control.pwm_channel_8;
    break;
  case PWM_CHANNEL_9:
    deflection->pwm_channel = &pwm_control.pwm_channel_9;
    break;
  case PWM_CHANNEL_10:
    deflection->pwm_channel = &pwm_control.pwm_channel_10;
    break;
  case PWM_CHANNEL_11:
    deflection->pwm_channel = &pwm_control.pwm_channel_11;
    break;
  case PWM_CHANNEL_12://
    deflection->pwm_channel = &pwm_control.pwm_channel_12;
    break;
  }
  
  total_control_surface++;
}


void Convert_PWM_To_Angle()
{
  uint32_t i = 0;
  PWM_TO_CONTROL_DEFLECTION *deflection;
  for(i=0;i<total_control_surface;i++)
  {
    deflection = (PWM_TO_CONTROL_DEFLECTION *)&control_surface_group[i];
    if(*deflection->pwm_channel >= (uint16_t)deflection->neutral_pwm) //positive
    {
      if(deflection->direction == NORMAL) //positive pwm to positive angle
      {
        deflection->converted_angle_radian = deflection->positive_pwm_to_positive_control_gradient*(*deflection->pwm_channel-(uint16_t)deflection->neutral_pwm);
      }
      else //positive pwm to negative angle
      {
        deflection->converted_angle_radian = deflection->positive_pwm_to_negative_control_gradient*(*deflection->pwm_channel-(uint16_t)deflection->neutral_pwm);
      }
    }
    else //negative
    {
      if(deflection->direction == NORMAL) //negative pwm to negative angle
      {
        deflection->converted_angle_radian = deflection->negative_pwm_to_negative_control_gradient*(*deflection->pwm_channel-(uint16_t)deflection->neutral_pwm);
      }
      else //negative pwm to positive angle
      {
        deflection->converted_angle_radian = deflection->negative_pwm_to_positive_control_gradient*(*deflection->pwm_channel-(uint16_t)deflection->neutral_pwm);
      }
    }
    switch(deflection->control_surface_type)
    {
    case ELEVATOR:
      ctrl.de_from_rc = deflection->converted_angle_radian;
      break;
    case AILERON:
      ctrl.da_from_rc = deflection->converted_angle_radian;
      break;
    case RUDDER:
      ctrl.dr_from_rc = deflection->converted_angle_radian;
      break;
    case THROTTLE:
      ctrl.pow_from_rc = deflection->converted_angle_radian+0.5;
      break;
    }
  }
}

void Convert_Angle_To_PWM()
{
  uint32_t i = 0;
  float control = 0.0f;
  PWM_TO_CONTROL_DEFLECTION *deflection;
  for(i=0;i<total_control_surface;i++)
  {
    deflection = (PWM_TO_CONTROL_DEFLECTION *)&control_surface_group[i];
    switch(deflection->control_surface_type)
    {
    case ELEVATOR:
      control = ctrl.de_cmd;
      break;
    case AILERON:
      control = ctrl.da_cmd;
      break;
    case RUDDER:
      control = ctrl.dr_cmd;
      break;
    case THROTTLE:
      control = ctrl.pow_cmd;
      break;
    default:
      control = 0.0f;
      break;
    }
    if(control>=0.0f)
    {
      deflection->converted_pwm = deflection->positive_control_to_pwm_gradient*control + deflection->neutral_pwm;
    }
    else
    {
      deflection->converted_pwm = deflection->negative_control_to_pwm_gradient*control + deflection->neutral_pwm;
    }
    if(deflection->control_surface_type == THROTTLE)
    {
      deflection->converted_pwm = deflection->positive_control_to_pwm_gradient*control + deflection->negative_angle_pwm;
    }
    *deflection->pwm_channel = (uint16_t)deflection->converted_pwm;
  }
}
void Send_PWM()
{
  //	ENTER_CRITICALSECTION();
  //	memcpy(&pwm_packet_for_automode,&pwm_control,sizeof(PWM_PACKET_UNALIGNED));
  //	LEAVE_CRITICALSECTION();
}


void Set_Control_Gain(float airspeed, GAIN *gain, float maximum_dynamic_pressure,float minimum_dynamic_pressure, UINT32 dial_position)
{
  float dynP = 0.0f;
  dynP = RHO_HALF_FLOAT*airspeed*airspeed;
  if(dynP<minimum_dynamic_pressure)
  {
    dynP = minimum_dynamic_pressure;
  }
  if(dynP>maximum_dynamic_pressure)
  {
    dynP = maximum_dynamic_pressure;
  }
  
  //	gain->kq_p        =        (-0.000000f)*expf((0.000000f)*dynP) + (0.000000f)*expf((0.000000f)*dynP);
  //	gain->ktheta_p    =        (0.495675f)*expf((-0.024204f)*dynP) + (0.412469f)*expf((-0.001867f)*dynP);
  //	gain->ktheta_i   =        (0.330450f)*expf((-0.024204f)*dynP) + (0.274979f)*expf((-0.001867f)*dynP);
  //	gain->kv_p        =        (0.109523f)*expf((-0.056869f)*dynP) + (0.042162f)*expf((0.001099f)*dynP);
  //	gain->kv_i       =        (0.059740f)*expf((-0.056869f)*dynP) + (0.022998f)*expf((0.001099f)*dynP);
  //	gain->kv_d       =        (0.029870f)*expf((-0.056869f)*dynP) + (0.011499f)*expf((0.001099f)*dynP);
  //	gain->kalt_p        =        (0.085612f)*expf((-0.031324f)*dynP) + (0.037315f)*expf((-0.002376f)*dynP);
  //	gain->kalt_i       =        (0.002636f)*expf((-0.029491f)*dynP) + (0.001257f)*expf((-0.002562f)*dynP);
  
  gain->kq_p        =        (-0.000000f)*expf((0.000000f)*dynP) + (0.000000f)*expf((0.000000f)*dynP);
  gain->ktheta_p    =        (0.526408f)*expf((-0.021804f)*dynP) + (0.421822f)*expf((-0.001654f)*dynP);
  gain->ktheta_i   =        (0.350938f)*expf((-0.021804f)*dynP) + (0.281214f)*expf((-0.001654f)*dynP);
  gain->kv_p        =        (0.098372f)*expf((-0.043223f)*dynP) + (0.047602f)*expf((0.000559f)*dynP);
  gain->kv_i       =        (0.053658f)*expf((-0.043223f)*dynP) + (0.025965f)*expf((0.000559f)*dynP);
  gain->kv_d       =        (0.024597f)*expf((-0.041237f)*dynP) + (0.012985f)*expf((0.000545f)*dynP);
  gain->kalt_p        =        (0.129542f)*expf((-0.027622f)*dynP) + (0.056456f)*expf((-0.001922f)*dynP);
  gain->kalt_i       =        (0.003989f)*expf((-0.026019f)*dynP) + (0.001900f)*expf((-0.002074f)*dynP);
  
  gain->kv_p = gain->kv_p * 0.9;
  gain->kv_i = gain->kv_i * 0.9;
  gain->kv_d = gain->kv_d * 0.9;
  
  //	gain->kr_p        =        (1.648846f)*expf((-0.035685f)*dynP) + (0.562483f)*expf((-0.001243f)*dynP);
  //	gain->kphi_p    =        (1.760651f)*expf((-0.028026f)*dynP) + (1.041418f)*expf((-0.001944f)*dynP);
  //	gain->kphi_i   =        (0.765501f)*expf((-0.028026f)*dynP) + (0.452790f)*expf((-0.001944f)*dynP);
  //	gain->kphi_d   =        (0.918601f)*expf((-0.028026f)*dynP) + (0.543348f)*expf((-0.001944f)*dynP);
  //	gain->kpsic_p   =        (0.513127f)*expf((0.001060f)*dynP) + (-0.315619f)*expf((-0.006794f)*dynP);
  //	
  gain->kr_p        =        (1.813186f)*expf((-0.049202f)*dynP) + (0.638510f)*expf((-0.003241f)*dynP);
  gain->kphi_p    =        (1.171538f)*expf((-0.025907f)*dynP) + (0.725305f)*expf((-0.002004f)*dynP);
  gain->kphi_i   =        (0.509364f)*expf((-0.025907f)*dynP) + (0.315350f)*expf((-0.002004f)*dynP);
  gain->kphi_d   =        (0.611237f)*expf((-0.025907f)*dynP) + (0.378420f)*expf((-0.002004f)*dynP);
  gain->kpsic_p   =        (0.707730f)*expf((0.000348f)*dynP) + (-0.473734f)*expf((-0.004770f)*dynP);
  
  
  gain->kr_p = 0.9f*gain->kr_p;
  gain->kphi_p = 0.9f*gain->kphi_p;
  gain->kphi_i = 0.9f*gain->kphi_i;
  gain->kphi_d = 0.9f*gain->kphi_d;
  gain->kpsic_p = 0.9f*gain->kpsic_p;
  
}




float Theta_Tracking(float theta_cmd, float theta, float Q_Rps, float Ktheta, float KItheta, float Kq, uint32_t ModeSwitching, float de_cmd_prev, float additional_de)
{
  static float eI_theta = 0.0f;
  float u_rest, de_cmd;
  
  eI_theta = eI_theta + (theta-theta_cmd)*dT;   // integral variable
  u_rest = Kq*Q_Rps + Ktheta*(theta-theta_cmd) + additional_de;
  de_cmd = Bumpless_Antiwindup_Ctrl(u_rest, KItheta, &eI_theta, 11.0f*D2R_FLOAT, -18.0f*D2R_FLOAT, ModeSwitching, de_cmd_prev);
  
  return(de_cmd);
}


float Phi_Tracking(float phi_cmd, float phi, float p, float r, float Kphi, float KIphi, float KDphi, float Kr, uint32_t ModeSwitching, float dr_cmd_prev)
{
  static float eI_phi = 0.0f;
  //	static float error_prev = 0.0f;
  //    static float error_derivative = 0.0f;
  static float error = 0.0f;
  float u_rest, da_cmd;
  error = phi-phi_cmd;
  //	error_derivative = (error-error_prev)*dT_inv;
  //	error_prev = error;
  
  eI_phi = eI_phi+error*dT;         // integral variable
  u_rest = Kphi*error + KDphi*p + Kr*r;
  da_cmd = Bumpless_Antiwindup_Ctrl(u_rest, KIphi, &eI_phi, 20.0f*D2R_FLOAT, -20.0f*D2R_FLOAT, ModeSwitching, dr_cmd_prev);
  
  return(da_cmd);
}  

float Speed_Tracking_A(float Vair_cmd, float Vair, float Ax, float Kv, float KIv, float KDv, int ModeSwitching, float theta_cmd_prev)
{
  static float eI_v = 0.0f;
  float u_rest, theta_cmd;
  
  eI_v = eI_v + (Vair - Vair_cmd)*dT;                           // integral variable
  u_rest = Kv*(Vair - Vair_cmd) + KDv*Ax;
  theta_cmd = Bumpless_Antiwindup_Ctrl(u_rest, KIv, &eI_v, 20.0*D2R_FLOAT, -15.0*D2R_FLOAT, ModeSwitching, theta_cmd_prev);
  
  return(theta_cmd);
}


float Altitude_Tracking_A(float h_cmd, float h, float Kh, float KIh, int ModeSwitching, float pow_cmd_prev, float Vair, float max_power, float min_power)
{
  static float eI_h = 0.0f;
  float u_rest, pow_cmd;
  float error = h_cmd - h;
  //if(error>Vair*sin(10*D2R))
  //  error = Vair*sin(10*D2R);
  
  eI_h = eI_h + error*dT;                         // integral variable
  u_rest = Kh*error;
  pow_cmd = Bumpless_Antiwindup_Ctrl(u_rest, KIh, &eI_h, max_power, min_power, ModeSwitching, pow_cmd_prev);
  
  return(pow_cmd);
}


float Altitude_Tracking_A_Power_Limit(float h_cmd, float h, float Kh, float KIh, int ModeSwitching, float pow_cmd_prev, float Vair)
{
  static float eI_h = 0.0f;
  float u_rest, pow_cmd;
  float error = h_cmd - h;
  //if(error>Vair*sin(10*D2R))
  //  error = Vair*sin(10*D2R);
  
  eI_h = eI_h + error*dT;                         // integral variable
  u_rest = Kh*error;
  pow_cmd = Bumpless_Antiwindup_Ctrl(u_rest, KIh, &eI_h, 0.34f, 0.0f, ModeSwitching, pow_cmd_prev);
  
  return(pow_cmd);
}

float Bumpless_Antiwindup_Ctrl(float u_rest, float KI, float *IntegralVariable, float uMax, float uMin, uint32_t FirstTimeCIC, float u_current)
{
  float u, u_clipped, eI;
  float KI_inv = 1/KI;
  eI = *IntegralVariable; 
  
  u = u_rest + KI*eI;
  
  // ------
  // Clip u
  if(u>uMax)
  {
    u_clipped=uMax;
  }
  else if (u<uMin)
  {
    u_clipped=uMin;
  }
  else 
  {
    u_clipped=u;
  }
  
  /****************************************
  Original code : FirsTimeCIC == 1
  This has been changed because of ModeSwitchingToManAuto
  Updated date : June 1st, 2015
  *****************************************/		
  if(FirstTimeCIC!=0)
  {
    eI=(u_current-u_rest)*KI_inv;     // for bumpless transition
  }
  else
  {
    eI=(u_clipped-u_rest)*KI_inv;	  // for anti-windup
  }
  u = u_rest + KI*eI;
  
  *IntegralVariable = eI;
  
  return(u);	
}


float Rate_Limit_Power_Command(float pow_cmd, int ModeSwitching, float dt)
{
  static float pow_cmd_rate_lim = 0.0f; // 추력명령 상태변수
  
  if (ModeSwitching != 0)
  {     // 모드가 바뀌는 순간이면
    pow_cmd_rate_lim = 0.0f;           // 추력명령 상태변수를 0으로 한다. 
  }
  else
  {                       // 그렇지 않으면 서서히 추력명령을 올린다. 
    if (pow_cmd > pow_cmd_rate_lim)
    {
      pow_cmd_rate_lim = pow_cmd_rate_lim + 0.2f*(dt);     // rate limit only in the increasing direction 0.1->0.2 (2015.11.12)
    }
    else
    {
      pow_cmd_rate_lim = pow_cmd;
    }
  }
  return(pow_cmd_rate_lim);
}


int Waypoint_Circum_Navigation(int Nt, double Lat, double Lon, 
                               float rA_N, float rA_E, 
                               float v_N, float v_E, 
                               char FlagStart, float Time, 
                               float *sine_of_eta, 
                               float Vair, float vWind_N, float vWind_E, 
                               float KpsiC, 
                               float H_error, 
                               float *phi_cmd, float *psiC_cmd, float *h_cmd, 
                               float h)
{
  static float TH = 30.0f;  	// Threshold distance [m] for waypoint guidance
  
  static int idx = 0;
  static int Flag_idx_change = 0;
  static float Turn_Direction = 1.0f, ElapsedLoiterSec = 0.0f;//, eId = 0.0;
  static float H_target = 100.0f, H_target_old = 100.0f, Distance_between_targets = 100.0f;
  static int approach_point = 0;
  float sin_eta = 0.0f, ksi = 0.0f;
  float rTnextA_N, rTnextA_E, Vgnd, rTnextA, CosineAngle;
  float DampingRatio, rTA;
  
  
  float Distance_Remaining = 0.0f;
  float psiC_cmd_temp = 0.0f, phi_cmd_temp = 0.0f;
  float dummy = 0.0f;
  
  int Perform_Waypoint_Navigation;
  
  // ---------------------------------------------------------------------------
  // Handling of the first time calling OR the index change for the targe points 
  // ---------------------------------------------------------------------------
  if (FlagStart != 0 || Flag_idx_change == 1){
    
    if (FlagStart != 0)idx = 0;		// set the index for the first target point
    else 		  idx = idx + 1; 	// increase the index for the next target point
    
    if (idx > Nt - 1){		// If index exceed the last point, then return index and finish the subfunction.
      return(idx);
    }
    
    ElapsedLoiterSec = 0.0f;		// reset loitering time
    //eId = 0.0; 					// reset integral control variable
    
    rTnextA_N = Target[idx].position_north - rA_N; 	// N-component for the relative position from vehicle to target 
    rTnextA_E = Target[idx].position_east - rA_E; 	// E-component for the relative position from vehicle to target
    
    // select turn direction considering the velocity direction and the relative location of the target
    if ((v_N*rTnextA_E - v_E*rTnextA_N) >= 0) Turn_Direction = 1.0;  // right turn
    else                                 Turn_Direction = -1.0;  // left turn
    //Turn_Direction = 1;    // in order to force the right-turn for the right-side-looking camera (2017. 7. 13)
    
    // -----------------------------------------------------------------------------------------
    // For FlagStart == 1 : Compute distance from the initial position to the first target point  
    // OR 
    // For Flag_idx_change == 1 : Compute distance between two target points  
    //                 - Note: When the index changes, it is assummed that the current position 
    //                         is close enough to the target point the vehicle has just arrived. 
    // -----------------------------------------------------------------------------------------
    get_distance_and_direction_from_LL1_to_LL2(Lat, Lon, Target[idx].latitude, Target[idx].longitude, &Distance_between_targets, &dummy);
    
    // ----------------------------------------------------
    // Initialization regarding altitude command generation: 
    // ----------------------------------------------------
    H_target_old = h;   // When the index changes, it is also assumed that the current altitude is close enough 
    // to the altitude command of the target point 
    H_target = Target[idx].altitude;
    
    Flag_idx_change = 0; 	// Reset the flag
  }
  
  // --------------------------------------------------------
  // Determine either circumnavigation or waypoint-navigation
  // --------------------------------------------------------
  if (Target[idx].loitering_seconds < 1.0f && Target[idx].loitering_radius < 49.0f) Perform_Waypoint_Navigation = 1;        // waypoint navigation
  else							Perform_Waypoint_Navigation = 0;        // circum-navigation
  
  // -------------------------------------------------------------------
  // 유도 법칙 적용
  // Guidance algorithm, where phi and altitude(h) commands are computed
  // -------------------------------------------------------------------
  if (Perform_Waypoint_Navigation == 1){       // Waypoint Navigation
    
    phi_cmd_temp = waypoint_guidance(Lat, Lon, Target[idx].latitude, Target[idx].longitude, v_N, v_E, KpsiC, &Distance_Remaining, &psiC_cmd_temp);
    if (isnan(phi_cmd_temp) == 1)  
    {
      phi_cmd_temp = 0.0;
    }
    if (phi_cmd_temp>D2R32(15.0f)) 
    {
      phi_cmd_temp = D2R32(15.0f);
    }
    if (phi_cmd_temp<D2R32(-15.0f))
    {
      phi_cmd_temp = D2R32(-15.0f);
    }
    // ------------------------------------------------------------------------------
    // altitude command : Blending is used for altitude command between two waypoints 
    // ------------------------------------------------------------------------------
    Distance_Remaining = MIN(Distance_Remaining, Distance_between_targets);   // in order to prevent extra-polation (2017.7.13)
    *h_cmd = (1.0f - Distance_Remaining / Distance_between_targets)*H_target + (Distance_Remaining / Distance_between_targets)*H_target_old;
  }
  else{          				// Circum-Navigation
    // ------------------------------------
    // Distance between aircraft and target
    // ------------------------------------
    rTA = sqrtf((Target[idx].position_north - rA_N)*(Target[idx].position_north - rA_N) + (Target[idx].position_east - rA_E)*(Target[idx].position_east - rA_E));
    
    // ------------------------------------------------------------------------------
    // compute ksi to be used for wind compensation and/or moving target compensation
    // ------------------------------------------------------------------------------
    ksi = compute_ksi(v_N, v_E, vWind_N, vWind_E, 0.0f, 0.0f);
    
    // ------------------------------------------------
    // compute sin(eta) for side-bearing angle guidance
    // ------------------------------------------------
    sin_eta = compute_sin_eta_from_GPS(rA_N, rA_E, v_N, v_E, Target[idx].position_north, Target[idx].position_east, 0.0f, 0.0f);
    
    // --------------------------------------------------------------------
    // Counting the elapsed loitering duration
    // --------------------------------------------------------------------
    if (rTA < 2.0f*Target[idx].loitering_radius && fabs(H_error)<20.0f) ElapsedLoiterSec += dT;
    
    // --------------------------------------------------------------------
    // Scheduling of dampingRatio and Side-bearing angle guidance law
    // --------------------------------------------------------------------
    DampingRatio = (-0.1f / Target[idx].loitering_radius)*(rTA - 3.0f*Target[idx].loitering_radius) + 0.6f; // =((0.5-0.6)/(4.0*Rref-3.0*Rref))*(rTA-3.0*Rref)+0.6;
    if (DampingRatio > 0.6f) DampingRatio = 0.6f;
    if (DampingRatio < 0.4f) DampingRatio = 0.4f;
    
    if(approach_point ==0)
    {
      phi_cmd_temp = side_bearing_angle_guidance((int)Turn_Direction, v_N, v_E, 0.0f, 0.0f, Target[idx].loitering_radius, sin_eta, ksi, DampingRatio);
    }
    if(rTA>Target[idx].loitering_radius*3.0f && approach_point == 0)
    {
      approach_point = 1;
    }
    if(rTA<Target[idx].loitering_radius*2.0f)
    {
      phi_cmd_temp = side_bearing_angle_guidance((int)Turn_Direction, v_N, v_E, 0.0f, 0.0f, Target[idx].loitering_radius, sin_eta, ksi, DampingRatio);
      approach_point = 0;
    }
    if(approach_point==1)
    {
      phi_cmd_temp = waypoint_guidance(Lat, Lon, Target[idx].latitude, Target[idx].longitude, v_N, v_E, KpsiC, &Distance_Remaining, &psiC_cmd_temp);
    }
    
    if (isnan(phi_cmd_temp) == 1)  phi_cmd_temp = 0.0;
    if (phi_cmd_temp>D2R32(ROLL_ANGLE_LIMIT)) phi_cmd_temp = D2R32(ROLL_ANGLE_LIMIT);
    if (phi_cmd_temp<D2R32(-ROLL_ANGLE_LIMIT)) phi_cmd_temp = D2R32(-ROLL_ANGLE_LIMIT);
    // ---------------------------------------------------------------------------------------
    // Altitude comand. Blending is not used for the altitude command during circum-navigation
    // ---------------------------------------------------------------------------------------
    *h_cmd = Target[idx].altitude;
  }
  
  // ------------------------------------------------------------------------------------
  // 끝나는 조건 확인
  // Check end conditions for the current target point. If so, set Flag_idx_change = 1
  // - For circumnavigation check the elapsed duration time & direction to the next point
  // - For waypoint navigation check the remaining distance to target
  // ------------------------------------------------------------------------------------
  if (Perform_Waypoint_Navigation){	// Waypoint Navigation 이면
    // If the remaining distance is less than TH, then change to the next waypoint
    get_distance_and_direction_from_LL1_to_LL2(Lat, Lon, Target[idx].latitude, Target[idx].longitude, &Distance_Remaining, &dummy);
    if (Distance_Remaining < TH) Flag_idx_change = 1;
  }
  
  else{      			        // Circum-Navigation 이면
    if (idx < Nt - 1){
      // vector pointing from aircraft to the next target, for a valid index point
      rTnextA_N = Target[idx + 1].position_north - rA_N;	// N-component
      rTnextA_E = Target[idx + 1].position_east - rA_E;	// E-component
    }
    else{
      // vector pointing from aircraft to the reference point (= home point, pN_REF=0, pE_REF=0), for an invalid index point (out of planning)
      rTnextA_N = 0.0 - rA_N;	// N-component  (pN_REF = 0)
      rTnextA_E = 0.0 - rA_E;	// E-component  (pE_REF = 0)
    }
    rTnextA = sqrtf(rTnextA_N*rTnextA_N + rTnextA_E*rTnextA_E); 	// length of the vector from aircraft to the target or referece point
    Vgnd = sqrtf(v_N*v_N + v_E*v_E);	 			        // ground speed
    CosineAngle = (v_N*rTnextA_N + v_E*rTnextA_E) / (rTnextA*Vgnd);	// cosine of the anlge between velocity and the direction to the target or reference point
    
    // i.e. if the Duration condition is satisfied and the velocity is alinged with the next target within 90 degrees (Note: 0.866 is for 30 degrees)
    if(Target[idx].loitering_seconds<10000.0f)
    {
      if ((ElapsedLoiterSec >= Target[idx].loitering_seconds) && (CosineAngle > 0.0f) && (CosineAngle < 0.866f)) Flag_idx_change = 1;
    }
  }
  
  // -----------------
  // Ouputs
  // -----------------
  *phi_cmd = phi_cmd_temp;
  *psiC_cmd = psiC_cmd_temp;
  *sine_of_eta = sin_eta;
  
  return(idx);
}
INT32 Circum_Hold_Navigation(F32 position_north, F32 position_east,
                             F32 velocity_north, F32 velocity_east,
                             F32 wind_north, F32 wind_east,
                             F32 *phi_cmd, F32* sin_eta,
                             INT32 mode_switching)
{
  static F32 position_north_hold = 0.0f;
  static F32 position_east_hold = 0.0f;
  F32 distance_to_hold = 0.0f;
  F32 ksi = 0.0f;
  F32 damping_ratio = 0.0f;
  if(mode_switching!=0)
  {
    position_north_hold = position_north;
    position_east_hold = position_east;
  }
  distance_to_hold = sqrtf(powf(position_north_hold-position_north,2.0f)+powf(position_east_hold-position_east,2.0f));
  ksi = compute_ksi(velocity_north,velocity_east,wind_north,wind_east,0.0f,0.0f);
  *sin_eta = compute_sin_eta_from_GPS(position_north,position_east,
                                      velocity_north,velocity_east,
                                      position_north_hold,position_east_hold,
                                      0.0f,0.0f);
  //DampingRatio = (-0.1f / Target[idx].loitering_radius)*(rTA - 3.0f*Target[idx].loitering_radius) + 0.6f
  damping_ratio = -0.001f*(distance_to_hold-3.0f*100.0f)+0.6f;
  if(damping_ratio >0.6f)
  {
    damping_ratio = 0.6f;
  }
  if(damping_ratio<0.4f)
  {
    damping_ratio = 0.4f;
  }
  *phi_cmd = side_bearing_angle_guidance(1,//+1 : right turn, -1 : left turn
                                         velocity_north,velocity_east,
                                         0.0f,0.0f,
                                         100.0f, //radius of turn
                                         *sin_eta,
                                         ksi,
                                         damping_ratio);
  if(isnan(*phi_cmd)==1)
  {
    *phi_cmd = 0.0f;
  }
  if (*phi_cmd>D2R32(ROLL_ANGLE_LIMIT))
  {
    *phi_cmd = D2R32(ROLL_ANGLE_LIMIT);
  }
  if (*phi_cmd<D2R32(-ROLL_ANGLE_LIMIT)) 
  {
    *phi_cmd = D2R32(-ROLL_ANGLE_LIMIT);
  }
  return 0;
}

//return current waypoint number;
INT32 Waypoint_Mission_Navigation(INT32 total_mission_waypoints,
                                  F64 latitude_plane, F64 longitude_plane,
                                  F32 velocity_north, F32 velocity_east,
                                  INT32 *latitude_mission, INT32 *longitude_mission,
                                  F32 *phi_cmd, F32* psi_course_command,
                                  F32 gain_psi_course_p,
                                  INT32 mission_update_status,
                                  INT32 end_point_setting,
                                  INT32* change_to_hold)
{
  static INT32 current_waypoint_number = 0;
  static F32 distance_threshold = 30.0f; //in [metres]
  F64 latitude_mission_convert = 0.0;
  F64 longitude_mission_convert = 0.0;
  F32 distance_to_target = 0.0f;
  F32 dummy = 0.0f;
  F32 distance_ratio = 0;
  distance_ratio = sqrtf(powf(velocity_north,2.0f)+powf(velocity_east,2.0f))*0.169492f;//0847458f;
  if(distance_ratio<1.0f)
  {
    distance_ratio = 1.0f;
  }
  if(distance_ratio>3.5f)
  {
    distance_ratio = 3.5f;
  }
  if(mission_update_status!=0)
  {
    current_waypoint_number = 0;
  }
  *change_to_hold = 0;
  latitude_mission_convert = (F64)(latitude_mission[current_waypoint_number])*0.000001;
  longitude_mission_convert = (F64)(longitude_mission[current_waypoint_number])*0.000001;
  get_distance_and_direction_from_LL1_to_LL2(latitude_plane, longitude_plane,
                                             latitude_mission_convert, longitude_mission_convert, 
                                             &distance_to_target, &dummy);
  *phi_cmd = waypoint_guidance(latitude_plane,longitude_plane,
                               latitude_mission_convert,longitude_mission_convert,
                               velocity_north,velocity_east,gain_psi_course_p,
                               &distance_to_target,psi_course_command);
  
  if(distance_to_target < distance_threshold*distance_ratio)
  {
    if(end_point_setting==0)
    {
      current_waypoint_number = (current_waypoint_number+1)%total_mission_waypoints;
    }
    else
    {
      if(current_waypoint_number+1==total_mission_waypoints)
      {
        *change_to_hold = 1;
      }
      else
      {
        current_waypoint_number = (current_waypoint_number+1)%total_mission_waypoints;
        *change_to_hold = 0;
      }
    }
  }
  if(isnan(*phi_cmd) == 1)
  {
    *phi_cmd = 0.0f;
  }
  if (*phi_cmd>D2R32(ROLL_ANGLE_LIMIT)) 
  {
    *phi_cmd = D2R32(ROLL_ANGLE_LIMIT);
  }
  if (*phi_cmd<D2R32(-ROLL_ANGLE_LIMIT))
  {
    *phi_cmd = D2R32(-ROLL_ANGLE_LIMIT);
  }
  return current_waypoint_number;
}


void get_distance_and_direction_from_LL1_to_LL2(double Lat1, double Lon1, double Lat2, double Lon2, float *distance, float *psi)
{
  double mu1, mu2, l1, l2;
  double temp;
  double distance_temp = 0.0;
  mu1 = D2R64(Lat1);     // point 1 latitude in radian
  l1 = D2R64(Lon1);     // point 1 longitude in radian
  mu2 = D2R64(Lat2);     // point 2 latitude in radian
  l2 = D2R64(Lon2);     // point 2 longitude in radian
  
  // ----------------------------------------------------------
  // Distance [m] from (Lat1,Lon1) to (Lat2,Lon2)
  // ----------------------------------------------------------
  temp = sin(mu1)*sin(mu2) + cos(mu1)*cos(mu2)*cos(l2 - l1);
  
  if(temp>1.0)
    temp = 1.0;
  if(temp<-1.0)
    temp = -1.0;
  distance_temp = 6371000.0*acos(temp);
  *distance = (float)distance_temp;
  
  // -----------------------------------------------------
  // Direction angle [rad] from (Lat1,Lon1) to (Lat2,Lon2) 
  // -----------------------------------------------------
  *psi = (float)(atan2(sin(l2 - l1), cos(mu1)*tan(mu2) - sin(mu1)*cos(l2 - l1)));	// course angle command
}



float side_bearing_angle_guidance(int TURN_DIRECTION, float vA_N, float vA_E, float vT_N, float vT_E, float Rref, float sin_eta, float ksi, float DampingRatio)
{
  /*==========================================================================================================
  Side-beaing angle guidance law for circling around either a fixed or a moving target
  
  Input:
  TURN_DIRECTION 	: either 1 or -1
  vA_N    		: aircraft velocity component in north direction
  vA_E    		: aircraft velocity component in east direction
  vT_N    		: target velocity component in north direction
  vT_E    		: target velocity component in east direction
  Rref 			: desired radius of circle
  sin_eta 		: sin(eta)
  ksi 			: angle between the guidance law acceleration command and the aircraft sideways
  DampingRatio 	: desired damping ratio
  Output:
  phi_cmd
  
  Ref: 연구노트_Circumnavigation.doc
  ===========================================================================================================*/
  float vAT_N, vAT_E, vAT, aAT, a_s, cos_ksi, K, phi_cmd;
  
  // ----------------------------------------------------------
  // relative velocity of aircraft(A) with respect to target(T)
  // ----------------------------------------------------------
  vAT_N = vA_N - vT_N;
  vAT_E = vA_E - vT_E;
  vAT = sqrtf(vAT_N*vAT_N + vAT_E*vAT_E);
  
  // -------------------------------
  // Side-bearing angle guidance law
  // -------------------------------
  K = 2.0*DampingRatio*(vAT*vAT) / Rref;
  aAT = vAT*vAT / Rref + K*sin_eta;
  
  // ----------------------------------
  // cos(ksi) with a lower limit of 0.1
  // ----------------------------------
  cos_ksi = max(cosf(ksi), 0.1);
  
  // -----------------------------
  // phi command with compensation
  // -----------------------------
  a_s = ((float)TURN_DIRECTION)*aAT / cos_ksi;
  phi_cmd = a_s *GRAVITY_ACCELERATION_DIV_FLOAT;
  
  return(phi_cmd);
}


float waypoint_guidance(double Lat_vehicle, double Lon_vehicle, double Lat_waypoint, double Lon_waypoint, float v_N, float v_E, float KpsiC, float *Distance_Remaining, float *psiC_cmd)
{
  float Distance_temp = 0;
  float psiC_cmd_temp = 0.0, psiC, dpsiC, phi_cmd = 0.0;
  // -----------------------------------------------------------------------------------
  // Get distance and direction (=course angle command) from vehicle to current waypoint
  // -----------------------------------------------------------------------------------
  get_distance_and_direction_from_LL1_to_LL2(Lat_vehicle, Lon_vehicle, Lat_waypoint, Lon_waypoint, (float*)&Distance_temp, &psiC_cmd_temp);
  
  // ------------
  // course angle
  // ------------
  psiC = atan2f(v_E, v_N);												// course angle
  
  // ---------------------------------------------------
  // course angle error in the range between -pi and +pi
  // ---------------------------------------------------
  dpsiC = psiC_cmd_temp - psiC;
  if (dpsiC > PI_FLOAT) dpsiC = dpsiC - 2.0f*PI_FLOAT;
  if (dpsiC < -PI_FLOAT) dpsiC = dpsiC + 2.0f*PI_FLOAT;
  
  // -------------------------------------------------
  // phi command with proportional control with limits
  // -------------------------------------------------
  phi_cmd = KpsiC*dpsiC;
  if (phi_cmd >  D2R32(20.0f)) phi_cmd = D2R32(20.0f);
  if (phi_cmd < -D2R32(20.0f)) phi_cmd = -D2R32(20.0f);
  
  // ------------------------------------------------
  // Extra outputs:  
  //   - remaining distance to the waypoint
  //   - psiC command
  // ------------------------------------------------
  *Distance_Remaining = (float)Distance_temp;
  *psiC_cmd = psiC_cmd_temp;
  
  return(phi_cmd);
}



float compute_ksi(float vA_N, float vA_E, float vWind_N, float vWind_E, float vT_N, float vT_E)
{
  /*================================================================================================
  Input:
  vA_N    : aircraft velocity component in north direction
  vA_E    : aircraft velocity component in east direction
  vWind_N : wind velocity component in north direction
  vWind_E : wind velocity component in east direction
  vT_N    : target velocity component in north direction
  vT_E    : target velocity component in east direction
  Output:
  ksi : the angle between the guidance law acceleration command and the aircraft sideways
  
  Ref: 연구노트_Circumnavigation.doc
  ==================================================================================================*/
  float vAT_N, vAT_E, vAT, vAW_N, vAW_E, Vair_N, Vair_E, Vair;
  float ksi;//, eta;
  
  // ----------------------------------------------------------
  // relative velocity of aircraft(A) with respect to target(T)
  // ----------------------------------------------------------
  vAT_N = vA_N - vT_N;
  vAT_E = vA_E - vT_E;
  vAT = sqrtf(vAT_N*vAT_N + vAT_E*vAT_E);
  
  // ----------------------------------------------------------------------
  // relative velocity of aircraft(A) with respect to wind(W,=air particle)
  // ----------------------------------------------------------------------
  vAW_N = vA_N - vWind_N;
  vAW_E = vA_E - vWind_E;
  
  // ---
  // ksi 
  // ---
  Vair_N = vA_N - vWind_N;
  Vair_E = vA_E - vWind_E;
  Vair = sqrtf(Vair_N*Vair_N + Vair_E*Vair_E);
  ksi = asinf((vAT_N*vAW_E - vAT_E*vAW_N) / (vAT*Vair));
  
  return(ksi);
}

float compute_sin_eta_from_GPS(float rA_N, float rA_E, float vA_N, float vA_E, float rT_N, float rT_E, float vT_N, float vT_E)
{
  /*================================================================================================
  Input:
  rA_N, rA_E : aircraft position
  vA_N, vA_E : aircraft velocity
  rT_N, rT_E : target position
  vT_N, vT_E : target_velocity
  Output:
  sin(eta)
  
  Ref: 연구노트_Circumnavigation.doc
  ==================================================================================================*/
  float rTA_N, rTA_E, rTA, vAT_N, vAT_E, vAT;
  float en_N, en_E, eTA_N, eTA_E;
  float sin_eta;
  
  // -------------------------------------------
  // relative position of target w.r.t. aircraft
  // -------------------------------------------
  rTA_N = rT_N - rA_N;
  rTA_E = rT_E - rA_E;
  rTA = sqrtf(rTA_N*rTA_N + rTA_E*rTA_E);
  
  // ----------------------------------------------------
  // relative velocity of aircraft with respect to target
  // ----------------------------------------------------
  vAT_N = vA_N - vT_N;
  vAT_E = vA_E - vT_E;
  vAT = sqrtf(vAT_N*vAT_N + vAT_E*vAT_E);
  
  // ----------------------------------------------
  // unit vector normal to relative velocity, V_A/T
  // ----------------------------------------------
  if (vAT < 0.01) vAT = 0.01;
  en_N = -vAT_E / vAT;
  en_E = vAT_N / vAT;
  
  // --------------------------------------------
  // unit vector pointing from aircraft to target
  // --------------------------------------------
  eTA_N = rTA_N / rTA;
  eTA_E = rTA_E / rTA;
  
  // ----------------
  // compute sin(eta)
  // ----------------
  sin_eta = (en_N*eTA_E - en_E*eTA_N);
  
  return(sin_eta);
}





int setup_landing_plan(float pN, float pE, float h, float vN, float vE, float VwindN, float VwindE, float Vair_cmd, float phi)
{
  // The outputs of this subfuction are:
  //   Approach.PSIs_best, Approach.L_best, Approach.PSIf_best, Approach.StartDirection,
  //   Approach.FinishDirection,  Approach.gamma, Approach.L2
  
  float PSIs_best, L_best, PSIf_best;
  float pEf, pNf, eEft, eNft;
  float Vgnd, Vwind;
  float temp;
  int n_required = 0;
  int APPROACH_PATH_FOUND;
  //float Rs;
  
  Vgnd = sqrtf(vN*vN + vE*vE);
  Vwind = sqrtf(VwindN*VwindN + VwindE*VwindE);
  
  
  if (VwindE*sinf(Approach.psi_runway) + VwindN*cosf(Approach.psi_runway) > 0.0f){     // approach from right-hand side with right turn(from North-West in KAU runway)
    Approach.psi_select = Approach.psi_runway + PI32;
    Approach.Turn_Direction = 1.0;
  }
  else{
    Approach.psi_select = Approach.psi_runway;                                     // approach from left-hand side with left turn (from Sout-East in KAU runway)
    Approach.Turn_Direction = -1.0f;
  }
  // If the wind is too strong and Deep-stall landing is enabled, then "psi_select" is changed for direct head-wind configuration
  
  
  
  // Computation of the heading angle during the final approach (=Approach.psi) considering wind
  // The factor of 0.7 is multiplied for the wind estimate in order to account for the fact
  // that wind speed tends to be lower near ground than at high altitude
  temp = ((0.7*VwindN)*sinf(Approach.psi_select) - (0.7*VwindE)*cosf(Approach.psi_select)) / (Vair_cmd*cos(Approach.gamma0));
  if (temp < 1.0 && temp > -1.0) Approach.psi = Approach.psi_select + asinf(temp);
  else Approach.psi = Approach.psi_select;
  
  // Computation of flight path angle and approach distance L considering wind
  // The factor of 0.5 is multiplied for the wind estimate in order to account for the fact
  // that wind speed tends to be lower near ground than at high altitude
  Approach.vN = Vair_cmd*cosf(Approach.gamma0)*cosf(Approach.psi) + (0.5f*VwindN);
  Approach.vE = Vair_cmd*cosf(Approach.gamma0)*sinf(Approach.psi) + (0.5f*VwindE);
  Approach.vD = Vair_cmd*sinf(Approach.gamma0);
  Approach.gamma = atanf(Approach.vD / sqrt(Approach.vN*Approach.vN + Approach.vE*Approach.vE));
  Approach.L = Approach.H_final_straight / tanf(Approach.gamma);
  //Approach.L2 = Approach.H_flare/tan(Approach.gamma);
  
  // Adjust Approach.alpha based on wind speed
  // (i.e., Approach.alpha is linearly reduced from the basic Approach.alpha0 to zero when wind speed reaches 10.0 m/s)
  Approach.alpha = Approach.alpha0*(1.0f - 0.1f*Vwind);
  if (Approach.alpha < 0.0f) Approach.alpha = 0.0f;
  
  // Shifted Pointing Position
  Approach.dL_shift = Approach.alpha*Approach.H_flare / Approach.gamma;
  Approach.pNgnd_shift = Approach.pNgnd - Approach.dL_shift*cosf(Approach.psi_select);
  Approach.pEgnd_shift = Approach.pEgnd - Approach.dL_shift*sinf(Approach.psi_select);
  
  //printf("VwindN=%3.1f VwindE=%3.1f \r\n", VwindN, VwindE);
  //printf("Approach.psi=%3.1f deg, gamma=%3.1f deg, L=%5.1f \r\n", Approach.psi*R2D, Approach.gamma*R2D, Approach.L);
  //printf("H_flare=%3.1f psi_select=%4.1f deg, dL_shift=%5.1f pNEgnd_shift=%5.1f %5.1f \r\n", Approach.H_flare, Approach.psi_select*R2D, Approach.dL_shift, Approach.pNgnd_shift, Approach.pEgnd_shift);
  
  pNf = Approach.pNgnd_shift - Approach.L*cosf(Approach.psi_select);     // 250m from center 13.05.21
  pEf = Approach.pEgnd_shift - Approach.L*sinf(Approach.psi_select);     // 250m from center 13.05.21
  
  
  eEft = sinf(Approach.psi_select);
  eNft = cosf(Approach.psi_select);
  Approach.FinishDirection = Approach.Turn_Direction*(0.5f*PI32);
  
  if (phi > 0.0f) Approach.StartDirection = (0.5f*PI32);
  else          Approach.StartDirection = -(0.5f*PI32);
  
  // try to find landing path with the same initial turning direction
  APPROACH_PATH_FOUND = AutoApproach(pE, pN, vE / Vgnd, vN / Vgnd, pEf, pNf, eEft, eNft, Approach.Rs, Approach.Rf, Approach.StartDirection, Approach.FinishDirection, &PSIs_best, &L_best, &PSIf_best);
  if (APPROACH_PATH_FOUND != 1){
    Approach.StartDirection = -Approach.StartDirection;
    // find landing path with opposite turning direction
    APPROACH_PATH_FOUND = AutoApproach(pE, pN, vE / Vgnd, vN / Vgnd, pEf, pNf, eEft, eNft, Approach.Rs, Approach.Rf, Approach.StartDirection, Approach.FinishDirection, &PSIs_best, &L_best, &PSIf_best);
  }
  
  // ---------------------------------------------------------------------------------------
  // A logic to lower altitude when the initial altitude is too high.
  // i.e. computing additional number of turns  required for lowering altitude.
  // We require:
  //      Rs*PSIs_best + L_best + Rf*(PSIf_best + 2*pi*n_required) >= dH/gamma_initial
  //      where     gamma_intial                              ( was = 0.0667 = -(-1.0m/s)/(15.0m/s) = -hdot_min/V)
  //                dH = -pD-H_loiter
  // ---------------------------------------------------------------------------------------
  n_required = (int)ceil((((h - (Approach.Hgnd + Approach.H_final_straight)) / Approach.gamma_initial - Approach.Rs*PSIs_best - L_best) / Approach.Rf - PSIf_best) / (2.0f*PI32));
  if (n_required < 0) n_required = 0;
  PSIf_best = PSIf_best + 2.0f*PI32*(float)n_required;
  
  Approach.PSIs_best = PSIs_best;
  Approach.L_best = L_best;
  Approach.PSIf_best = PSIf_best;
  
  return(1);
}


int AutoApproach(float pXs, float pYs, float eXst, float eYst, float pXf, float pYf, float eXft, float eYft, float Rs, float Rf, float StartDirection, float FinishDirection, float *PSIs_best, float *L_best, float *PSIf_best)
{
  float pXcs, pYcs, pXcf, pYcf;
  float eXsn, eYsn, eXfn, eYfn;
  float Lcc, eXcc, eYcc, L, eXL, eYL, eta, Lcc_inv;
  float PSIs, PSIf;
  
  if (StartDirection > 0.0f){
    // Starting Circle on the Right
    eXsn = eYst;            // normal unit vector
    eYsn = -eXst;            // normal unit vector
  }
  else{
    // Starting Circle on the Left
    eXsn = -eYst;            // normal unit vector
    eYsn = eXst;            // normal unit vector
  }
  pXcs = pXs + Rs*eXsn;  // circle center
  pYcs = pYs + Rs*eYsn;  // circle center
  
  if (FinishDirection > 0.0f){
    // Finishing Circle on the Right
    eXfn = eYft;            // normal unit vector
    eYfn = -eXft;            // normal unit vector
  }
  else{
    // Finishing Circle on the Left
    eXfn = -eYft;            // normal unit vector
    eYfn = eXft;            // normal unit vector
  }
  pXcf = pXf + Rf*eXfn;  // circle center
  pYcf = pYf + Rf*eYfn;  // circle center
  
  Lcc = sqrtf((pXcf - pXcs)*(pXcf - pXcs) + (pYcf - pYcs)*(pYcf - pYcs)); // length between two centers
  Lcc_inv = 1/Lcc;
  eXcc = (pXcf - pXcs) * Lcc_inv;  // unit vector between two center points
  eYcc = (pYcf - pYcs) * Lcc_inv;  // unit vector between two center points
  
  
  if (StartDirection*FinishDirection > 0.0f){  // when the start and finish turning directions are same
    if (Lcc > fabs(Rs - Rf)){
      L = sqrtf(Lcc*Lcc - (Rs - Rf)*(Rs - Rf));     // length of the straight line segment
      eta = asinf((Rs - Rf) * Lcc_inv);
    }
    else{
      return(0);
    }
  }
  else{   // when the start and finish turning directions are not same
    if (Lcc > fabs(Rs + Rf)){
      L = sqrtf(Lcc*Lcc - (Rs + Rf)*(Rs + Rf));     // length of the straight line segment
      eta = asinf((Rs + Rf) * Lcc_inv);
    }
    else{
      return(0);
    }
  }
  
  // Rotation of ecc vector by eta to find eL vector(=unit vector of the straight line segment)
  if (StartDirection > 0.0f){    // right turn
    eXL = eXcc*cosf(eta) + eYcc*sinf(eta);
    eYL = -eXcc*sinf(eta) + eYcc*cosf(eta);
  }
  else{            // left turn
    eXL = eXcc*cosf(eta) - eYcc*sinf(eta);
    eYL = eXcc*sinf(eta) + eYcc*cosf(eta);
  }
  
  // Turn angles
  if (StartDirection > 0.0f){
    if (asinf(eXst*eYL - eYst*eXL) < 0.0f){      // i.e. if (est x eL) < 0
      PSIs = acosf(eXst*eXL + eYst*eYL);
    }
    else{                                // i.e. if (est x eL) > 0
      PSIs = 2.0f*PI32 - acosf(eXst*eXL + eYst*eYL);
    }
  }
  else{
    if (asinf(eXst*eYL - eYst*eXL) > 0.0f){      // i.e. if (est x eL) > 0
      PSIs = acosf(eXst*eXL + eYst*eYL);
    }
    else{                                // i.e. if (est x eL) < 0
      PSIs = 2.0f*PI32 - acos(eXst*eXL + eYst*eYL);
    }
  }
  
  if (FinishDirection > 0.0f){
    if (asinf(eXL*eYft - eYL*eXft) < 0.0f){      // i.e. if (eL x eft) < 0
      PSIf = acosf(eXL*eXft + eYL*eYft);
    }
    else{                                // i.e. if (eL x eft) > 0
      PSIf = 2.0f*PI32 - acosf(eXL*eXft + eYL*eYft);
    }
  }
  else{
    if (asinf(eXL*eYft - eYL*eXft) > 0.0f){      // i.e. if (eL x eft) > 0
      PSIf = acosf(eXL*eXft + eYL*eYft);
    }
    else{                                // i.e. if (eL x eft) < 0
      PSIf = 2.0f*PI32 - acosf(eXL*eXft + eYL*eYft);
    }
  }
  
  *L_best = L;
  *PSIs_best = PSIs;
  *PSIf_best = PSIf;
  
  return(1);
}



int nonlinear_path_following_guidance(float *an_cmd, int *idx_seg_found, int *idx_pt_found, int Ns, float dL, float L1, float pN, float pE, float vN, float vE, float psiC, float *pNref_out, float *pEref_out, int *idx_seg_near, int *idx_pt_near)
{
  int idx_start_seg, idx_start_pt;
  float pNref, pEref, pDref;
  float aNcmd, aEcmd, aDcmd;
  
  int REF_PT_FOUND;
  
  // Find Reference Point and Nonlinear Path Follwoing Guidance
  idx_start_seg = (*idx_seg_found);
  idx_start_pt = (*idx_pt_found) - 5;   // -5 to account for GPS noise
  if (idx_start_pt<0) idx_start_pt = 0;
  REF_PT_FOUND = find_RefPt(Ns, dL, pN, pE, 0.0, L1, idx_start_seg, idx_start_pt, &pNref, &pEref, &pDref, idx_seg_found, idx_pt_found, idx_seg_near, idx_pt_near);
  if (REF_PT_FOUND > 0){
    // Guidance Logic: Acceleration Command in NED frame
    guidance_logic(pN, pE, 0.0, vN, vE, 0.0, pNref, pEref, 0.0, &aNcmd, &aEcmd, &aDcmd);
    *an_cmd = -aNcmd*sinf(psiC) + aEcmd*cosf(psiC);
    *pNref_out = pNref;
    *pEref_out = pEref;
    
  }   // end of "if REF_PT_FOUND > 0"
  else{
    *idx_seg_found = idx_start_seg;
    *idx_pt_found = idx_start_pt;
  }
  
  return(REF_PT_FOUND);
}

int find_RefPt(int Ns, float dL, float pN, float pE, float pD, float L1, int idx_start_seg, int idx_start_pt, float *pNref, float *pEref, float *pDref, int *idx_seg_found, int *idx_pt_found, int *idx_seg_near, int *idx_pt_near)
{
  int idx_seg, Npt, idx_pt = 0;
  int Ref_Pt_Found_for_right_length, Ref_Pt_Found_for_d_min, Ref_Pt_Found;
  float dzeta, zeta, d;
  float XYZ[3];
  float d_min_so_far;
  int idx_pt_for_right_length, idx_seg_for_right_length;
  int idx_pt_for_d_min, idx_seg_for_d_min;
  int idx;
  float pNref_for_right_length, pEref_for_right_length, pDref_for_right_length;
  float pNref_for_d_min, pEref_for_d_min, pDref_for_d_min;
  float d_remain, w_blend;
  float pNref1, pEref1, pDref1, pNref2, pEref2, pDref2;
  int idx_seg_near_for_blend, idx_pt_RefPt1;
  float x, R, R_inv;
  
  Ref_Pt_Found_for_right_length = 0;
  Ref_Pt_Found_for_d_min = 0;
  d_min_so_far = 9999.0f;
  idx = 0;
  for (idx_seg = idx_start_seg; idx_seg < Ns; idx_seg++){
    
    Npt = Segment[idx_seg].N;
    dzeta = Segment[idx_seg].dzeta;
    
    for (idx_pt = idx_start_pt; idx_pt < Npt; idx_pt++){
      
      zeta = idx_pt*dzeta;
      get_position_in_segment(&Segment[idx_seg], zeta, XYZ);
      d = sqrtf((pN - XYZ[0])*(pN - XYZ[0]) + (pE - XYZ[1])*(pE - XYZ[1]) + (pD - XYZ[2])*(pD - XYZ[2]));
      
      if (d >= L1  && d <= L1 + 3.0f*dL){
        pNref_for_right_length = XYZ[0];
        pEref_for_right_length = XYZ[1];
        pDref_for_right_length = XYZ[2];
        idx_pt_for_right_length = idx_pt;
        idx_seg_for_right_length = idx_seg;
        Ref_Pt_Found_for_right_length = 1;
        break;
      }
      
      if ((d < d_min_so_far) && (d < 2.0f*L1)){
        d_min_so_far = d;
        pNref_for_d_min = XYZ[0];
        pEref_for_d_min = XYZ[1];
        pDref_for_d_min = XYZ[2];
        idx_pt_for_d_min = idx_pt;
        idx_seg_for_d_min = idx_seg;
        Ref_Pt_Found_for_d_min = 1;
      }
      
      idx++;
      if (idx > 200) break;   // 200 sufficiently greater than L distance (in order to account for the starting situation
    }
    
    if (Ref_Pt_Found_for_right_length == 1){
      break;
    }
    else{
      idx_start_pt = 1;
    }
  }
  
  if (Ref_Pt_Found_for_right_length == 1){
    *pNref = pNref_for_right_length;
    *pEref = pEref_for_right_length;
    *pDref = pDref_for_right_length;
    *idx_pt_found = idx_pt_for_right_length;
    *idx_seg_found = idx_seg_for_right_length;
    Ref_Pt_Found = 1;
  }
  else{
    if (Ref_Pt_Found_for_d_min == 1){
      *pNref = pNref_for_d_min;
      *pEref = pEref_for_d_min;
      *pDref = pDref_for_d_min;
      *idx_pt_found = idx_pt_for_d_min;
      *idx_seg_found = idx_seg_for_d_min;
      Ref_Pt_Found = 2;
    }
    else{
      Ref_Pt_Found = 0;
    }
  }
  
  
  if (Ref_Pt_Found == 1){
    
    // x: estimated distance from reference point to virtual aircraft exactly on the commanded path
    R = Segment[*idx_seg_found].R;
    R_inv = 1/R;
    if (R < 0.0f){        // Straight Line
      x = L1;
    }
    else{               // Circle
      x = 2.0f*R*asinf(L1 *0.5*R_inv);// (2.0f*R));
    }
    
    // ------------------------------------------------------------
    // idx of commanded path close to the current vehicle position
    // in order to compute crosstrack error
    // ------------------------------------------------------------
    *idx_pt_near = (int)(*idx_pt_found - x / dL);
    if (*idx_pt_near > 0){
      *idx_seg_near = *idx_seg_found;
    }
    else{
      if (*idx_seg_found > 0){
        *idx_seg_near = *idx_seg_found - 1;
        *idx_pt_near = Segment[*idx_seg_found - 1].N + (*idx_pt_near);
      }
      else{
        *idx_seg_near = *idx_seg_found;
        *idx_pt_near = 1;
      }
    }
  }
  
  
  /****************************************************************
  Blending Logic when traisition occurs from one segment to another
  ****************************************************************/
  d_remain = L1 - (*idx_pt_found)*dL;
  // --> remaining distance to the end of the current segment during segment overlap
  //     this value becomes negative when segments are not overlapped.
  if (Ref_Pt_Found == 1 && d_remain > 0.0){
    pNref2 = *pNref;          // ref. pt. at the next segmenet
    pEref2 = *pEref;
    pDref2 = *pDref;
    
    idx_seg_near_for_blend = (*idx_seg_found) - 1;
    idx_pt_RefPt1 = Segment[idx_seg_near_for_blend].N + (*idx_pt_found);
    dzeta = Segment[idx_seg_near_for_blend].dzeta;
    zeta = idx_pt_RefPt1*dzeta;
    get_position_in_segment(&Segment[idx_seg_near_for_blend], zeta, XYZ);
    pNref1 = XYZ[0];          // ref. pt. at the extension of the current segmenet
    pEref1 = XYZ[1];
    pDref1 = XYZ[2];
    //w_blend = 2.0*(d_remain)/L1;
    //w_blend = 1.0*(d_remain)/L1;     // 2017.3.2
    w_blend = 0.0;  // No Blending     // 2018.7.5
    //w_blend = temp_factor*(d_remain)/L1;
    *pNref = (w_blend)*pNref1 + (1.0f - w_blend)*pNref2;
    *pEref = (w_blend)*pEref1 + (1.0f - w_blend)*pEref2;
    *pDref = (w_blend)*pDref1 + (1.0f - w_blend)*pDref2;
  }
  return(Ref_Pt_Found);
}


int guidance_logic(float pN, float pE, float pD, float vN, float vE, float vD, float pNref, float pEref, float pDref, float *acmdN, float *acmdE, float *acmdD)
{
  float V[3], L[3];
  float VxL[3], VxL_xV[3];
  float normL, temp;
  
  L[0] = pNref - pN;
  L[1] = pEref - pE;
  L[2] = pDref - pD;
  
  V[0] = vN;
  V[1] = vE;
  V[2] = vD;
  
  normL = vec_norm(L, 3);
  
  vec_cross3(V, L, VxL);
  vec_cross3(VxL, V, VxL_xV);
  
  if (fabs(normL) > 0.0001f) temp = 2.0 / (normL*normL);
  else temp = 0.0f;
  *acmdN = temp*VxL_xV[0];
  *acmdE = temp*VxL_xV[1];
  *acmdD = temp*VxL_xV[2];
  
  return(1);
  
}



int setup_path(int CHOICE, float PSIs_best, float StartDirection, float L_best, float PSIf_best, float FinishDirection, float Rs, float Rf)
{
  int i, Ns;      // Number of Segments in the Commanded Path
  
  switch (CHOICE){
    
  case 0:  // Straight Line
    Segment[0].R = -1;
    Segment[0].zeta_f = 10000.0f;
    Segment[0].Roll = 0;
    Segment[0].h_cmd = 99.9; // dummy
    
    Ns = 1;
    
    break;
    
  case 1:
    
    // Turn
    for (i = 0; i < 16; i++){
      Segment[i].R = Rs;
      Segment[i].zeta_f = (50.0f*2.0f*PI32);
      Segment[i].Phi0 = -PI32 *0.5f;    // -pi/2.0: left turn,    pi/2.0: right turn
      Segment[i].Roll = 0;
      Segment[i].h_cmd = 99.9; // dummy
    }
    
    Ns = 16;
    break;
    
  case 2:  // [Figure 8]
    // straight (100m)
    Segment[0].R = -1;
    Segment[0].zeta_f = 100;
    Segment[0].Roll = 0;
    Segment[0].h_cmd = 99.9; // dummy
    
    // Right Turn by 3/2*pi
    Segment[1].R = 75;
    Segment[1].zeta_f = (1.5f*PI32);
    Segment[1].Phi0 = PI32*0.5;
    Segment[1].Roll = 0;
    Segment[1].h_cmd = 99.9; // dummy
    
    // straight (100m)
    Segment[2].R = -1;
    Segment[2].zeta_f = 75 * 2;
    Segment[2].Roll = 0;
    Segment[2].h_cmd = 99.9; // dummy
    
    // Left Turn by 3/2*pi
    Segment[3].R = 75;
    Segment[3].zeta_f = 1.5f*PI32;
    Segment[3].Phi0 = -0.5f*PI32;
    Segment[3].Roll = 0;
    Segment[3].h_cmd = 99.9; // dummy
    
    Segment[4] = Segment[0];
    Segment[5] = Segment[1];
    Segment[6] = Segment[2];
    Segment[7] = Segment[3];
    
    Segment[8].R = -1;
    Segment[8].zeta_f = 500;
    Segment[8].Roll = 0;
    Segment[8].h_cmd = 99.9; // dummy
    
    Ns = 9;
    
    break;
    
    
  case 3:    // Approach
    
    // Turn by PSIs_best
    Segment[0].R = Rs;
    Segment[0].zeta_f = PSIs_best;
    Segment[0].Phi0 = StartDirection;
    Segment[0].Roll = 0;
    Segment[0].h_cmd = 60.0;
    
    // Straight by L_best
    Segment[1].R = -1;
    Segment[1].zeta_f = L_best;
    Segment[1].Roll = 0;
    Segment[1].h_cmd = 60.0;
    
    // Turn by PSIf_best
    Segment[2].R = Rf;
    Segment[2].zeta_f = PSIf_best;
    Segment[2].Phi0 = FinishDirection;
    Segment[2].Roll = 0;
    Segment[2].h_cmd = 50.0;
    
    // Straight by 2000.0
    Segment[3].R = -1;
    Segment[3].zeta_f = 2000.0;
    Segment[3].Roll = 0;
    Segment[3].h_cmd = 10.0;
    
    Ns = 4;
    break;
    
  case 9:     // For Steep Descent Test
    
    // Straight by L_best = X1 + X2 + X3
    Segment[0].R = -1;
    Segment[0].zeta_f = L_best;
    Segment[0].Roll = 0;
    Segment[0].h_cmd = 99.0;     // dummy
    
    
    // Right Turn by 100*(2*pi)
    Segment[1].R = 100;
    Segment[1].zeta_f = (200.0*PI32);
    Segment[1].Phi0 = PI32*0.5f;   // +pi/2 = right turn
    Segment[1].Roll = 0;
    Segment[1].h_cmd = 99.9; // dummy
    
    Ns = 2;
    break;
    
    
  default: // [Straight Level Flight]
    Segment[0].R = -1;
    Segment[0].zeta_f = 500;
    Segment[0].Roll = 0;
    Segment[0].h_cmd = 99.9; // dummy
    
    Ns = 1;
    
    break;
  }
  
  
  return(Ns);
  
}


int generate_segment_info(float X0, float Y0, float Z0, float dX0, float dY0, float dZ0, int Ns, float dL)
{
  int i;
  float XYZ[3], Thetaf, Psif;
  int Warning;
  
  for (i = 0; i < Ns; i++){
    
    if (i == 0){
      Segment[i].X0 = X0;
      Segment[i].Y0 = Y0;
      Segment[i].Z0 = Z0;
      
      Segment[i].Psi0 = atan2(dY0, dX0);
      Segment[i].Theta0 = atan2(-dZ0, sqrt(dX0*dX0 + dY0*dY0));
    }
    else{
      Segment[i].X0 = Segment[i - 1].Xf;
      Segment[i].Y0 = Segment[i - 1].Yf;
      Segment[i].Z0 = Segment[i - 1].Zf;
      
      Segment[i].Theta0 = Segment[i - 1].Thetaf;
      Segment[i].Psi0 = Segment[i - 1].Psif;
    }
    
    if (Segment[i].R < 0.0){    // for straight line
      Segment[i].dzeta = dL;
    }
    else{                   // for arc
      Segment[i].dzeta = dL / Segment[i].R;
    }
    Segment[i].N = (int)(Segment[i].zeta_f / Segment[i].dzeta);
    
    get_position_in_segment(&Segment[i], Segment[i].zeta_f, XYZ);
    Segment[i].Xf = XYZ[0];
    Segment[i].Yf = XYZ[1];
    Segment[i].Zf = XYZ[2];
    
    Warning = get_direction_in_segment(&Segment[i], Segment[i].zeta_f, &Thetaf, &Psif);
    Segment[i].Thetaf = Thetaf;
    if (Warning == 1){
      get_direction_in_segment(&Segment[i], Segment[i].zeta_f - Segment[i].dzeta, &Thetaf, &Psif);
    }
    Segment[i].Psif = Psif;
  }
  
  return(1);
}


int get_position_in_segment(COMMAND_PATH *segment, float zeta, float XYZ[3])
{
  float R;
  float X0, Y0, Z0, X, Y, Z, dX, dY, dZ;
  float Theta0, Psi0, CosTheta0, SinTheta0, CosPsi0, SinPsi0;
  float CosPhi0, SinPhi0;
  float CosZeta, SinZeta;
  
  X0 = segment->X0;
  Y0 = segment->Y0;
  Z0 = segment->Z0;
  
  Theta0 = segment->Theta0;
  Psi0 = segment->Psi0;
  
  CosTheta0 = cosf(Theta0);
  SinTheta0 = sinf(Theta0);
  CosPsi0 = cosf(Psi0);
  SinPsi0 = sinf(Psi0);
  
  if (segment->R < 0){   // for straight line
    
    dX = CosPsi0*CosTheta0;
    dY = SinPsi0*CosTheta0;
    dZ = -SinTheta0;
    
    X = X0 + zeta*dX;
    Y = Y0 + zeta*dY;
    Z = Z0 + zeta*dZ;
  }
  else{  // i.e., circular arc
    
    R = segment->R;
    
    CosPhi0 = cos(segment->Phi0);
    SinPhi0 = sin(segment->Phi0);
    
    CosZeta = cosf(zeta);
    SinZeta = sinf(zeta);
    
    X = X0 + R*(CosPsi0*CosTheta0*SinZeta - (CosPsi0*SinTheta0*CosPhi0 + SinPsi0*SinPhi0)*(1 - CosZeta));
    Y = Y0 + R*(SinPsi0*CosTheta0*SinZeta - (SinPsi0*SinTheta0*CosPhi0 - CosPsi0*SinPhi0)*(1 - CosZeta));
    Z = Z0 + R*(-SinTheta0*SinZeta - CosTheta0*CosPhi0*(1 - CosZeta));
  }
  
  XYZ[0] = X;
  XYZ[1] = Y;
  XYZ[2] = Z;
  
  return(1);
}


int get_direction_in_segment(COMMAND_PATH *segment, float zeta, float *Theta, float *Psi)
{
  int Warning = 0;
  
  float Theta0, Psi0, CosTheta0, SinTheta0, CosPsi0, SinPsi0;
  float CosPhi0, SinPhi0, CosZeta, SinZeta;
  float dX, dY, dZ;
  
  Theta0 = segment->Theta0;
  Psi0 = segment->Psi0;
  
  CosTheta0 = cosf(Theta0);
  SinTheta0 = sinf(Theta0);
  CosPsi0 = cosf(Psi0);
  SinPsi0 = sinf(Psi0);
  
  if (segment->R < 0){  // for straight line
    
    *Theta = segment->Theta0;
    *Psi = segment->Psi0;
  }
  else{  // i.e., circular arc
    
    CosPhi0 = cosf(segment->Phi0);
    SinPhi0 = sinf(segment->Phi0);
    
    CosZeta = cosf(zeta);
    SinZeta = sinf(zeta);
    
    dX = CosPsi0*CosTheta0*CosZeta - (CosPsi0*SinTheta0*CosPhi0 + SinPsi0*SinPhi0)*SinZeta;
    dY = SinPsi0*CosTheta0*CosZeta - (SinPsi0*SinTheta0*CosPhi0 - CosPsi0*SinPhi0)*SinZeta;
    dZ = -SinTheta0*CosZeta - CosTheta0*CosPhi0*SinZeta;
    
    // ------------------------------------------------------------------
    // If both dX and dY are zero, (i.e., theta = 90deg case)
    // then generate warning = 1
    // ------------------------------------------------------------------
    if (fabs(dX) < 0.001f && fabs(dY) < 0.001f){
      Warning = 1;
      *Psi = 0;
    }
    else{
      *Psi = atan2f(dY, dX);
    }
    
    *Theta = atan2f(-dZ, sqrt(dX*dX + dY*dY));
  }
  
  return(Warning);
}

void find_start_position_for_deep_stall(float pNgnd, float pEgnd, float H_deep_stall, float psi_select, float VwindN, float VwindE, float *pNstart, float *pEstart, float *pNdeep, float *pEdeep)
{
  int Flag_Found_for_MaxInnerProduct;
  float min_inner_product, max_inner_product;
  float psi_nominal_test, a, b, den, inner_product, psi_nominal_for_max_inner_product, psi_nominal_for_min_inner_product, psi_nominal;
  float VnominalN, VnominalE, VnominalD, Lx, gamma_nominal;
  
  // -------------------
  // Compute psi_nominal
  min_inner_product = -0.9f;
  max_inner_product = 0.9f;
  Flag_Found_for_MaxInnerProduct = 0;
  for (psi_nominal_test = (psi_select - PI32*0.5); psi_nominal_test <= (psi_select + PI32*0.5); psi_nominal_test += D2R32(1.0f)){
    a = Approach.Vair_nominal_deep_stall*cosf(Approach.gamma_air_nominal_deep_stall)*cosf(psi_nominal_test) + VwindN;
    b = Approach.Vair_nominal_deep_stall*cosf(Approach.gamma_air_nominal_deep_stall)*sinf(psi_nominal_test) + VwindE;
    den = sqrtf(a*a + b*b);
    if (den < 0.000001) continue;
    
    inner_product = (a*cos(psi_select) + b*sin(psi_select)) / den;
    
    if (inner_product > max_inner_product){
      psi_nominal_for_max_inner_product = psi_nominal_test;
      max_inner_product = inner_product;
      Flag_Found_for_MaxInnerProduct = 1;
    }
    
    if (inner_product < min_inner_product){
      psi_nominal_for_min_inner_product = psi_nominal_test;
      min_inner_product = inner_product;
    }
  }
  if (Flag_Found_for_MaxInnerProduct > 0){
    psi_nominal = psi_nominal_for_max_inner_product;
  }
  else{
    psi_nominal = psi_nominal_for_min_inner_product;
  }
  
  // ----------------------
  // compute VnominalN,E,D
  VnominalN = Approach.Vair_nominal_deep_stall*cosf(psi_nominal)*cosf(Approach.gamma_air_nominal_deep_stall) + VwindN;
  VnominalE = Approach.Vair_nominal_deep_stall*sinf(psi_nominal)*cosf(Approach.gamma_air_nominal_deep_stall) + VwindE;
  VnominalD = -Approach.Vair_nominal_deep_stall*sinf(Approach.gamma_air_nominal_deep_stall);
  
  // ----------------------------
  // compute gamma_nominal and Lx
  gamma_nominal = -atan2f(VnominalD, VnominalN*cosf(psi_select) + VnominalE*sinf(psi_select));
  Lx = -H_deep_stall / tanf(gamma_nominal);
  
  // -----------------------------------
  // Compute pNEDdeep
  *pNdeep = pNgnd - Lx*cosf(psi_select);
  *pEdeep = pEgnd - Lx*sinf(psi_select);
  
  // -----------------------------------
  // Finally compute pNstart and pEstart
  *pNstart = *pNdeep - (VwindN + 0.5f*Approach.V_before_deep_stall*cos(psi_nominal))*Approach.dT_deep_stall;
  *pEstart = *pEdeep - (VwindE + 0.5f*Approach.V_before_deep_stall*sin(psi_nominal))*Approach.dT_deep_stall;
}


float circle_around_home_guidance(float R_ref, float rA_N, float rA_E, float v_N, float v_E, float vWind_N, float vWind_E, char FlagStart)
{
  static float pN_ref = 0.0f, pE_ref = 0.0f;    // fixed value for home position
  static float Turn_Direction = 1.0f;
  
  float ksi, sin_eta, DampingRatio, rTA;
  float phi_cmd;
  
  if (FlagStart == 1){         // 처음 호출되면
    // select turn direction considering the velocity direction and the home reference location
    if ((v_N*(pE_ref - rA_E) - v_E*(pN_ref - rA_N)) >= 0.0f) Turn_Direction = 1.0f;  // right turn
    else                                             Turn_Direction = -1.0f;  // left turn
  }
  
  // ------------------------------------
  // Distance between aircraft and home
  // ------------------------------------
  rTA = sqrtf((pN_ref - rA_N)*(pN_ref - rA_N) + (pE_ref - rA_E)*(pE_ref - rA_E));
  
  // ------------------------------------------------------------------------------
  // compute ksi to be used for wind compensation and/or moving target compensation
  // ------------------------------------------------------------------------------
  ksi = compute_ksi(v_N, v_E, vWind_N, vWind_E, 0.0f, 0.0f);
  
  // ------------------------------------------------
  // compute sin(eta) for side-bearing angle guidance
  // ------------------------------------------------
  sin_eta = compute_sin_eta_from_GPS(rA_N, rA_E, v_N, v_E, pN_ref, pE_ref, 0.0, 0.0);
  
  // --------------------------------------------------------------------
  // Scheduling of dampingRatio and Side-bearing angle guidance law
  // --------------------------------------------------------------------
  DampingRatio = (-0.1 / R_ref)*(rTA - 3.0*R_ref) + 0.6; // =((0.5-0.6)/(4.0*Rref-3.0*Rref))*(rTA-3.0*Rref)+0.6;
  if (DampingRatio > 0.6) DampingRatio = 0.6;
  if (DampingRatio < 0.5) DampingRatio = 0.5;
  
  // -------------------
  // roll angle command
  // -------------------
  phi_cmd = side_bearing_angle_guidance((int)Turn_Direction, v_N, v_E, 0.0, 0.0, R_ref, sin_eta, ksi, DampingRatio);
  
  return(phi_cmd);
}


float Convert_An_cmd_to_Phi_Cmd(float an_cmd, float Vgnd, float Vair, float Vwind)
{
  float cosZeta, as_cmd, phi_cmd;
  // CrossWind Correction
  //cosZeta = (Ctrl.Vgnd*Ctrl.Vgnd + Vair_est_filtered_lim*Vair_est_filtered_lim - Vwind_est*Vwind_est)/(2.0*Ctrl.Vgnd*Vair_est_filtered_lim);
  //cosZeta = cos(atan2(uStrain.vE,uStrain.vN) - uStrain.psi);
  //cosZeta = (Ctrl.Vgnd*Ctrl.Vgnd + Ctrl.Vair*Ctrl.Vair - Vwind_est*Vwind_est)/(2.0*Ctrl.Vgnd*Ctrl.Vair);
  cosZeta = (Vgnd*Vgnd + Vair*Vair - Vwind*Vwind) / (2.0f*Vgnd*Vair);
  if (cosZeta > 1.0) cosZeta = 1.0;
  if (cosZeta<0.3) cosZeta = 0.3;
  as_cmd = an_cmd / cosZeta;
  phi_cmd = (as_cmd) *GRAVITY_ACCELERATION_DIV_FLOAT; // atan(as_cmd/g) ~= as_cmd/g
  if (phi_cmd >  D2R32(30.0)) phi_cmd = D2R32(30.0f);
  if (phi_cmd < -D2R32(30.0)) phi_cmd = -D2R32(30.0);
  
  return(phi_cmd);
}




int Setup_Target_Points(int CHOICE, double lat_ref, double lon_ref)
{
  int i;
  int Nt;     // Number of Commanded Targets
  
  //float lat_tmp;
  //float lon_tmp;
  switch (CHOICE){
    
  case 0:
    // near Cross-road
    Target[0].latitude = 37.603146;     // was  37.603815
    Target[0].longitude = 126.864192;     // was 126.864818
    Target[0].altitude = 100.0;
    Target[0].loitering_seconds = 259200.0; // 10000.0;
    Target[0].loitering_radius = 150;
    Nt = 1;
    break;
  default:
    Target[0].latitude = 37.603146;     // was  37.603815
    Target[0].longitude = 126.864192;     // was 126.864818
    Target[0].altitude = 100.0;
    Target[0].loitering_seconds = 259200.0; // 10000.0;
    Target[0].loitering_radius = 150;
    Nt = 1;
    break;
    //		
    //	case 1:
    //		// near Cross-road
    //		Target[0].Lat = 37.603615;
    //		Target[0].Lon = 126.864618;
    //		Target[0].H = 100;
    //		Target[0].LoiterSec = 60;
    //		Target[0].R_Ref = 100;
    //		
    //		// hangar
    //		Target[1].Lat = 37.606486;
    //		Target[1].Lon = 126.861835;
    //		Target[1].H = 100;
    //		Target[1].LoiterSec = 0.0;
    //		Target[1].R_Ref = 0;
    //		
    //		// Small Bridge
    //		Target[2].Lat = 37.602640;
    //		Target[2].Lon = 126.861227;
    //		Target[2].H = 100;
    //		Target[2].LoiterSec = 0.0;
    //		Target[2].R_Ref = 0;
    //		
    //		// Basketball Court
    //		Target[3].Lat = 37.601933;
    //		Target[3].Lon = 126.866532;
    //		Target[3].H = 100;
    //		Target[3].LoiterSec = 0.0;
    //		Target[3].R_Ref = 0.0;
    //		
    //		// near Cross-road
    //		Target[4].Lat = 37.603615;
    //		Target[4].Lon = 126.864618;
    //		Target[4].H = 100;
    //		Target[4].LoiterSec = 10000.0;
    //		Target[4].R_Ref = 100;
    //		
    //		Nt = 5;
    //		break;
    //		
    //	case 2:
    //		
    //		// Runway Entrance
    //		Target[0].Lat = 37.604019;
    //		Target[0].Lon = 126.864760;
    //		Target[0].H = 120.0;
    //		Target[0].LoiterSec = 100.0;
    //		Target[0].R_Ref = 100;
    //		
    //		// Basketball Court
    //		Target[1].Lat = 37.601933;
    //		Target[1].Lon = 126.866532;
    //		Target[1].H = 120.0;
    //		Target[1].LoiterSec = 100.0;
    //		Target[1].R_Ref = 100;
    //		
    //		// Small Bridge
    //		Target[2].Lat = 37.602640;
    //		Target[2].Lon = 126.861227;
    //		Target[2].H = 120.0;
    //		Target[2].LoiterSec = 100.0;
    //		Target[2].R_Ref = 100;
    //		
    //		// Runway 14 mark
    //		Target[3].Lat = 37.603920;
    //		Target[3].Lon = 126.865450;
    //		Target[3].H = 120.0;
    //		Target[3].LoiterSec = 10000.0;
    //		Target[3].R_Ref = 100;
    //		
    //		Nt = 4;
    //		break;
    //		
    //	case 3:
    //		
    //		// Cross-road
    //		Target[0].Lat = 37.603815;
    //		Target[0].Lon = 126.864818;
    //		Target[0].H = 100.0;
    //		Target[0].LoiterSec = 30.0;
    //		Target[0].R_Ref = 100;
    //		Target[0].Video = 0;
    //		Target[0].Photo = 0;
    //		
    //		// hangar
    //		Target[1].Lat = 37.606486;
    //		Target[1].Lon = 126.861835;
    //		Target[1].H = 120.0;
    //		Target[1].LoiterSec = 0.0;
    //		Target[1].R_Ref = 0;
    //		Target[1].Video = 0;
    //		Target[1].Photo = 1;
    //		
    //		// Small Bridge
    //		Target[2].Lat = 37.602640;
    //		Target[2].Lon = 126.861227;
    //		Target[2].H = 100.0;
    //		Target[2].LoiterSec = 0.0;
    //		Target[2].R_Ref = 0;
    //		Target[2].Video = 0;
    //		Target[2].Photo = 0;
    //		
    //		// Basketball Court
    //		Target[3].Lat = 37.601933;
    //		Target[3].Lon = 126.866532;
    //		Target[3].H = 120.0;
    //		Target[3].LoiterSec = 60.0;
    //		Target[3].R_Ref = 100;
    //		Target[3].Video = 1;
    //		Target[3].Photo = 1;
    //		
    //		// Cross-road
    //		Target[4].Lat = 37.603815;
    //		Target[4].Lon = 126.864818;
    //		Target[4].H = 100.0;
    //		Target[4].LoiterSec = 0.0;
    //		Target[4].R_Ref = 0;
    //		Target[4].Video = 0;
    //		Target[4].Photo = 1;
    //		
    //		// hangar
    //		Target[5].Lat = 37.606486;
    //		Target[5].Lon = 126.861835;
    //		Target[5].H = 120.0;
    //		Target[5].LoiterSec = 0.0;
    //		Target[5].R_Ref = 0;
    //		Target[5].Video = 1;
    //		Target[5].Photo = 0;
    //		
    //		// Small Bridge
    //		Target[6].Lat = 37.602640;
    //		Target[6].Lon = 126.861227;
    //		Target[6].H = 100.0;
    //		Target[6].LoiterSec = 0.0;
    //		Target[6].R_Ref = 0;
    //		Target[6].Video = 0;
    //		Target[6].Photo = 1;
    //		
    //		// Student Center
    //		Target[7].Lat = 37.600060;
    //		Target[7].Lon = 126.864618;
    //		Target[7].H = 120.0;
    //		Target[7].LoiterSec = 0.0;
    //		Target[7].R_Ref = 0;
    //		Target[7].Video = 1;
    //		Target[7].Photo = 1;
    //		
    //		
    //		// Basketball Court
    //		Target[8].Lat = 37.601933;
    //		Target[8].Lon = 126.866532;
    //		Target[8].H = 100.0;
    //		Target[8].LoiterSec = 0.0;
    //		Target[8].R_Ref = 0;
    //		Target[8].Video = 1;
    //		Target[8].Photo = 0;
    //		
    //		// Cross-road
    //		Target[9].Lat = 37.603815;
    //		Target[9].Lon = 126.864818;
    //		Target[9].H = 120.0;
    //		Target[9].LoiterSec = 1000.0;
    //		Target[9].R_Ref = 100;
    //		Target[9].Video = 0;
    //		Target[9].Photo = 0;
    //		
    //		Nt = 10;
    //		break;
  }
  
  for (i = 0; i < Nt; i++){
    Convert_LL_to_NE(Target[i].latitude, Target[i].longitude, &(Target[i].position_north), &(Target[i].position_east), lat_ref, lon_ref);
  }
  
  return(Nt);
}

float Rate_Limit_Vair_Cmd(float vair_cmd, int mode_switching, float vair_current, float dt)
{
  static float vair_cmd_rate_lim = AIRSPEED_NOMINAL;
  
  if (mode_switching != 0){
    vair_cmd_rate_lim = vair_current;
  }
  else{
    if (vair_cmd > vair_cmd_rate_lim) vair_cmd_rate_lim = vair_cmd_rate_lim + 0.2f*(dt);    // rate limit in the increasing direction 0.5 [m/s] per second
    else if (vair_cmd < vair_cmd_rate_lim) vair_cmd_rate_lim = vair_cmd_rate_lim - 0.2f*(dt);    // rate limit in the decreasing direction 
    else vair_cmd_rate_lim = vair_cmd;
  }
  return(vair_cmd_rate_lim);
}


float Rate_Limit_H_Cmd(float h_cmd, int mode_switching, float h_current,float dt)
{
  static float h_cmd_rate_lim = 100.0f;
  
  if (mode_switching != 0){
    h_cmd_rate_lim = h_current;
  }
  else{
    if(h_cmd < h_cmd_rate_lim) h_cmd_rate_lim = h_cmd_rate_lim - 1.0f*dt;
    else if (h_cmd >= h_cmd_rate_lim) h_cmd_rate_lim = h_cmd_rate_lim + 1.0f*dt;     // rate limit only in the decreasing direction
    else h_cmd_rate_lim = h_cmd;
  }
  return(h_cmd_rate_lim);
}


// 뒷바람 상황을 만들지 않기 위해 바람과 직각인 두 경로점 사이를 왕복하기 위한 유도
float Create_Phi_Cmd_Under_Strong_Wind(float pN0, float pE0 ,
                                       float pN, float pE, 
                                       float vN, float vE,  
                                       float psi_wind, 
                                       int FirstTimeAutoCrab, 
                                       double *Lat_wp, double *Lon_wp,
                                       double latitude_reference, double longitude_reference,
                                       float KpsiC, float *psiC_cmd)
{
  static int Mode;                    // Crab 상태에서 세부 모드를 나타내기 위한 변수
  static float pN1, pE1, pN3, pE3;   // 좌우 경로점 북/동 성분
  static float TH = 30.0f;  	        // 경로점 근접 판단을 위한 임계값
  static float Lx = 150.0f;          // 중심으로 부터 각 경로점까지의 거리 (즉 경로점들 사이 거리의 0.5배)
  
  float phi_cmd;                      // 롤각 명령
  float xdot,ydot;                    // crab 상태에서의 국소 좌표계에 대한 항공기 속도성분
  double Lat, Lon;                    // 위도, 경도 [deg]
  float Distance_Remaining = 0.0f;     // 경로점 유도시 경로점까지의 남은 거리
  
  xdot = -vE*cosf(psi_wind) + vN*sinf(psi_wind);        // dx/dt (비고: crab 기동의 중심점을 기준으로 양끝점 방향이 x, 그와 수직인 방향이 y)
  ydot = -vE*sinf(psi_wind) - vN*cosf(psi_wind);        // dy/dt
  
  
  if(FirstTimeAutoCrab!=0){             // 처음 호출되었을 때 초기화
    
    if(xdot>0.0) Mode = 1;          // 처음 가고 있던 방향으로 모드를 설정한다.
    else         Mode = 3;          // 처음 가고 있던 방향으로 모드를 설정한다.
  }
  
  // --------------------------------------------
  // Crab 모드에 따른 롤각 명령 생성
  // 모드  1: (pN1,pE1) 경로점 유도를 위한 롤각 명령
  // 모드  2: 롤각명령 = (-) constant
  // 모드  3: (pN2,pE2) 경로점 유도를 위한 롤각 명령
  // Mode  4: 롤각명령  = (+) constant
  // --------------------------------------------
  if(Mode == 1 || Mode == 3){
    
    pN1 = pN0 + Lx*sinf(psi_wind);     // 모드 1 에서의 경로점 북-성분
    pE1 = pE0 - Lx*cosf(psi_wind);     // 모드 1 에서의 경로점 동-성분
    pN3 = pN0 - Lx*sinf(psi_wind);     // 모드 3 에서의 경로점 북-성분
    pE3 = pE0 + Lx*cosf(psi_wind);     // 모드 3 에서의 경로점 동-성분
    
    Convert_NE_to_LL(pN, pE, &Lat, &Lon,latitude_reference,longitude_reference);                           // pN, pE 를 위도 경도로 변환
    if(Mode == 1) Convert_NE_to_LL(pN1,pE1, Lat_wp, Lon_wp,latitude_reference,longitude_reference);        // Crab 모드 1의 경로점을 위도/고도로 변환
    if(Mode == 3) Convert_NE_to_LL(pN3,pE3, Lat_wp, Lon_wp,latitude_reference,longitude_reference);        // Crab 모드 3의 경로점을 위도/고도로 변환
    
    phi_cmd = waypoint_guidance(Lat, Lon, *Lat_wp, *Lon_wp, vN, vE, KpsiC, &Distance_Remaining, psiC_cmd);  // 경로점 유도
    if(phi_cmd>D2R32(12.5f))
    {
      phi_cmd = D2R32(12.5f);
    }
    if(phi_cmd<D2R32(-12.5f))
    {
      phi_cmd = -D2R32(12.5f);
    }
  }
  if(Mode == 2)  phi_cmd = -D2R32(10.0f);        // 고정값 사용
  if(Mode == 4)  phi_cmd =  D2R32(10.0f);        // 고정값 사용
  
  // -----------------------------------------------------------------------------------
  // Crab 모드 스위칭. 일반적으로 1 => 2 => 3 => 4 => 1 => ... 순으로 변한다.
  // -----------------------------------------------------------------------------------
  if(Mode == 1 && Distance_Remaining < TH)           Mode = 2;       // 경로점 비행에서는 경로점에 근접하면 다음 모드로 변경한다.
  else if(Mode == 2 && xdot < 0.0 && ydot < 0.0)     Mode = 3;        // 진행방향이 바뀌고 안쪽으로 수렴하기 시작하면 다음 모드로 변경한다.
  else if(Mode == 3 && Distance_Remaining < TH)      Mode = 4;        // 경로점 비행에서는 경로점에 근접하면 다음 모드로 변경한다.
  else if(Mode == 4 && xdot > 0.0 && ydot < 0.0)     Mode = 1;        // 진행방향이 바뀌고 안쪽으로 수렴하기 시작하면 다음 모드로 변경한다.
  
  return(phi_cmd);
}

void body2ned_Z(float x, float y, float z, float phi, float theta, float *D)
{
  *D =  -sinf(theta)*x+cosf(theta)*sinf(phi)*y+cosf(theta)*cosf(phi)*z;
}