#include <AP_Common.h>
#include <AP_Math.h>
#include <AP_Param.h>
#include <AP_Progmem.h>
#include <AP_ADC.h>
#include <AP_InertialSensor.h>
#include <AP_Compass.h>
#include <AP_Declination.h>
#include <AP_HAL.h>
#include <AP_HAL_AVR.h>
#include <PID.h>
#include <AP_GPS.h>
#include <AP_AHRS.h>
#include <AP_Airspeed.h>



#define RC_THR_MIN   1016
#define RC_THR_MAN   2020
#define RC_YAW_MIN   1016
#define RC_YAW_MAX   2020
#define RC_PIT_MIN   1016
#define RC_PIT_MAX   2020
#define RC_ROL_MIN   1016
#define RC_ROL_MAX   2020

#define MOTOR_FL   2    // Front left    
#define MOTOR_FR   0    // Front right
#define MOTOR_BL   1    // back left
#define MOTOR_BR   3    // back right

#define HIGH 1
#define LOW 0
#define A_LED_PIN 27
#define C_LED_PIN 25
#define LED_ON           LOW
#define LED_OFF          HIGH
const AP_HAL::HAL& hal = AP_HAL_AVR_APM2;  
AP_InertialSensor_MPU6000 ins;
AP_Compass_HMC5843 compass;
GPS *g_gps;
AP_AHRS_DCM  ahrs(&ins, g_gps);

uint32_t timer;


long map(long x, long in_min, long in_max, long out_min, long out_max)
{
  return (x - in_min) * (out_max - out_min + 1) / (in_max - in_min + 1) + out_min;
}

#define wrap_180(x) (x < -180 ? x+360 : (x > 180 ? x - 360: x))

PID pids[6];
#define PID_PITCH_RATE 0
#define PID_ROLL_RATE 1
#define PID_PITCH_STAB 2
#define PID_ROLL_STAB 3
#define PID_YAW_RATE 4
#define PID_YAW_STAB 5
#define MAG_ORIENTATION  AP_COMPASS_APM2_SHIELD

static int unlock_flag = 0;


static void flash_leds(bool on)
{
    hal.gpio->write(A_LED_PIN, on ? LED_OFF : LED_ON);
    hal.gpio->write(C_LED_PIN, on ? LED_ON : LED_OFF);
}

void setup() 
{
  hal.gpio->pinMode(A_LED_PIN, GPIO_OUTPUT);
  hal.gpio->pinMode(C_LED_PIN, GPIO_OUTPUT);
  
  // Enable the motors and set at 400Hz update
  hal.rcout->set_freq(0xF, 400);
  hal.rcout->enable_mask(0xFF);

  // PID Configuration
  pids[PID_PITCH_RATE].kP(0.18);
  pids[PID_PITCH_RATE].kI(0.001);
  pids[PID_PITCH_RATE].kD(0.004);
  pids[PID_PITCH_RATE].imax(5);
  
  
  pids[PID_ROLL_RATE].kP(0.18);
  pids[PID_ROLL_RATE].kI(0.001);
  pids[PID_ROLL_RATE].kD(0.004);
  pids[PID_ROLL_RATE].imax(5);
  

  pids[PID_YAW_RATE].kP(0.25);
  pids[PID_YAW_RATE].kI(0.02);
  pids[PID_YAW_RATE].kD(0.002);
  pids[PID_YAW_RATE].imax(8);
  

  pids[PID_PITCH_STAB].kP(5);
  pids[PID_PITCH_STAB].kI(0.05);
  pids[PID_PITCH_STAB].imax(8);
  
  pids[PID_ROLL_STAB].kP(5);
  pids[PID_ROLL_STAB].kI(0.05);
  pids[PID_ROLL_STAB].imax(8);
  
  pids[PID_YAW_STAB].kP(6);
  pids[PID_YAW_STAB].kI(0.02);
  pids[PID_YAW_STAB].imax(8);

 
  hal.gpio->pinMode(40, GPIO_OUTPUT);
  hal.gpio->write(40, 1);
  
  
  ins.init(AP_InertialSensor::COLD_START, 
			 AP_InertialSensor::RATE_200HZ,
                        flash_leds);
  ins.init_accel(flash_leds);

  compass.set_orientation(MAG_ORIENTATION);

  hal.scheduler->suspend_timer_procs();  // stop bus collisions
  ahrs.init();
  hal.scheduler->resume_timer_procs();
  
  if( compass.init() ) {
        hal.console->printf("Enabling compass\n");
        ahrs.set_compass(&compass);
    } else {
        hal.console->printf("No compass detected\n");
    } 
  compass.set_offsets(0,0,0); 
  compass.set_declination(ToRad(0.0)); 
  
  hal.scheduler->delay(1000);
  timer = hal.scheduler->micros();   
  
}

void loop() 
{  
      
  static float yaw_target   = 0;

  compass.accumulate();
  if((hal.scheduler->micros()- timer) > 50*1000L)
    {
        timer = hal.scheduler->micros();
        compass.read();
    }   
        unsigned long read_time = hal.scheduler->micros() - timer;
        float heading;

        if (!compass.healthy) {
            hal.console->println("not healthy");
            return;
        }
        heading = compass.calculate_heading(ahrs.get_dcm_matrix()); 
        compass.null_offsets();
        
         
  while (ins.num_samples_available() == 0);
  
  uint16_t channels[8];  
  
  
  hal.rcin->read(channels, 8);
  
  long rcthr, rcyaw, rcpit, rcroll;   
  
  rcthr = channels[2];
  rcyaw =  map(channels[3], RC_YAW_MIN, RC_YAW_MAX, -150, 150);
  rcpit =  map(channels[1], RC_PIT_MIN, RC_PIT_MAX, -15, 15);
  rcroll = map(channels[0], RC_ROL_MIN, RC_ROL_MAX, -15, 15);
  /*
  hal.console->printf_P(
            PSTR("individual read %d: %d %d %d %d %d %d %d %d\r\n"),
            
            channels[0], channels[1], channels[2], channels[3],
            channels[4], channels[5], channels[6], channels[7]);
  */
  
  ahrs.update();
  float roll_angle,pitch_angle,yaw_angle;  
  
  roll_angle  = ToDeg(ahrs.roll) ;
  pitch_angle = ToDeg(ahrs.pitch) ;
  yaw_angle   = ToDeg(heading) ;
  
  Vector3f gyro = ins.get_gyro();
  float Pitch_rate = ToDeg(gyro.y); 
  float Roll_rate  = ToDeg(gyro.x);
  float Yaw_rate   = ToDeg(gyro.z); 
  
  /*while (unlock_flag == 0){
	hal.rcin->read(channels, 8);
	static int count = 0; 
        bool on;
        hal.gpio->write(A_LED_PIN, on);
        hal.gpio->write(C_LED_PIN, ~on);
        hal.scheduler->delay(100);
        hal.gpio->write(C_LED_PIN, on);
        
	if ((channels[3] >= RC_YAW_MAX)&&(channels[0]<= RC_ROL_MIN)&&(channels[1]>= RC_PIT_MAX)&&(channels[2]<= RC_THR_MIN)){
			
		 hal.scheduler->delay(1000);
                  count = count + 1;
          }
		
	 if (count > 3){
		 unlock_flag = 1;
	 }
  
  }*/
  
  hal.gpio->pinMode(A_LED_PIN, GPIO_OUTPUT);
  hal.gpio->pinMode(C_LED_PIN, GPIO_OUTPUT);
   
  
  if(rcthr > 1050) {   // min thr for safety
        /*if (abs(rcpit - pitch_angle) < 1) {pids[PID_PITCH_STAB].kI(0);}
          if (abs(rcroll - roll_angle) < 1) {pids[PID_ROLL_STAB].kI(0);}
          if (abs(yaw_target - yaw_angle) < 1) {pids[PID_YAW_STAB].kI(0);}
        */
        // pid euler angle control
        float pitch_stab_output = constrain(pids[PID_PITCH_STAB].get_pid((float)rcpit - pitch_angle, 1), -200, 200); 
        float roll_stab_output = constrain(pids[PID_ROLL_STAB].get_pid((float)rcroll - roll_angle, 1), -200, 200);
        float yaw_stab_output = constrain(pids[PID_YAW_STAB].get_pid(wrap_180(yaw_target - yaw_angle), 1), -360, 360);
        
        if(abs(rcyaw ) > 5) {
        yaw_stab_output = rcyaw;
        yaw_target = yaw_angle;   // remember this yaw for when pilot stops
        }
        
       /* if (abs(pitch_stab_output - Pitch_rate) < 2) {pids[PID_PITCH_RATE].kI(0);}
          if (abs(roll_stab_output - Roll_rate) < 2) {pids[PID_ROLL_RATE].kI(0);}
          if (abs(yaw_stab_output - Yaw_rate) < 2) {pids[PID_YAW_RATE].kI(0);}
        */
          //pid for rate control
        long pitch_output =  (long) constrain(pids[PID_PITCH_RATE].get_pid(pitch_stab_output - Pitch_rate, 1), - 500, 500);  
        long roll_output  =  (long) constrain(pids[PID_ROLL_RATE].get_pid(roll_stab_output - Roll_rate, 1), -500, 500);  
        long yaw_output   =  (long) constrain(pids[PID_YAW_RATE].get_pid(yaw_stab_output - Yaw_rate, 1), -500, 500);  
         
        

        hal.rcout->write(MOTOR_FR, rcthr - roll_output + pitch_output); // + yaw_output
        hal.rcout->write(MOTOR_BL, rcthr + roll_output - pitch_output); // + yaw_output
	hal.rcout->write(MOTOR_FL, rcthr + roll_output + pitch_output); // - yaw_output
	hal.rcout->write(MOTOR_BR, rcthr - roll_output - pitch_output); // - yaw_output
        hal.console->printf_P(
	          PSTR("roll_angle:%4.1f  pitch_angle:%4.1f   yaw_angle:%4.1f  roll_gyro:%4.1f  Pitch_gyro:%4.1f   YAW_gyro:%4.1f  yaw_target:%4.1f \n"),
                      
			  roll_angle,
			  pitch_angle,
                          yaw_angle,
                          Roll_rate,
                          Pitch_rate,
                          Yaw_rate,
                          yaw_target);
	
}
        
	        
 else {  // MOTORS OFF
        hal.rcout->write(MOTOR_FR, 1000);
	hal.rcout->write(MOTOR_BL, 1000);
	hal.rcout->write(MOTOR_FL, 1000);
	hal.rcout->write(MOTOR_BR, 1000);

        hal.console->printf_P(
	          PSTR("roll_angle:%4.1f  pitch_angle:%4.1f   yaw_angle:%4.1f  roll_gyro:%4.1f  Pitch_gyro:%4.1f   YAW_gyro:%4.1f  yaw_target:%4.1f \n"),                      
			  roll_angle,
			  pitch_angle,
                          yaw_angle,
                          Roll_rate,
                          Pitch_rate,
                          Yaw_rate,
                          yaw_target);

        yaw_target = yaw_angle;
	
	for(int i=0; i<6; i++) // reset I integrals whilst on the ground
		pids[i].reset_I();
}
       /*hal.console->printf_P(
	          PSTR("r:%4.1f  p:%4.1f   y:%4.1f  \n"),
                      
			  Roll_rate,
			  Pitch_rate,c
                          Yaw_rate); */
           
 
}

AP_HAL_MAIN(); 
