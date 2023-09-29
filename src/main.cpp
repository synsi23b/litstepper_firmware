#include <synhal.h>


#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"

#include "CO_402.h"

#include "../stmbase/CANopenNode/301/CO_ODinterface.h"
#include "OD.h"

#include "motorcontrol.h"

#include <cmath>


AS5600Multiturn pos_1;
AS5600Multiturn pos_2;
AS5600Multiturn pos_3;

Tmc22xx mot_1;
Tmc22xx mot_2;
Tmc22xx mot_3;

State402 motor_state_1;
State402 motor_state_2;
State402 motor_state_3;

syn::Gpio led_test;

#define MOTORS_USART_NUM 2
#define MOT_1_ENN_PORT 'b'
#define MOT_1_ENN_PIN 13
#define MOT_1_DIR_PORT 'b'
#define MOT_1_DIR_PIN 15
#define MOT_1_STP_PORT 'a'
#define MOT_1_STP_PIN 8
#define MOT_1_TIMER_NUM 1
#define MOT_1_TIMER_CHN 1
#define MOT_1_USART_ADDR 0



class ServoLoop : public syn::Thread
{
public:
  ServoLoop() : syn::Thread("Servoloop", SYN_OS_PRIO_NORMAL, 256, _stack)
  {
  }

  void run()
  {
    sleep(200); // initialize other tasks first

    pos_1.init(1, true, 30);
    //pos_2.init(1, true, 30);
    //pos_3.init(2, false, 30);

    {
      syn::Gpio enn(MOT_1_ENN_PORT, MOT_1_ENN_PIN);
      syn::Gpio dir(MOT_1_DIR_PORT, MOT_1_DIR_PIN);

      mot_1.init(enn, dir, 
                MOT_1_TIMER_NUM, MOT_1_TIMER_CHN, 
                MOT_1_STP_PORT, MOT_1_STP_PIN, 
                MOTORS_USART_NUM, MOT_1_USART_ADDR,
                false);
    }

    int32_t target_pos = 0;
    const int32_t tick_per_rev = 4096;
    const int32_t max_speed = tick_per_rev * 2;
    const int32_t hz_per_rev = 512 * 200;
    int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;
    int32_t cur_set_speed = 0;
    int32_t last_target = 0;
    bool target_reached = false;
    
    led_test.set();
    syn::Rate<250> rate;
    rate.init();
    mot_1.enable();

    while (1)
    {
      
      if(motor_state_1.getMode() == State402::Profiled_Position)
      {
        target_pos = OD_RAM.x607A_targetPosition;
        if(target_pos != last_target)
        {
          last_target = target_pos;
          target_reached = false;
        }
        if(pos_1.update())
        {
          int32_t pos = pos_1.position();
          OD_RAM.x6064_positionActualValue = pos;
          if(pos == target_pos)
          {
            target_reached = true;
          }
          int32_t speed = pos_1.speed();
          OD_RAM.x606C_velocityActualValue = speed;

          speed = calc_new_speed(speed, pos, target_pos, max_speed, target_reached);
          //printf("spe %d set %d\n", speed, nspeed);
          if(cur_set_speed != speed)
          {
            cur_set_speed = speed;
            // speed is in position clicks, convert to motor-hz
            // take into account that the multiplicator is 128 higher than it should to avoid rounding problems
            speed = (speed * speed_multi_128) / 128;
            mot_1.set_speed(speed);
          }
        }
      }
      rate.sleep();
    }
  }
private:
  static int32_t calc_new_speed(int32_t cur_speed, int32_t cur_pos, int32_t target, int32_t max_speed, bool target_reached)
  {
    int32_t speed = 0;
    int32_t diff = cur_pos - target;
    int32_t absdiff = abs(diff);

    //printf("%d %d\n", cur_pos, target);
    
    if(absdiff < 2 && target_reached)
      return 0;

    if(absdiff > 42 && absdiff < max_speed)
    {
      speed = -((diff * absdiff) / 32);
    }
    else
    {
      speed = -diff;
    }

    if (speed > 0 && speed > max_speed)
    {
      speed = max_speed;
    }
    else if (speed < 0 && speed < (-max_speed))
    {
      speed = -max_speed;
    }
    return speed;
  }

  uint32_t _stack[256];
};


// Lowest priority thread
// process potentially long running CAN tasks
// wake up higher priority threads if neccessairy
// can do application code after call to process
class CANopenApp : public syn::Thread
{
public:
  CANopenApp() : syn::Thread("CAN_app", SYN_OS_PRIO_LOW, 200, _stack)
  {
  }

  void run()
  {
    led_gr.init('c', 14);
    led_gr.mode(syn::Gpio::out_push_pull);
    led_rd.init('c', 13);
    led_rd.mode(syn::Gpio::out_push_pull);

    syn::CANopenNode::init(23, 500);

    motor_state_1.init(&OD_RAM.x6041_statusWord, &OD_RAM.x6061_modesOfOperationDisplay);


    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      motor_state_1.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
      syn::Thread::sleep(1);
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;

  uint32_t _stack[200];
};


ServoLoop servoloop;
//MotorReader motorread;
//SensorReader sensortask;

CANopenApp canprocess;


int main(void)
{
  // initialize System and RTOS
  syn::System::init();

  led_test.init('a', 9);
  led_test.mode(syn::Gpio::out_push_pull);

  // start all Tasks, will run after System::spin()
  servoloop.start();
  //motorread.start();
  //sensortask.start();
  
  canprocess.start();

  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
