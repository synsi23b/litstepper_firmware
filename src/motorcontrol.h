#pragma once
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"
#include "../stmbase/drivers/as5600/as5600.h"
#include "OD.h"
#include "CO_402.h"

#include <cmath>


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

#define MOT_2_ENN_PORT 'b'
#define MOT_2_ENN_PIN 12
#define MOT_2_DIR_PORT 'b'
#define MOT_2_DIR_PIN 1
#define MOT_2_STP_PORT 'a'
#define MOT_2_STP_PIN 15
#define MOT_2_TIMER_NUM 2
#define MOT_2_TIMER_CHN 1
#define MOT_2_USART_ADDR 1

#define MOT_3_ENN_PORT 'a'
#define MOT_3_ENN_PIN 3
#define MOT_3_DIR_PORT 'a'
#define MOT_3_DIR_PIN 0
#define MOT_3_STP_PORT 'b'
#define MOT_3_STP_PIN 4
#define MOT_3_TIMER_NUM 3
#define MOT_3_TIMER_CHN 1
#define MOT_3_USART_ADDR 2

// copied OD struct structure / alignment from OD.h
// this needs to be fixed if the order of these values change (i.e. new ones added in between)
typedef struct OD_Motor_Control_Values_t
{
  int32_t positionActualValue;
  int32_t velocityActualValue;
  int32_t targetPosition;
  uint32_t profileVelocity;
  uint32_t profileAcceleration;
} OD_Motor_Control_Values_t;


typedef struct MotorData
{
  static const int32_t tick_per_rev = 4096;
  static const int32_t max_speed = tick_per_rev * 2;
  static const int32_t hz_per_rev = 512 * 200;
  static const int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;
  // the motor CiA402 state machine
  State402 motor_state;
  // the position sensor
  AS5600Multiturn pos_sens;
  // pointers to OD values
  OD_Motor_Control_Values_t* pctrl;
  // helper to remember the last pos executed
  int32_t last_target_pos;
  // the actual stepper executing the move
  Tmc22xx motor;

  void init(uint16_t idx)
  {
    if(idx == 0)
    {
      // i2c 1, remapped = true, read status every 30 updates
      pos_sens.init(1, true, 30);
      // set up motor and IOs
      syn::Gpio enn(MOT_1_ENN_PORT, MOT_1_ENN_PIN);
      syn::Gpio dir(MOT_1_DIR_PORT, MOT_1_DIR_PIN);

      motor.init(enn, dir, 
                MOT_1_TIMER_NUM, MOT_1_TIMER_CHN, 
                MOT_1_STP_PORT, MOT_1_STP_PIN, 
                MOTORS_USART_NUM, MOT_1_USART_ADDR,
                false);
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x6064_positionActualValue);
      last_target_pos = 0;
    }
    else if(idx == 1)
    {
      // remap alternate functions to different pins
      syn::Gpio::remap(syn::Gpio::tim2_ch1_pa15_ch2_pb3);
      // i2c 1, remapped = false, read status every 30 updates
      pos_sens.init(1, false, 30);
      // set up motor and IOs
      syn::Gpio enn(MOT_2_ENN_PORT, MOT_2_ENN_PIN);
      syn::Gpio dir(MOT_2_DIR_PORT, MOT_2_DIR_PIN);

      motor.init(enn, dir, 
                MOT_2_TIMER_NUM, MOT_2_TIMER_CHN, 
                MOT_2_STP_PORT, MOT_2_STP_PIN, 
                MOTORS_USART_NUM, MOT_2_USART_ADDR,
                false);
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x6864_positionActualValue);
      last_target_pos = 0;
    }
    else if(idx == 2)
    {
      // remap alternate functions to different pins
      syn::Gpio::remap(syn::Gpio::tim3_remap_part);
      // i2c 2, remapped = false, read status every 30 updates
      pos_sens.init(2, false, 30);
      // set up motor and IOs
      syn::Gpio enn(MOT_3_ENN_PORT, MOT_3_ENN_PIN);
      syn::Gpio dir(MOT_3_DIR_PORT, MOT_3_DIR_PIN);

      motor.init(enn, dir, 
                MOT_3_TIMER_NUM, MOT_3_TIMER_CHN, 
                MOT_3_STP_PORT, MOT_3_STP_PIN, 
                MOTORS_USART_NUM, MOT_3_USART_ADDR,
                false);

      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x7064_positionActualValue);
      last_target_pos = 0;
    }
    else
    {
      while(true)
        ;
    }
  }

  void update()
  {
    if(pos_sens.update())
    {
      int32_t pos = pos_sens.position();
      pctrl->positionActualValue = pos;
      pctrl->velocityActualValue = pos_sens.speed();
      if(pctrl->targetPosition == pos)
      {
        // reached current target, reset last_target to it.
        last_target_pos = pos;
      }
      //if(motor_state.getMode() == State402::Profiled_Position)
      //{
        bool target_reached = pctrl->targetPosition == last_target_pos;
        prof_position_mode(target_reached);
        motor_state.set_target_reached(target_reached);
      //}
    }
  }

  void prof_position_mode(bool target_reached)
  {
    int32_t speed = calc_new_speed(target_reached);
    // speed is in position clicks, convert to motor-hz
    // take into account that the multiplicator is 128 higher than it should to avoid rounding problems
    speed = (speed * speed_multi_128) / 128;
    motor.set_speed(speed);
  }

  int32_t calc_new_speed(bool target_reached)
  {
    int32_t speed = 0;
    int32_t diff = pctrl->positionActualValue - pctrl->targetPosition;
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
} MotorData;

extern MotorData motors[3];