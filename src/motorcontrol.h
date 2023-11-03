#pragma once
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"
#include "../stmbase/drivers/as5600/as5600.h"
#include "OD.h"
//#include "CO_402.h"

#include <cmath>
#include <stdio.h>"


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
  uint32_t basicConfig;
  int32_t homingOffset;
  uint32_t profileAcceleration;
  uint32_t profileVelocity;
  int32_t targetPosition;
  int32_t actualPosition;
  int16_t actualSpeed;
  uint8_t controlByte;
  uint8_t statusByte;
} OD_Motor_Control_Values_t;


class MotorControl
{
public:
  enum Control {
    disabled = 0x0,
    disabled_homing = 0x2,
    disabled_position = 0x4,
    disabled_velocity = 0x8,
    enabled = 0x1,
    homing = 0x3,
    position_control = 0x5,
    velocity_control = 0x9,
  };
  enum State {
    motor_enabled = 0x01,
    motor_homing = 0x02,
    motor_position_ctrl = 0x04,
    motor_velocity_ctrl = 0x06,
    target_reached = 0x10,
  };
  enum Mode {
    mode_homing = 0x02,
    mode_position = 0x04,
    mode_velocity = 0x06
  };
  enum Error {
    i2c_com = 0x20,
    tmc_drv = 0x40
  };
  enum Config {
    motor_slot_enabled = 0x01, // required to enable the update of the motor at all, or skip it in the loop
    motor_dir = 0x02,          // reverse the motor direction
    sensor_dir = 0x04,         // reverse the sensor direction
    homing_cw = 0x10,          // home the motor in clockwise direction
    homing_ccw = 0x20          // home the motor in counter-clockwise direction
  };

  Control get_control() { return static_cast<Control>(pctrl->controlByte); }
  bool is_control_bit(Control c) { return get_control() & static_cast<uint8_t>(c); }
  bool is_enabled() { return pctrl->controlByte & State::motor_enabled; }

  uint8_t get_state() { return pctrl->statusByte & 0x1F; }
  uint8_t get_error() { return pctrl->statusByte & 0xE0; }
  Mode get_mode() { return static_cast<Mode>(pctrl->statusByte & 0x0E); }
  Mode get_mode_ctrl() { return static_cast<Mode>(pctrl->controlByte & 0x0E); }
  void set_mode_display(Mode m) { pctrl->statusByte = (pctrl->statusByte & 0xF1) | uint8_t(m); }
  void set_status_bit(State s) { pctrl->statusByte |= static_cast<uint8_t>(s); }
  void clr_status_bit(State s) { pctrl->statusByte &= ~static_cast<uint8_t>(s); }
  void set_error_bit(Error e) { pctrl->statusByte |= static_cast<uint8_t>(e); }
  void clr_error_bit(Error e) { pctrl->statusByte &= ~static_cast<uint8_t>(e); }

  bool is_config_set(Config c) { return pctrl->basicConfig & uint32_t(c); }

  static const int32_t tick_per_rev = 4096;
  //static const int32_t max_speed = tick_per_rev * 2; // read from Control_Values
  static const int32_t hz_per_rev = 512 * 200;
  static const int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;
  // the motor CiA402 state machine
  //State402 motor_state;
  // the position sensor
  AS5600Multiturn pos_sens;
  // pointers to OD values
  OD_Motor_Control_Values_t* pctrl;
  // helper to remember the last pos executed
  int32_t last_target_pos;
  // the actual stepper executing the move
  Tmc22xx motor;
  uint8_t sensor_error_counter;
  uint8_t homing_started;
  uint8_t previous_control;

  void init(uint16_t idx)
  {
    if(idx == 0)
    {
      // i2c 1, remapped = true, read status every 30 updates
      pos_sens.init(1, true, 30);
      // set up motor and IOs
      syn::Gpio enn(MOT_1_ENN_PORT, MOT_1_ENN_PIN);
      syn::Gpio dir(MOT_1_DIR_PORT, MOT_1_DIR_PIN);

      if(!motor.init(enn, dir, 
                MOT_1_TIMER_NUM, MOT_1_TIMER_CHN, 
                MOT_1_STP_PORT, MOT_1_STP_PIN, 
                MOTORS_USART_NUM, MOT_1_USART_ADDR,
                false))
      {
        printf("Error init Mot 1\n");
      }
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x2000_basicConfig);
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

      if(!motor.init(enn, dir, 
                MOT_2_TIMER_NUM, MOT_2_TIMER_CHN, 
                MOT_2_STP_PORT, MOT_2_STP_PIN, 
                MOTORS_USART_NUM, MOT_2_USART_ADDR,
                false))
      {
        printf("Error init Mot 2\n");
      }
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x3000_basicConfig);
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

      if(!motor.init(enn, dir, 
                MOT_3_TIMER_NUM, MOT_3_TIMER_CHN, 
                MOT_3_STP_PORT, MOT_3_STP_PIN, 
                MOTORS_USART_NUM, MOT_3_USART_ADDR,
                false))
      {
        printf("Error init Mot 3\n");
      }
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x4000_basicConfig);
    }
    else
    {
      while(true)
        ;
    }
    last_target_pos = 0;
    sensor_error_counter = 0;
    homing_started = 0;
    previous_control = 0;
  }


  void update()
  {
    if(!is_config_set(motor_slot_enabled))
      return;

    check_control();

    // try to update the angle sensor and its internal values
    // returns false if there was an error reading I2C bus
    if(pos_sens.update())
    {
      // copy newest values into OD
      int32_t pos = pos_sens.position();
      pctrl->actualPosition = pos;
      pctrl->actualSpeed = pos_sens.speed();
      if(pctrl->targetPosition == pos)
      {
        // reached current target, reset last_target to it.
        last_target_pos = pos;
      }
      // reset sensor reading error counter and error status
      sensor_error_counter = 0;
      clr_error_bit(Error::i2c_com);
      // finally, run the motor according to the newest sensor values and mode
      if(!is_enabled())
        return;
      Mode m = get_mode();
      if(m == Mode::mode_position)
      {
        bool target_reached = pctrl->targetPosition == last_target_pos;
        prof_position_mode(target_reached);
        // reflect the reached_target state in the OD status word sent to the master
        if(target_reached)
          set_status_bit(State::target_reached);
        else
          clr_status_bit(State::target_reached);
      }
      else if(m == Mode::mode_homing)
      {
        if(homing_started == 0)
        {
          homing_started = 1;
          clr_status_bit(State::target_reached);
          last_target_pos = pos;
          motor.set_speed(calc_homing_speed());
        }
        else
        {
          if(homing_complete() && homing_started == 1)
          {
            motor.set_speed(0);
            set_status_bit(State::target_reached);
            pos_sens.reset_position(pctrl->homingOffset);
            homing_started = 0;
          }
        }
      }
    }
    else if(sensor_error_counter < 100)
    {
      ++sensor_error_counter;
    }
    else
    {
      set_error_bit(Error::i2c_com);
      motor.set_speed(0);
    }
  }

  void check_control()
  {
    if(get_control() != previous_control)
    {
      // enable / disable motor by state
      // maybe should check for quickstop and so on to actually break or hold position etc.
      if(!is_enabled())
      {
        motor.enable(false);
        clr_status_bit(State::motor_enabled);
      }
      else
      {
        // check to reload config or not (rising flank on enable)
        if((previous_control & Control::enabled) == 0)
        {
          motor.set_motor_reverse(is_config_set(Config::motor_dir));
          pos_sens.set_reverse(is_config_set(Config::sensor_dir));
        }
        motor.enable(true);
        set_status_bit(State::motor_enabled);
      }
      set_mode_display(get_mode_ctrl());
      previous_control = get_control();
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
    int32_t diff = pctrl->actualPosition - pctrl->targetPosition;
    int32_t absdiff = abs(diff);
    int32_t max_speed = pctrl->profileVelocity;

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

  bool homing_complete()
  {
    // TODO finish homing
    return false;
  }

  int32_t calc_homing_speed()
  {
    int32_t speed = 0;
    if(is_config_set(Config::homing_cw))
    {
      // torque limit clock wise
      speed = pctrl->profileVelocity / 16;
    }
    if(is_config_set(Config::homing_ccw))
    {
      // torque limit counter clock wise
      speed = -(pctrl->profileVelocity / 16);
    }
    return (speed * speed_multi_128) / 128;
  }

  bool is_ok()
  {
    if(is_config_set(motor_slot_enabled))
      return get_error() == 0;
    return true;
  }
};

extern MotorControl motors[3];