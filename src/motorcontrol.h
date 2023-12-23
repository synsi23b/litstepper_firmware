#pragma once
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"
#include "../stmbase/drivers/as5600/as5600.h"
#include "OD.h"
//#include "CO_402.h"

#include <cmath>
#include <stdio.h>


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

#define CO_EM_MANUFACTURER_VOLTAGE    0x40
#define CO_EM_MANUFACTURER_MOTOR      0x41
#define CO_EM_MANUFACTURER_SENSOR     0x42
#define CO_EM_MANUFACTURER_MOTOR_INIT 0x43

// copied OD struct structure / alignment from OD.h
// this needs to be fixed if the order of these values change (i.e. new ones added in between)
typedef struct OD_Motor_Control_Values_t
{
  uint32_t basicConfig;
  uint32_t homingSpeed;
  int32_t homingOffset;
  uint32_t profileAcceleration;
  uint32_t profileVelocity;
  int32_t target;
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
    mode_none = 0x00,
    mode_homing = 0x02,
    mode_position = 0x04,
    mode_velocity = 0x06
  };
  enum Error {
    i2c_com = 0x20,
    tmc_drv = 0x40,
    self_setup_incomplete = 0x80
  };
  enum Config {
    motor_slot_enabled = 0x01, // required to enable the update of the motor at all, or skip it in the loop
    motor_dir = 0x02,          // reverse the motor direction
    //sensor_dir = 0x04,         // reverse the sensor direction
    homing_cw = 0x10,          // home the motor in clockwise direction
    homing_ccw = 0x20          // home the motor in counter-clockwise direction
  };

  Control get_control() { return static_cast<Control>(pctrl->controlByte); }
  bool is_control_bit(Control c) { return get_control() & static_cast<uint8_t>(c); }
  bool is_enabled() { return pctrl->controlByte & State::motor_enabled; }

  uint8_t get_state() { return pctrl->statusByte & 0x1F; }
  uint8_t get_error() { return pctrl->statusByte & 0x60; }
  Mode get_mode() { return static_cast<Mode>(pctrl->statusByte & 0x0E); }
  Mode get_mode_ctrl() { return static_cast<Mode>(pctrl->controlByte & 0x0E); }
  void set_status_bit(State s) { pctrl->statusByte |= static_cast<uint8_t>(s); }
  void clr_status_bit(State s) { pctrl->statusByte &= ~static_cast<uint8_t>(s); }
  void set_error_bit(Error e) { pctrl->statusByte |= static_cast<uint8_t>(e); }
  void clr_error_bit(Error e) { pctrl->statusByte &= ~static_cast<uint8_t>(e); }
  bool is_error_bit(Error e) { return pctrl->statusByte & static_cast<uint8_t>(e); }

  bool is_config_set(Config c) { return pctrl->basicConfig & uint32_t(c); }

  static const int32_t tick_per_rev = 4096;
  //static const int32_t max_speed = tick_per_rev * 2; // read from Control_Values
  static const int32_t hz_per_rev = 512 * 200;
  static const int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;

  void set_motor_speed(int32_t tick_per_s)
  {
    // speed is in position clicks, convert to motor-hz
    // take into account that the multiplicator is 128 higher than it should to avoid rounding problems
    int32_t speed_hz = (tick_per_s * speed_multi_128) / 128;
    motor.set_speed(speed_hz);
  }

  // the motor CiA402 state machine
  //State402 motor_state;
  // the position sensor
  AS5600Multiturn pos_sens;
  // pointers to OD values
  OD_Motor_Control_Values_t* pctrl;
  // helper to remember the last target
  int32_t last_target;
  // helper to remember timestamp of sensor in homing mode
  uint32_t last_pos_timestamp;
  // helper to remember the last position in homing mode
  int32_t last_pos_prev_stamp;
  // the actual stepper executing the move
  Tmc22xx motor;
  uint8_t sensor_error_counter;
  uint8_t homing_step;
  uint8_t previous_control;
  uint8_t mot_idx;
  bool self_setup_done;

  static void disable_motors()
  {
    syn::Gpio enn;
    for(uint16_t i = 0; i < 3; ++i)
    {
      if(i == 0)
      {
        enn = syn::Gpio(MOT_1_ENN_PORT, MOT_1_ENN_PIN);
      }
      else if(i == 1)
      {
        enn = syn::Gpio(MOT_2_ENN_PORT, MOT_2_ENN_PIN);
      }
      else if(i == 2)
      {
        enn = syn::Gpio(MOT_3_ENN_PORT, MOT_3_ENN_PIN);
      }
      enn.mode(syn::Gpio::Mode::out_push_pull);
      enn.set();
    }
  }

  bool init(uint16_t idx)
  {
    bool tmc_init_error = false;
    mot_idx = idx + 1;
    if(idx == 0)
    {
      // i2c 1, remapped = false, read status every 30 updates
      pos_sens.init(1, false, 30);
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
        tmc_init_error = true;
      }
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x2000_basicConfig);
    }
    else if(idx == 1)
    {
      // remap alternate functions to different pins
      syn::Gpio::remap(syn::Gpio::tim2_ch1_pa15_ch2_pb3);
      // i2c 1, remapped = true, read status every 30 updates
      pos_sens.init(1, true, 30);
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
        tmc_init_error = true;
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
        tmc_init_error = true;
      }
      // setup OD in / out data pointers
      pctrl = reinterpret_cast<OD_Motor_Control_Values_t*>(&OD_RAM.x4000_basicConfig);
    }
    else
    {
      while(true)
        ;
    }
    last_target = 0;
    sensor_error_counter = 0;
    homing_step = 0;
    previous_control = 0;
    set_error_bit(Error::self_setup_incomplete);
    return !tmc_init_error;
  }


  void update()
  {
    if(!is_config_set(motor_slot_enabled))
      return;

    bool pos_update_ok = pos_sens.update();

    check_control();

    // try to update the angle sensor and its internal values
    // returns false if there was an error reading I2C bus
    if(pos_update_ok)
    {
      // copy newest values into OD
      int32_t pos = pos_sens.position();
      pctrl->actualPosition = pos;
      pctrl->actualSpeed = pos_sens.speed();
      // reset sensor reading error counter and error status
      sensor_error_counter = 0;
      clr_error_bit(Error::i2c_com);
      // finally, run the motor according to the newest sensor values and mode
      if(!is_enabled())
        return;
      Mode m = get_mode();
      if(m == Mode::mode_position)
      {
        prof_position_mode();
      }
      else if(m == Mode::mode_velocity)
      {
        prof_velocity_mode();
      }
      else if(m == Mode::mode_homing)
      {
        homing_mode();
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
    // update motor internal state
    motor.tick();
  }

  void set_mode(Mode m)
  {
    if(m != get_mode())
    {
      printf("Motor %d enter Mode: %d\n", mot_idx, uint8_t(m));
      // new mode -> clear target reached
      clr_status_bit(State::target_reached);
      // reset some vars
      last_target = 0;
      homing_step = 0;
      // set new mode
      pctrl->statusByte = (pctrl->statusByte & 0xF1) | uint8_t(m);
      // stop motor
      motor.set_speed(0);
    }
  }

  void check_control()
  {
    Control control = get_control();
    if(control != previous_control)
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
          // the direction of the motor has to be set to be the same as the orientation of the position sensor
          // if the motor direction is than "wrong", but a netgative sign on the scaling factor in the ros config
          bool unlock_enable = motor.set_motor_reverse(is_config_set(Config::motor_dir));
          // only unlock with a working position sensor
          unlock_enable = unlock_enable && pos_sens.magnet_present();
          // should never need this, as we can reverse the acting direction with the scaling in the ROS adapter
          //pos_sens.set_reverse(is_config_set(Config::sensor_dir));
          // only enable motor when transitioning from disable to enable and loading cfg was successfull
          motor.enable(unlock_enable);
          if(unlock_enable)
            set_status_bit(State::motor_enabled);
          else
            clr_status_bit(State::motor_enabled);
        }
      }
      set_mode(get_mode_ctrl());
      previous_control = control;
    }
  }

  void prof_position_mode()
  {
    if(pctrl->target == pctrl->actualPosition)
    {
      // reached current target, reset last_target to it.
      last_target = pctrl->actualPosition;
    }
    bool target_reached = pctrl->target == last_target;
    // reflect the reached_target state in the OD status word sent to the master
    if(target_reached)
      set_status_bit(State::target_reached);
    else
      clr_status_bit(State::target_reached);
    // control motor according to target
    int32_t speed = calc_speed_prof_pos(target_reached);
    set_motor_speed(speed);
  }

  void prof_velocity_mode()
  {
    if(pctrl->target == last_target)
    {
      if(motor.target_reached())
        set_status_bit(State::target_reached);
      else
        clr_status_bit(State::target_reached);
    }
    else
    {
      last_target = pctrl->target;
      clr_status_bit(State::target_reached);
      int32_t speed = calc_speed_prof_vel(false);
      set_motor_speed(speed);
    }
  }

  void homing_mode()
  {
    if(homing_step == 0)
    {
      homing_step = 1;
      clr_status_bit(State::target_reached);
      selfsetup();
      set_motor_speed(calc_speed_homing());
      last_pos_timestamp = pos_sens.timestamp();
    }
    else if(homing_step == 1)
    {
      // check if last timestamp (in micro seconds) is greater than 150 milliseconds
      // this is done to give the motor at least 150 + 50 miliseconds time to speed up before
      // testing if the speed is to low 
      uint32_t ts = pos_sens.timestamp();
      uint32_t diff = ts - last_pos_timestamp;
      if(diff > 150000 && motor.target_reached())
      {
        last_pos_timestamp = ts;
        last_pos_prev_stamp = pos_sens.position();
        homing_step = 2;
      }
    }
    else if(homing_step == 2)
    {
      // check if last timestamp (in micro seconds is greater than 50 milliseconds
      uint32_t ts = pos_sens.timestamp();
      uint32_t diff = ts - last_pos_timestamp;
      if(diff > 50000)
      {
        diff = diff / 1500;
        last_pos_timestamp = ts;
        int32_t threshold = (calc_speed_homing() * diff) / 1024;
        int32_t actual_pos = pos_sens.position();
        //printf("%d\n",actual_speed);
        bool homing_complete = false;
        if(threshold > 0)
        {
          // homing in positive direction -> if we didnt move at least threshold, than homing is finished
          if(last_pos_prev_stamp + threshold > actual_pos)
            homing_complete = true;
        }
        else
        {
          if(last_pos_prev_stamp + threshold < actual_pos)
            homing_complete = true;
        }
        last_pos_prev_stamp = actual_pos;
        if(homing_complete)
        {
          motor.set_speed(0);
          pos_sens.reset_position(pctrl->homingOffset);
          set_status_bit(State::target_reached);
          homing_step = 3;
        }
      }
    }
  }

  int32_t calc_speed_prof_pos(bool target_reached)
  {
    int32_t speed = 0;
    int32_t diff = pctrl->actualPosition - pctrl->target;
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

  int32_t calc_speed_prof_vel(bool target_reached)
  {
    (void) target_reached;
    int32_t speed = pctrl->target;
    int32_t max_speed = pctrl->profileVelocity;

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

  int32_t calc_speed_homing()
  {
    int32_t speed = pctrl->homingSpeed;
    // if(is_config_set(Config::homing_cw))
    // {
    //   // torque limit clock wise
    //   speed = pctrl->profileVelocity / 16;
    // }
    if(is_config_set(Config::homing_ccw))
    {
      // torque limit counter clock wise
      speed = -speed;
    }
    return speed;
  }

  bool is_ok()
  {
    if(is_config_set(motor_slot_enabled))
      return get_error() == 0;
    return true;
  }

  int32_t wait_motor_moved(int32_t ammount)
  {
    int32_t start = pos_sens.position();
    int32_t diff = 0;
    while(abs(diff) < ammount)
    {
      syn::Thread::sleep(10);
      motor.tick();
      if(pos_sens.update())
        diff = pos_sens.position() - start;
    }
    return diff;
  }

  void wait_motor_speed_reached()
  {
    while(!motor.target_reached())
    {
      motor.tick();
      syn::Thread::sleep(10);
    }
  }

  void selfsetup(bool recurse = false)
  {
    if(!is_error_bit(Error::self_setup_incomplete))
      return;
    // match motor direction to position sensor direction
    int32_t speed = abs(calc_speed_homing() / 4);
    set_motor_speed(speed);
    int32_t delta_1 = wait_motor_moved(4096 / 100);
    printf("Moved first delta\n");
    motor.set_speed(0);
    wait_motor_speed_reached();
    printf("Stopped\n");
    set_motor_speed(-speed);
    int32_t delta_2 = wait_motor_moved(4096 / 50);
    printf("Moved second delta\n");
    motor.set_speed(0);
    wait_motor_speed_reached();
    // moved ok?
    if(abs(delta_1) >= (4096 / 100) && abs(delta_2) >= (4096 / 50))
    {
      if(delta_2 > 0)
      {
        pos_sens.set_reverse(!pos_sens.get_reversed());
      }
      clr_error_bit(Error::self_setup_incomplete);
      return;
    }
    if(!recurse)
      selfsetup(true);
    else
      printf("Self setup of pos sens dir failed");
  }
};

extern MotorControl motors[3];