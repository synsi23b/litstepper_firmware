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
  ServoLoop() : syn::Thread("Servoloop", SYN_OS_PRIO_HIGH, 256, _stack)
  {
  }

  void run()
  {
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

    //syn::Timer tim;
    //tim.init(1);
    //tim.stopForDebug();

    //int32_t pos = OD_RAM.x607A_targetPosition;
    int32_t target_pos = 0;
    const int32_t tick_per_rev = 4096;
    const int32_t max_speed = tick_per_rev * 4;
    const int32_t hz_per_rev = 256 * 200;
    int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;

    int32_t prepos = 0;
    int32_t speed = 0;
    int32_t nspeed = 0;
    
    led_test.set();
    syn::Rate<250> rate;
    rate.init();
    mot_1.enable();
    while (1)
    {
      led_test.set(nspeed == 0);
      if(pos_1.update())
      {
        speed = calc_new_speed(pos_1.speed(), pos_1.position(), target_pos, max_speed);
        // speed is in position clicks, convert to motor-hz
        // take into account that the multiplicator is 128 higher than it should to avoid rounding problems
        nspeed = (speed * speed_multi_128) / 128;
        //printf("spe %d set %d\n", speed, nspeed);
        mot_1.set_speed(nspeed);
      }
      //if(pos != OD_RAM.x607A_targetPosition)
      // if(pos != target_hz)
      // {
      //   pos = target_hz;
      //   printf("new pos %d\n", pos);
      //   ramper_1.linear(target_hz, 10);
      // }
      // if(!ramper_1.target_reached())
      // {
      //   uint32_t hz = ramper_1.current_hz();
      //   if(cur_hz != hz)
      //   {
      //     cur_hz = hz;
      //     printf("%d\n", hz);
      //   }
        
      // }
      rate.sleep();
    }
  }
private:
  static int32_t calc_new_speed(int32_t cur_speed, int32_t cur_pos, int32_t target, int32_t max_speed)
  {
    int32_t speed = 0;
    //printf("csp %d pos %d tar %d ", cur_speed, cur_pos, target);
    
    int32_t diff = cur_pos - target;

    printf("%d %d\n", diff, cur_speed);

    cur_speed = abs(cur_speed);
    int32_t absdiff = abs(diff);
    

    if(absdiff > 250)
    {
      speed = -diff * 2;
    }
    else if(absdiff > 100)
    {
      speed = -diff;
    }
    else if(absdiff > 4)
    {
      speed = -diff / 2;
    }
    else
    {
      return 0;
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


// class MotorReader : public syn::Thread
// {
// public:
//   MotorReader() : syn::Thread("MotorReader", SYN_OS_PRIO_NORMAL, 256, _stack)
//   {
//   }

//   void run()
//   {
//     //pos_1.init(1, true, 30);
//     //pos_2.init(1, true, 30);
//     //pos_3.init(2, false, 30);

//     constaccel_calc();

//     {
//       syn::Gpio enn(MOT_1_ENN_PORT, MOT_1_ENN_PIN);
//       syn::Gpio dir(MOT_1_DIR_PORT, MOT_1_DIR_PIN);

//       mot_1.init(enn, dir, 
//                 MOT_1_TIMER_NUM, MOT_1_TIMER_CHN, 
//                 MOT_1_STP_PORT, MOT_1_STP_PIN, 
//                 MOTORS_USART_NUM, MOT_1_USART_ADDR,
//                 false);
//     }

//     //syn::Timer tim;
//     //tim.init(1);
//     //tim.stopForDebug();

//     int32_t target_pos = 5000;
//     const int32_t tick_per_rev = 4096;
//     const int32_t max_speed = tick_per_rev * 2;
//     const int32_t hz_per_rev = 256 * 200;
//     int32_t speed_multi_128 = (hz_per_rev * 128) / tick_per_rev;

//     int32_t speed = 5000;
    
//     led_test.set();
//     syn::Rate<1> rate;
//     rate.init();
//     mot_1.enable();
//     uint32_t data;
//     if(mot_1.r_gconf(data))
//       printf("%x\n", data);
//     else
//       printf("read config failed\n");
//     int bla = 0;
//     read_reg(0x6c);
//     read_reg(0x6f);
//     read_reg(0x70);
//     read_reg(0x71);
//     read_reg(0x72);
//     while (1)
//     {
//       ++bla;
//       mot_1.set_speed(speed);

//       sleep(50);
//       //rate.sleep();
//     }
//   }

//   void read_reg(uint8_t addr)
//   {
//     uint32_t data;
//     if(mot_1.read_reg(data, addr))
//       printf("Reg%x: %x\n", addr, data);
//     else
//       printf("read %x failed\n", addr);
//   }
// private:
//   static int32_t calc_new_speed(int32_t cur_speed, int32_t cur_pos, int32_t target, int32_t max_speed)
//   {
//     int32_t speed;
//     if (cur_pos == target)
//     {
//       return 0;
//     }
//     if (cur_pos < target)
//     {
//       // currently the motor moves in the opposite direction first lets stop
//       if(cur_speed < 0)
//         return 0;
//       speed = (target - cur_pos) * 2;
//     }
//     else
//     {
//       if(cur_speed > 0)
//         return 0;
//       speed = (cur_pos - target) * 2;
//     }
//     // cap max speed
//     if (speed > 0 && speed > max_speed)
//     {
//       speed = max_speed;
//     }
//     else if (speed < 0 && speed < (-max_speed))
//     {
//       speed = -max_speed;
//     }
//     return speed;
//   }

//   uint32_t hz2arr(uint32_t val)
//   {
//     // _tclk / hertz - 1;
//     return 72000000 / val - 1;
//   }

//   float arr2cyc(uint32_t arr)
//   {
//     return 1.0f / float(72000000 / arr);
//   }

//   void constaccel_calc()
//   {
//     uint32_t current = 5000;
//     uint32_t target = 75000;

//     current = hz2arr(current);
//     target = hz2arr(target);

//     float cyc_time_target = 20.0f; // us
//     const float tick_time_us = 1.0f / 72.0f;

//     while (current > target)
//     {
//       auto c = arr2cyc(current);
//       auto tt = current * tick_time_us;
//       //printf("%f %f\n", c, tt);
//       auto multi = cyc_time_target / tt;
//       if(multi < 1.0f)
//       {
//         current -= multi * 10.0f;
//         if(current == 1432)
//           current++;
//         printf("%d\n", current);
//       }
//       else
//       {
//         current -= 1;
//         for(int i(roundf(multi)); i > 0; --i )
//           printf("%d\n", current);
//       }
//     }
//   }

//   uint32_t _stack[256];
// };



class SensorReader : public syn::Thread
{
public:
  SensorReader() : syn::Thread("Sensors", SYN_OS_PRIO_NORMAL, 200, _stack)
  {
  }

  void run()
  {
    pos_1.init(1, true, 30);

    

    uint16_t stopper = 0;
    syn::Rate<300> rate;
    rate.init();
    int32_t prev = -1;
    int32_t pspe = -1;
    uint32_t pstm = 0;
    while(1)
    {
      pos_1.update();

      int32_t dp = pos_1.position() - prev;
      if(dp < 0)
      {
        ++stopper;
      }
      prev = pos_1.position();

      int32_t dsp = pos_1.speed() - pspe;
      pspe = pos_1.speed();

      uint32_t dst = pos_1.timestamp() - pstm;
      pstm = pos_1.timestamp();
      //if(prev != pos_1.position())
      //{
    

        printf("pos %d speed %d\n", prev, pspe);
        printf("dpos %d dspeed %d dstamp %d \n", dp, dsp, dst);

        //printf("%d\n", pos_1.speed());
      //}
      //printf("%x\n", pos_1.read_conf());
      rate.sleep();
    }
  }

private:
  uint32_t _stack[200];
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
    //led_gr.init('a', 3);
    //led_gr.mode(syn::Gpio::out_push_pull);
    led_rd.init('c', 13);
    led_rd.mode(syn::Gpio::out_push_pull);

    syn::CANopenNode::init(23, 500);

    motor_state_1.init(&OD_RAM.x6041_statusWord, &OD_RAM.x6061_modesOfOperationDisplay);


    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      motor_state_1.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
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
  //canprocess.start();

  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
