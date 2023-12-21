#include <synhal.h>


#include "OD.h"
#include "motorcontrol.h"

#include <stdio.h>


MotorControl motors[3];
syn::Gpio led_app;
uint16_t cyc_blink_app_on = 100;
uint16_t cyc_blink_app_total = 201;
uint16_t cyc_blink_app_counter = 0;

void set_blink_cyc(uint16_t on_cyc, uint16_t off_cyc)
{
  cyc_blink_app_on = on_cyc;
  cyc_blink_app_total = on_cyc + off_cyc + 1;
  cyc_blink_app_counter = 0;
}

void update_cyc_app_led()
{
  ++cyc_blink_app_counter;
  if(cyc_blink_app_counter == cyc_blink_app_total)
  {
    cyc_blink_app_counter = 0;
    led_app.set();
  }
  else if(cyc_blink_app_counter == cyc_blink_app_on)
    led_app.clear();
}

void setup_adc()
{
  syn::Adc::init_auto_dma_8bit(OD_RAM.x5000_analogVoltages, OD_CNT_ARR_5000);
  syn::Adc::enable(8, 0); // B0 VTOUCH_1
  syn::Adc::enable(6, 1); // A6 VTOUCH_2
  syn::Adc::enable(7, 2); // A7 VTOUCH_3
  syn::Adc::enable(5, 3); // A5 V5V
  syn::Adc::enable(4, 4); // A4 VMS
  syn::Adc::start();
}

#define BITS_VMS_5V5 SYN_MILLIVOLT_TO_BITS_8_DIVIDER(5500, 18.0, 2.2)
#define COND_VMS_UNDER_5V5 OD_RAM.x5000_analogVoltages[4] < BITS_VMS_5V5

class ServoLoop : public syn::Thread
{
public:
  ServoLoop() : syn::Thread("Servoloop", SYN_OS_PRIO_NORMAL, 256, _stack)
  {
  }

  void run()
  {
    sleep(200); // initialize other tasks first

    setup_adc();

    
    sleep(10);
    
    if(COND_VMS_UNDER_5V5)
    {
      syn::CANopenNode::set_error(COND_VMS_UNDER_5V5, CO_EM_MANUFACTURER_VOLTAGE, CO_EMC401_IN_VOLT_LOW, 0);
    }
    while(COND_VMS_UNDER_5V5)
    {
      printf("Motor voltage below 5V5\n");
      sleep(1000);
    }
    syn::CANopenNode::set_error(COND_VMS_UNDER_5V5, CO_EM_MANUFACTURER_VOLTAGE, CO_EMC401_IN_VOLT_LOW, 0);
    syn::Thread::sleep(10);
    
    // init motors
    bool motor_trouble = false;
    if(!motors[0].init(0))
    {
      syn::CANopenNode::set_error(true, CO_EM_MANUFACTURER_MOTOR_INIT, CO_EMC_GENERIC, 1);
      motor_trouble = true;
    }
    syn::Thread::sleep(1);
    if(!motors[1].init(1))
    {
      syn::CANopenNode::set_error(true, CO_EM_MANUFACTURER_MOTOR_INIT, CO_EMC_GENERIC, 2);
      motor_trouble = true;
    }
    syn::Thread::sleep(1);
    if(!motors[2].init(2))
    {
      syn::CANopenNode::set_error(true, CO_EM_MANUFACTURER_MOTOR_INIT, CO_EMC_GENERIC, 3);
      motor_trouble = true;
    }

    if(motor_trouble)
      set_blink_cyc(1000, 2000);
    else
      set_blink_cyc(100, 1900);

    syn::Rate<250> rate;
    rate.init();
    while (1)
    {
      syn::CANopenNode::set_error(COND_VMS_UNDER_5V5, CO_EM_MANUFACTURER_VOLTAGE, CO_EMC401_IN_VOLT_LOW, 0);
      if(COND_VMS_UNDER_5V5)
      {
        for(int i = 0; i < 3; ++i)
        {
          MotorControl* pm = motors + i;
          pm->motor.enable(false);
          pm->clr_status_bit(MotorControl::motor_enabled);
        }
      }
      else
      {
        uint32_t info = 0;
        for(int i = 0; i < 3; ++i)
        {
          MotorControl* pm = motors + i;
          pm->update();
          if(!pm->is_ok())
          {
            pm->motor.enable(false);
            pm->clr_status_bit(MotorControl::motor_enabled);
            info |= (0x01 << i);
          }
        } 
        syn::CANopenNode::set_error(info != 0, CO_EM_MANUFACTURER_MOTOR, CO_EMC_GENERIC, info);
      }
      
      rate.sleep();
    }
  }
private:

  uint32_t _stack[256];
};

ServoLoop servoloop;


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
    led_rd.init('c', 13);
    led_rd.mode(syn::Gpio::out_push_pull);
    led_gr.init('c', 14);
    led_gr.mode(syn::Gpio::out_push_pull);
    led_app.init('c', 15);
    led_app.mode(syn::Gpio::out_push_pull);

    syn::VirtualEeprom storage(0);
    syn::CANopenNode::init_lss_store(&storage, 0x2323);
    {
      int32_t ret = syn::CANopenNode::init(0xFF, 500);
      if(ret == 0)
        servoloop.start();
      else
        printf("CAN init return %d\n", ret);
    }

    // set heartbeat timer to 100ms using CANopen node OD interface
    //OD_set_u16(OD_find(OD, 0x1017), 0, 100, false);
    //int counter = 0;
    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      update_cyc_app_led();
      syn::Thread::sleep(1);
      //if(++counter == 1000)
      //{
      //  counter = 0;
      //  uint32_t val;
      //  motors[0].motor.read_reg(val, 0x6f);
      //  printf("%x\n", val);
      //}
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;

  uint32_t _stack[200];
};


CANopenApp canprocess;

int main(void)
{
  // disable motors before anything else
  MotorControl::disable_motors();
  // remap some swd_jtag pins
  syn::Gpio::set_swj_config(syn::Gpio::swj_jtag_disable);
  // initialize System and RTOS
  syn::System::init();

  // start all Tasks, will run after System::spin()
  //servoloop.start();
  canprocess.start();

  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
