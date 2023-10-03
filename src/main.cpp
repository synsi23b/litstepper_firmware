#include <synhal.h>


#include "OD.h"
#include "motorcontrol.h"


MotorData motors[3];

syn::Gpio led_test;

class ServoLoop : public syn::Thread
{
public:
  ServoLoop() : syn::Thread("Servoloop", SYN_OS_PRIO_NORMAL, 256, _stack)
  {
  }

  void run()
  {
    sleep(200); // initialize other tasks first

    // init motors
    motors[0].init(0);
    motors[1].init(1);
    motors[2].init(2);

    led_test.set();
    syn::Rate<250> rate;
    rate.init();
    // TODO enable motor according to state402, not just like that
    motors[0].motor.enable();
    motors[1].motor.enable();
    motors[2].motor.enable();
    while (1)
    {
      motors[0].update();
      motors[1].update();
      motors[2].update();

      rate.sleep();
    }
  }
private:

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

    motors[0].motor_state.init(&OD_RAM.x6041_statusWord, &OD_RAM.x6061_modesOfOperationDisplay);
    motors[1].motor_state.init(&OD_RAM.x6841_statusWord, &OD_RAM.x6861_modesOfOperationDisplay);
    motors[2].motor_state.init(&OD_RAM.x7041_statusWord, &OD_RAM.x7061_modesOfOperationDisplay);

    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      motors[0].motor_state.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
      motors[1].motor_state.update(OD_RAM.x6840_controlWord, OD_RAM.x6860_modesOfOperation);
      motors[2].motor_state.update(OD_RAM.x7040_controlWord, OD_RAM.x7060_modesOfOperation);
      syn::Thread::sleep(1);
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;

  uint32_t _stack[200];
};

ServoLoop servoloop;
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
