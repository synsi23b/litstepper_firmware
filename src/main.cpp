#include <synhal.h>


#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"

#include "CO_402.h"

#include "../stmbase/CANopenNode/301/CO_ODinterface.h"
#include "OD.h"

#include "motorcontrol.h"

static void print_hex(uint32_t val)
{
  uint8_t *pval = (uint8_t*)&val;
  printf("%x %x %x %x\n", pval[0], pval[1], pval[2], pval[3]);
}


AS5600 anglesens_1;
AS5600 anglesens_2;
AS5600 anglesens_3;


syn::TimerRamper ramper_1;
syn::TimerRamper ramper_2;
syn::TimerRamper ramper_3;


syn::Gpio led_test;



class HPTask : public syn::Thread
{
public:
  HPTask() : syn::Thread("HP_Task", 100, 256, stack)
  {
  }

  void run()
  {
    ramper_1.init(1, 256);
    ramper_1.enable_pwm('a', 8, 1);

    syn::Timer tim;
    tim.init(1);
    tim.stopForDebug();

    //int32_t pos = OD_RAM.x607A_targetPosition;
    int32_t target_hz = 5000;
    uint32_t cur_hz = 0;
    uint32_t tick = 0;
    uint32_t line = 0;
    int32_t pos = 0;
    led_test.set();
    while (1)
    {
      led_test.set(ramper_1.target_reached());
      //if(pos != OD_RAM.x607A_targetPosition)
      if(pos != target_hz)
      {
        pos = target_hz;
        printf("new pos %d\n", pos);
        ramper_1.linear(target_hz, 10);
      }
      if(!ramper_1.target_reached())
      {
        uint32_t hz = ramper_1.current_hz();
        if(cur_hz != hz)
        {
          cur_hz = hz;
          ++line;
          printf("%d\t%d\t%d\n", tick, line, hz);
        }
        
      }
      //sleep(1);
      ++tick;
    }
  }

  uint32_t stack[256];
};


// Lowest priority thread
// process potentially long running CAN tasks
// wake up higher priority threads if neccessairy
// can do application code after call to process
class CANopenApp : public syn::Thread
{
public:
  CANopenApp() : syn::Thread("CAN_app", SYN_OS_PRIO_LOW, 200, _stack), _motor_state(&OD_RAM.x6041_statusWord, &OD_RAM.x6061_modesOfOperationDisplay)
  {
  }

  void run()
  {
    led_gr.init('a', 3);
    led_gr.mode(syn::Gpio::out_push_pull);
    led_rd.init('c', 13);
    led_rd.mode(syn::Gpio::out_push_pull);

    syn::CANopenNode::init(23, 500);

    _motor_state.init();

    //_motor_state.setStatusword(State402::Not_Ready_To_Switch_On);

    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      syn::Thread::usleep(50);

      _motor_state.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;

  State402 _motor_state;

  uint32_t _stack[200];
};


HPTask hptask;
//LPTask lptask;
CANopenApp canprocess;


int main(void)
{
  // initialize System and RTOS
  syn::System::init();

  led_test.init('a', 9);
  led_test.mode(syn::Gpio::out_push_pull);

  // start all Tasks, will run after System::spin()
  hptask.start();
  //canprocess.start();

  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
