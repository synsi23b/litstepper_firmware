#include <synhal.h>


#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"

#include "CO_402.h"

#include "../stmbase/CANopenNode/301/CO_ODinterface.h"
#include "OD.h"


static void print_hex(uint32_t val)
{
  uint8_t *pval = (uint8_t*)&val;
  printf("%x %x %x %x\n", pval[0], pval[1], pval[2], pval[3]);
}


AS5600 anglesens_1;
AS5600 anglesens_2;
AS5600 anglesens_3;


syn::Gpio led_test;



class HPTask : public syn::Thread
{
public:
  HPTask() : syn::Thread("HP_Task", 100, 256, stack)
  {
  }

  void run()
  {
    //uint8_t data[5];
    //uint8_t d2[5];
    //for(uint16_t x = 0; x < 5; ++x)
    //{
    //  data[x] = x;
    //}

    //Tmc22xx tmc;

    //{
    //  syn::Gpio enn, dir, step;
    //  dir.init('b', 12);
    //  enn.init('b', 13);
    //  step.init('a', 8);
    //  tmc.init(enn, dir, step, 1, 1, 2, 0);
    //}

    //tmc.set_speed(40000);
    //tmc.enable(true);

    //  uint32_t val;
    //  bool suc;
      
    //  suc = tmc.r_gconf(val);
    //  printf("gcf: ");
    //  print_hex(val);
    //  sleep(25);

    //  suc = tmc.r_otp_bits(val);
    //  printf("opt: ");
    //  print_hex(val);
    //  sleep(25);

    //  suc = tmc.r_status(val);
    //  printf("sta: ");
    //  print_hex(val);
    //  if(val != 0)
    //    tmc.clear_status(val);
    //  sleep(25);

    //  suc = tmc.r_ifcnt(val);
    //  printf("ifc: ");
    //  print_hex(val);
    //  sleep(250);

    

    while (1)
    {
      //suc = tmc.r_sg_result(val);
      //printf("sg: %d\n", val);

      sleep(25 + OD_RAM.x6064_positionActualValue);
      led_test.toggle();

    }
  }

  uint32_t stack[256];
  syn::Usart usart;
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

    syn::CANopenNode::init(23, 250);

    //_motor_state.setStatusword(State402::Not_Ready_To_Switch_On);

    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      syn::Thread::usleep(50);

      _motor_state.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);

      if(OD_RAM.x6064_positionActualValue < OD_RAM.x607A_targetPosition)
      {
        OD_RAM.x6064_positionActualValue += 1;
      }
      else if(OD_RAM.x6064_positionActualValue > OD_RAM.x607A_targetPosition)
      {
        OD_RAM.x6064_positionActualValue -= 1;
      }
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

  led_test.init('a', 8);
  led_test.mode(syn::Gpio::out_push_pull);

  // start all Tasks, will run after System::spin()
  hptask.start();
  canprocess.start();

  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
