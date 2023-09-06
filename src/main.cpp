#include <synhal.h>

// uncomment when using usb-synrpc
//#include "synrpc_usbcon.h"
//syn::UsbRpc::Handler packethandler;

#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"
#include "../stmbase/drivers/tmc22xx/tmc22xx.h"

//#include "CO_app_STM32.h"

syn::Mutex mut;
static void _Write(char const *s, int i)
{
  mut.lock();
  printf(s, i);
  mut.unlock();
}

static void print_hex(uint32_t val)
{
  uint8_t *pval = (uint8_t*)&val;
  printf("%x %x %x %x\n", pval[0], pval[1], pval[2], pval[3]);
}


AS5600 anglesens_1;
AS5600 anglesens_2;
AS5600 anglesens_3;




class HPTask : public syn::Thread
{
public:
  HPTask() : syn::Thread("HP_Task", 100, 256, stack)
  {
  }

  void run()
  {
    uint8_t data[5];
    uint8_t d2[5];
    for(uint16_t x = 0; x < 5; ++x)
    {
      data[x] = x;
    }

    Tmc22xx tmc;

    {
      syn::Gpio enn, dir, step;
      dir.init('b', 12);
      enn.init('b', 13);
      step.init('a', 8);
      tmc.init(enn, dir, step, 1, 1, 2, 0);
    }

    tmc.set_speed(40000);
    tmc.enable(true);

      uint32_t val;
      bool suc;
      
      suc = tmc.r_gconf(val);
      printf("gcf: ");
      print_hex(val);
      sleep(25);

      suc = tmc.r_otp_bits(val);
      printf("opt: ");
      print_hex(val);
      sleep(25);

      suc = tmc.r_status(val);
      printf("sta: ");
      print_hex(val);
      if(val != 0)
        tmc.clear_status(val);
      sleep(25);

      suc = tmc.r_ifcnt(val);
      printf("ifc: ");
      print_hex(val);
      sleep(250);

    while (1)
    {
      suc = tmc.r_sg_result(val);
      printf("sg: %d\n", val);
      sleep(25);
    }
  }

  uint32_t stack[256];
  syn::Usart usart;
};


class CANopenApp : public syn::Thread
{
public:
  CANopenApp() : syn::Thread("CAN_app", SYN_OS_PRIO_NORMAL, 200, _stack)
  {
  }

  void run()
  {
    led_gr.init('a', 3);
    led_gr.mode(syn::Gpio::out_push_pull);
    led_rd.init('c', 13);
    led_rd.mode(syn::Gpio::out_push_pull);

    syn::CANopenNode::init(23, 500);

    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      sleep(1);
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;
  uint32_t _stack[200];
};


HPTask hptask;
//LPTask lptask;
CANopenApp cantask;


int main(void)
{
  syn::System::init();
  // also start the usb-synrpc handler
  //packethandler.start();

  uint32_t fsize = *((uint32_t*)FLASHSIZE_BASE);

  //hptask.start();
  cantask.start();

  mut.init();
  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
