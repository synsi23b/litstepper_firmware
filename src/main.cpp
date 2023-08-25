#include <synhal.h>

// uncomment when using usb-synrpc
//#include "synrpc_usbcon.h"
//syn::UsbRpc::Handler packethandler;

#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"
#include "../stmbase/drivers/tmc22xx.h"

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


class LPTask : public syn::Thread
{
public:
  LPTask() : syn::Thread("LP_Task", 50, 256, 0)
  {
  }

  void run()
  {
    //anglesens_1.init(1, 10, false);
    //anglesens_2.init(1, 10, true);
    //anglesens_3.init(2, 10, false);

    while (1)
    {
    //  uint16_t a, b, c;
    //  anglesens_1.update();
    //  anglesens_2.update();
    //  anglesens_3.update();
    //  a = anglesens_1.angle();
    //  b = anglesens_2.angle();
    //  c = anglesens_3.angle();
    //  printf("%d %d %d\n", a, b, c);
      sleep(100);
    }
  }
};


HPTask hptask;
LPTask lptask;

int main(void)
{
  syn::System::init();
  // also start the usb-synrpc handler
  //packethandler.start();

  hptask.start();
  lptask.start();

  mut.init();
  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
