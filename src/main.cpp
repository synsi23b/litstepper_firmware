#include <synhal.h>

// uncomment when using usb-synrpc
//#include "synrpc_usbcon.h"
//syn::UsbRpc::Handler packethandler;

#include <stdio.h>
#include "../stmbase/drivers/as5600/as5600.h"

syn::Mutex mut;
static void _Write(char const *s, int i)
{
  mut.lock();
  printf(s, i);
  mut.unlock();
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

    syn::HalfDupUsart::init(2, syn::Usart::b230400);
    while (1)
    {

      syn::HalfDupUsart::write(2, data, 5);
      uint16_t rb = syn::HalfDupUsart::read(2, d2, 5);
      printf("%d %d %d %d %d\n", d2[0], d2[1], d2[2], d2[3], d2[4]);

      for(uint16_t x = 0; x < 5; ++x)
      {
        data[x] = data[x] + 1;
      }

      sleep(25);
    }
  }

  uint32_t stack[256];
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
