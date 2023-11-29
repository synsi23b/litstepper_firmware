# Top view

![top view](./img/lit-stepper_topview.png)

## LEDs

### CANopen

  CIA 303-3 standard specifies indicator LED diodes, which reflects state of
  the CANopen device. Green and red leds or bi-color led can be used.
 
  CANopen green led - run led:
  - flickering: LSS configuration state is active
  - blinking: device is in NMT pre-operational state
  - single flash: device is in NMT stopped state
  - triple flash: a software download is running in the device
  - on: device is in NMT operational state
 
  CANopen red led - error led:
  - off: no error
  - flickering: LSS node id is not configured, CANopen is not initialized
  - blinking: invalid configuration, general error
  - single flash: CAN warning limit reached
  - double flash: heartbeat consumer - error in remote monitored node
  - triple flash: sync message reception timeout
  - quadruple flash: PDO has not been received before the event timer elapsed
  - on: CAN bus off

### Blue App Status

The blue LED presents a simple status of the device and errors during startup
| on time | off time | status |
|--|--|--|
| 500ms | 500ms | booted, CAN processing active, Motor voltage to Low / missing -> motor control loop waiting |
| 100ms | 1900ms | bootup normal, CAN and Motor process active |
| 1000ms | 2000ms | motor voltage present, CAN message processing active, TMC2209 driver config writing error* |

* Even if there is an error writing the config once, it will be written every time the driver switches from disable to enable state. So this might not be a big problem. If it can not be written at the time of enabling the driver, the driver won't be enabled.

### TMC2209 Driver Error

The LEDs are connected to their respective Drivers DIAG output line. In case of an Error they will light up. The controller can sense this signal and read the specific error from the Driver and take action accordignly / notify the host / shut down operation >> *not implemented yet* <<

### TMC2209 Driver Active

The LEDs are connected to their respective Drivers enable input line. They give visual feedback if the motor is enabled or not.

### Digital Voltage 3V3

The LED is connected to the output of the LDO providing visual feedback that there is a digital source voltage on the data connector (5V) and the controllers are supplied.

## Motor current setting

There is a minimum current when the flat side of the potientiometer points outward like in the picture (red bar on potentiometer number 3) This is also the factory default. Turning even lower has no effect. On my testbench the lowest current setting was about 400mA. When increasing, the current quickly rises over 1A. Increasig further to around 1.4A triggered a shutdown of the driver. I didn't test the full capacity as the maximum that should flow on any motor connection pin is 1A.

![current setting](./img/lit-stepper_current_setting_2.png)

# Board Connection

![board connectors](./img/lit-stepper_connectors_pins.png)

## Motor port

### Motor 1 phases
- Pins 1 + 2
- Pins 3 + 4

### Motor 2 phases
- Pins 5 + 6
- Pins 7 + 8

### Motor 3 phases
- Pins 9 + 10
- Pins 11 + 12

### Positive motor voltage
- Pins 19, 17, 15, 13
- Vin 6 .. 25 volt
- connector rated for up to 4 ampere

### Negative motor voltage / GND
- Pins 20, 18, 16, 14 
- Motor side GND
- connector rated for up to 4 ampere

## Data port

### CAN connection / Digital supply voltage
| Pin | Connection |
|--|--|
| 1 | CAN High |
| 2 | Digital Ground |
| 3 | CAN Low |
| 4 | Digital V+ (5 Volt) |

- The 5 Volt and GND feed in here are forwarded to the I2C portion of the connector.
- The CAN connection has no termination resistor. The termination is required on the bus at both ends

### I2C Sensor connection
| Pin | Connection | Target
|--|--|--
| 5 | I2C SCL 1 | Position sensor 1 SCL
| 6 | Digital Ground | Position sensor GND
| 7 | I2C SCL 2 | Position sensor 2 SCL
| 8 | Digital 5 Volt | Position sensor VCC
| 9 | I2C SCL 3 | Position sensor 3 SCL
| 10 | I2C SDA shared | Position sensor SDA

The position sensor should be supplied by Pin 6 and 8. The SCL Pins are pulled up on the board by a 2k2 Resistor, so external sensors dont need this pullup. With the default 10k resistor on the white AS5600 breakout board, it should work fine, even without removing it.

The SDA line is shared between all 3 I2C ports, so only one sensor can be active at any time. Actually, seeing SDA go low while SCL stays high is a error condition, but it seems AS5600 sensors dont care about this. The SDA line is not pulled up on the board, but with the 10k resistor on 3 AS5600 breakout boards, we get a equivalent pullup resistor of 3k3, which is just about right.

### SWD Flashing / Debugging connection
| Pin | Connection | Info
|--|--|--
| 11 | SWDIO | SW data in / out
| 12 | Digital Ground
| 13 | SWCLK | SW clock
| 14 | Digital 3V3 | Do not feed voltage in, use the 5V for supply
| 15 | SWO | debugging data ouput, optional
| 16 | NRST | reset the chip on megative edge, optional

connect to segger j-link to flash new firmware or debug. Not required during regular use.

### Analog sensor input
| Pin | Connection | Info
|--|--|--
| 17 | VTOUCH 1 | Pulled down by 18k
| 18 | VTOUCH 3 | Pulled down by 18k
| 19 | VTOUCH 2 | Pulled down by 18k
| 20 | Digital 3V3 | Use to supply touch sensitive resistors

The board has a voltage divider prepared to read out resistive touch sensors that range from 2M to 4k in resistance depending on their load. By using the common supply 3v3 and the 18k resistor to ground on the board it yields a sensing voltage off:

- no pressure -> 2M + 18k -> 0.03V
- light pressure (20g) -> 200k + 18k -> 0.27V
- strong pressure (2000g) -> 4k + 18k -> 2.7

# Adapter cables

The cables send to Daniel on November 15

![board apatders](./img/adapter_cables_1.png)

## Firmware flashing adapter

to use the adapter as shown in the picture, the J-Link needs the 5 Volt supply output enabled.

- download and install the software pack https://www.segger.com/downloads/jlink#J-LinkSoftwareAndDocumentationPack
- Connect the J-link to the PC
- run Segger J-link commander
- enter the command `power on`
- disconnect and connect the j-link

if the chinese fake adapter does not support this feature, you need to supply 5V through the little red connector. Use some of the spare cables or the motor power adapter (which has a 5V output)


![board apatders](./img/adapter_cables_4.png)

## CAN bus connections

connect the GND from the power cable to the center line of the CAN USB adapter.

![board apatders](./img/adapter_cables_2.png)

Connection to the USB dongle. There are 2 CAN data cables, if using the left and right hand controllers, connect both to the Adapter at CAN L / CAN H and disable the 120 Ohm termination resistor of the dongle (small switch next to screw terminal).

![board apatders](./img/adapter_cables_3.png)

## Position sensor connections

![board apatders](./img/adapter_cables_5.png)

## Motor connections

the motor connectors have a roman number indicating if it is motor I II or III

![board apatders](./img/adapter_cables_6.png)

## Final remarks

To run a CANopen network, there need to be at least 2 devices. SO flashing 2 Boards and connectimg them like in the motor Picture should to the trick.