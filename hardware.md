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

on startup, it blinks at 2 Hz. If the Motor voltage is present and the Servo Control started, it will flash once every 2 seconds. The flashing is done in the Loop processing CAN messages, acting like a hearbeat of the device

### TMC2209 Driver Error

The LEDs are connected to their respective Drivers DIAG output line. In case of an Error they will light up. The controller can sense this signal and read the specific error from the Driver and take action accordignly / notify the host / shut down operation >> *not implemented yet* <<

### TMC2209 Driver Active

The LEDs are connected to their respective Drivers enable input line. They give visual feedback if the motor is enabled or not.

### Digital Voltage 3V3

The LED is connected to the output of the LDO providing visual feedback that there is a digital source voltage on the data connector (5V) and the controllers are supplied.

## Motor current setting

There is a minimum current when the flat side of the potientiometer points outward like in the picture (red bar on potentiometer number 3) This is also the factory default. Turning even lower has no effect. On my testbench the lowest current setting was about 400mA. When increasing, the current quickly rises over 1A. Increasig further to around 1.4A triggered a shutdown of the driver. I didn't test the full capacity as the maximum that should flow on any motor connection pin is 1A.

![top view](./img/lit-stepper_current_setting.png)

# Connection

## Motor port

- Vin 6 .. 25 Volt
- combined up to 4 Ampere

The connector for the three motors and their power supply is on the left side (view from top and looking at the connectors).

![motor schematic](./img/motschem.png)

![motor connection](./img/motcon.png)

One pin of the connector can carry up to 1A, the power supply uses 8 Pins (4 Supply, 4 GND) so the 3 motors can use up to 4A together.

Since each motor coil also uses a single pin, phase current should not exceed 1A over long periods.

## Data port

- CANopen bus on pin #1 and #3, the board has no termination resistor
- 5V input between pin #2 and #4, 100mA should be enough
- 3 I2C buses on pin #5 to #10
- JTAG SW interface on pin #11 to #16, only needed for debugging and flashing firmware
- 3 ADC Inputs and their common supply voltage on pin #17 to #20

![data schematic](./img/datschem.png)

![data connection](./img/datcon.png)

### Can Port

The can port is the connection to the robot system to report the motor status and receive commands. The 5 Volt input powers the controller and is also split to the I2C subsystem to simplify the wiring.

### I2C Port

The I2C Port exposes 3 I2c buses which share a single SDA line. This means only one bus will be active at a time. Some devices count SDA going low with SCL high as a bus error, so this might be a problem, however not for the AS5200 sensors we plan to use.

The SCL lines contain a 2k2 pull up to 5V, the SDA line doesn't. This is because the AS5200 breakout boards already have a 10k pull up. By combining 3 of them it becomes a compound pull up resistor of 3k3.

### JTAG SW

the absolute minimum to connect to the board s CLK, DIO 3v3 and GND, but under some circumstances NRST might be necessary to flash a new firmware to the board. SWO is an optional Trace output, if it becomes necessary to output  more debug data at high speed.

### Touch

The board has a voltage divider prepared to read out resistive touch sensors that range from 2M to 4k in resistance depending on their load. By using the common supply 3v3 and the 18k resistor to ground on the board it yields a sensing voltage off:

- no pressure -> 2M + 18k -> 0.03V
- light pressure (20g) -> 200k + 18k -> 0.27V
- strong pressure (2000g) -> 4k + 18k -> 2.7V


# Programming

## I2C

Since the SDA line is shared between the 3 buses, only one I2C device can be active at a time.        