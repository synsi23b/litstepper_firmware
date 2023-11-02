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

### LEDs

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

# Programming

## I2C

Since the SDA line is shared between the 3 buses, only one I2C device can be active at a time. To avoid bus errors beeing detece           