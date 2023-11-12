# Stepper Segger

# Building

__important steps__
- after cloning the canopen submodule, delete file `stmbase/CANOpenNode/301/CO_config.h` It has been edited and moved to the project src folder.

## Segger Embedded Studio

1. Download "Embedded Studio for Arm" for your plattform (windows / linux / Mac)

    __!! Tested with Version 7.30 !!__

    https://www.segger.com/downloads/embedded-studio/

    when asked to install drivers for j-link and so on, accept

2. Install stm32f1xx board support package

    open package manager.

    ![open package manager](./img/embedded_studio_1.png)

    install package

    ![install package](./img/embedded_studio_2.png)

3. Open the project / solution

    ![open project](./img/embedded_studio_3.png)

4. Connect a board

5. Build, download and run the firmware

    on the left, you can also select "Release" instead of Debug if you have no interest in debugging.

    ![open project](./img/embedded_studio_5.png)


# Setting a CANopen Node id

after flashing this firmware, you need to assign a Node-id to the device once using the Lely-Bridge tools and CANopen LSS commands.
Check the file stmbase/CANopen.pdf

```
[5] lss_set_node 23
[5] OK
[6] lss_store
[6] OK
```

# Device

- The hardware files are located in the Folder "schematic".
- Additional Info on the LEDs and connector in the file hardware.md / hardware.pdf