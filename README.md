# Stepper Segger

# Building

__important steps__
- after cloning the canopen submodule, delete file `stmbase/CANOpenNode/301/CO_config.h` It has been edited and moved to the project src folder.

# Install tools:
- For sending basic CANopen commands
```
sudo add-apt-repository ppa:lely/ppa
sudo apt install can-utils liblely-coapp-dev liblely-co-tools python3-dcf-tools
```

# CANopen

find additional information in stmbase -> CANopen.md

__Notable__, after flashing this firmware, you need to assign a Node-id to the device once using LSS like:

```
[5] lss_set_node 23
[5] OK
[6] lss_store
[6] OK
```

# Device

The hardware files are located in the Folder "schematic". Additional Info on the LEDs and parameters in the file hardware.md