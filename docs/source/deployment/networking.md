# Network

The ESP32 and the Raspberry Pi join the same WiFi network. A computer or phone in that network reaches
both by name; no fixed addresses are needed.

| Device | Name | Ports |
|---|---|---|
| ESP32 | `robot.local` | 23: log, commands and recording (telnet), 3232: firmware updates (OTA) |
| Raspberry Pi | `robot-pi.local` | 22: SSH, 8080: web app, 9090: rosbridge |

- **ESP32:** network name and password are in `include/secrets.hpp`, which is never committed (see
  {doc}`../firmware/index`). In a mesh network it joins the strongest access point at power-up.
- **Raspberry Pi:** set the WiFi, the host name `robot-pi`, a user and an SSH key in the Raspberry Pi
  Imager when writing Ubuntu Server 24.04 to the SD card.

If a device does not resolve `.local` names, as some Android phones, use the IP address that the
router shows.

:::{warning}
Neither telnet nor rosbridge asks for a password, and both can start the motors. Run the robot only in
a network you trust.
:::

The balance loop does not depend on the network. If the connection to the controlling program breaks,
the robot stops driving; armed over telnet, it also switches its motors off after a second.
