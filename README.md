# Hoymiles-Meter-Emulator
Map data from a 3 phase Hoymiles HMeter-CT-T120-RW smart meter onto a single phase Meter-1S-G3 for use with a Hoymiles single phase hybrid inverter HIS-3L-G3.

Code is suitable to run with AppDaemon, but does not use that much of AppDaemon's functions (besides the nice autostart feature after having updated the source code).

The hoymiles_meter_emulator polls data from the HMeter, converts it suitable for a Meter-1S-G3, and publishes it as a pymodbus TCP server.

Since the HMeter offers Modbus TCP over WLAN, this setup is useful if there is no possibility to connect the smart meter placed with its CTs near the grid connection and the inverter by an RS485 cable. In my setup, the HMeter connects to the emulator, the emulator publishes the data, and a Wireshare Ethernet-to-RS485 adapter connected by RS485 to the inverter transmits the emulator data into the inverter. The Wireshare adapter is connected with its Ethernet connection using a Powerline adapter.

The Hoymiles HMeter-CT-T120-RW uses the same Modbus registers as an Eastron SDM630. Furthermore, it looks quite the same as a Eastron SEM3-WL-2, which in turn seems also to be sold as APSystems SEM3-WL-2.

Polling interval is 2 seconds.

The HMeter is very picky about its Modbus TCP connection. It allows only for one connection at a time. Using more than one connection results in chaotic responses and lots of errors raised by pymodbus. When changing the connection to a new IP, either reset the HMeter by pressing its button for at least 10 seconds (which will unfortunately also reset its WLAN communicaiton parameters like SSID and password), or wait for 30 minutes wuth the HMeter not connected (also not to the Hoymiles installer app). It looks as if the HMeter is doing a restart every 30 minutes to clean things up.
