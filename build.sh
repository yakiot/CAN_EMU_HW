# pio run
# pio run -t upload -t monitor
# pio run -t upload
# pio run -t monitor
# pio pkg list

# pio device monitor -p /dev/cu.usbserial-A5069RR4 -b 115200
# pio device list
# pio device monitor -p /dev/cu.wchusbserial110

# ISO 15765-4 (CAN 2.0B)
pio run -e passenger_obd2 -t upload -p /dev/cu.wchusbserial210
# J1939 (CAN 2.0A)
# pio run -e heavy_duty_j1939 -t upload