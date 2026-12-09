# Tree Tilt Monitoring System

A desktop dashboard that displays a live 3D tree leaning according to MPU6050 tilt readings, PIR motion status, raw accelerometer readings, connection state, and angle history.

## Hardware wiring

### ESP8266 NodeMCU + MPU6050
- MPU6050 VCC -> 3V3 (recommended for a bare 3.3 V-compatible module)
- MPU6050 GND -> GND
- MPU6050 SDA -> D2 (GPIO4)
- MPU6050 SCL -> D1 (GPIO5)

### PIR sensor
- PIR VCC -> the voltage required by your specific PIR module
- PIR GND -> ESP8266 GND
- PIR OUT -> D0 (GPIO16)

**Important:** Make sure the PIR OUT signal never exceeds 3.3 V at the ESP8266 pin. Do not connect a motor or relay in this version. Power off before changing wiring.

## 1. Upload the ESP8266 firmware
1. Open `esp8266_firmware/TreeTiltMonitor.ino` in Arduino IDE.
2. Select **NodeMCU 1.0 (ESP-12E Module)**.
3. Select the ESP8266's actual COM port under Tools > Port.
4. Upload.
5. Firmware uses USB serial at **115200 baud** and outputs lines in this format:
   `DATA,pitch,roll,accelX,accelY,accelZ,pir`

## 2. Install Python dependencies
From the `python_app` directory, open Command Prompt and run:

```bat
py -m pip install -r requirements.txt
```

## 3. Run the dashboard
Close Arduino Serial Monitor first (only one application can normally open the COM port at a time).

```bat
py tree_tilt_dashboard.py --port COM6
```

Replace `COM6` with the correct port shown in Arduino IDE / Device Manager.

To preview the dashboard without connecting hardware:

```bat
py tree_tilt_dashboard.py --demo
```

## Notes
- The dashboard's 3D tree is procedurally rendered using Matplotlib and updates as new serial data arrives.
- The orientation is estimated from accelerometer readings. It is useful for tilt monitoring while stationary, but acceleration and vibration can make it fluctuate during movement.
- Accelerometer-only readings cannot determine true yaw. The displayed project focuses on pitch and roll.
- The 3D model is a visualization, not a calibrated measurement instrument.
- If the port cannot open, close Serial Monitor, verify the COM port, and reconnect the USB cable.
