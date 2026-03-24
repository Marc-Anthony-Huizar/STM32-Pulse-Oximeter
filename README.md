# STM32 Pulse Oximeter (FreeRTOS)

Real-time pulse oximeter implemented on the STM32F407G-DISC1 using the MAX30102 sensor.  
This project processes raw PPG data to extract heart rate (BPM) using an embedded signal processing pipeline.

---

## Overview

The system acquires photoplethysmography (PPG) data from the MAX30102 over I2C, processes the signal in real time, and displays computed heart rate on an SSD1306 OLED.

The implementation is structured as a modular embedded system with separate driver, processing, and application layers.

---

## Features

- MAX30102 driver with register-level I2C communication  
- FIFO-based sample acquisition and parsing  
- DC removal using moving average filtering  
- AC smoothing using a fixed-point IIR filter  
- Hysteresis-based peak detection  
- BPM estimation from inter-beat interval (IBI)  
- FreeRTOS task-based architecture  
- SSD1306 OLED display output  

---

## System Architecture

MAX30102 (I2C)
-> FIFO Interface
-> DC Removal
-> AC Smoothing 
-> Peak Detection 
-> BPM Calculation
-> OLED Display


---

## Hardware

- STM32F407G-DISC1 (Cortex-M4 @ 168 MHz)  
- MAX30102 Pulse Oximeter Sensor  
- SSD1306 OLED Display (I2C)  

---

## Software Structure

### Driver Layer
- `oximeterp.c/h` — MAX30102 I2C driver  
- `fifo.c/h` — FIFO access and sample parsing  

### Signal Processing
- `dc_ac.c/h` — DC removal (moving average)  
- `ac_smooth.c/h` — fixed-point IIR smoothing  
- `peak_detect.c/h` — peak detection and BPM estimation  

### Application
- `main.c` — RTOS tasks and system orchestration  

---

## Design Considerations

- Fixed-point arithmetic is used to avoid floating-point overhead  
- Hysteresis thresholds reduce false peak detection due to noise  
- A refractory period prevents multiple detections per heartbeat  
- RTOS task prioritization ensures consistent sampling  

---

## Challenges

- Handling noisy PPG signals and baseline drift  
- Preventing false peak detections  
- Maintaining timing consistency under RTOS  
- Debugging I2C communication and FIFO behavior  

---

## Tools

- STM32CubeIDE  
- STM32 HAL  
- FreeRTOS (CMSIS-V2)  
- Embedded C  

---

## Author

Marc Anthony Huizar  
Computer Engineering Technology, RIT  
