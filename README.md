# CC3200 Embedded RC Car

An embedded RC car built using the Texas Instruments CC3200
microcontroller. The project integrates infrared remote control, motor
control, accelerometer sensing, an OLED display, and AWS IoT
connectivity.

**Project Website & Demo:** [View the RC Car project website](https://sites.google.com/ucdavis.edu/rc-car-uriel/home)

![CC3200 Embedded RC Car](docs/rc_car.jpg)

## Features

-   Controls vehicle movement using an infrared remote
-   Decodes IR signals using GPIO interrupts and timer-based pulse
    measurements
-   Controls two motors using GPIO and PWM
-   Reads accelerometer data over I2C
-   Converts raw accelerometer readings to acceleration in m/s²
-   Displays sensor information on an OLED using SPI
-   Connects the CC3200 to AWS IoT
-   Publishes accelerometer data to an AWS IoT Device Shadow

## System Overview

``` text
                    ┌─────────────────┐
                    │    IR Remote    │
                    └────────┬────────┘
                             │
                             ▼
                    ┌─────────────────┐
                    │   IR Receiver   │
                    └────────┬────────┘
                             │ GPIO / Interrupts
                             ▼
                    ┌─────────────────┐
                    │    TI CC3200    │
                    └─────────────────┘
                      │       │       │
                  PWM/GPIO   I2C     SPI
                      │       │       │
                      ▼       ▼       ▼
                   Motors  Acceler.  OLED
                              │
                              │ Wi-Fi
                              ▼
                        ┌─────────────┐
                        │   AWS IoT   │
                        │Device Shadow│
                        └─────────────┘
```

## Hardware & Technologies

**Hardware** - Texas Instruments CC3200 - IR receiver and remote -
Accelerometer - OLED display - DC motors / RC car platform

**Software & Interfaces** - C - Code Composer Studio - TI SimpleLink /
DriverLib - GPIO - PWM and hardware timers - I2C - SPI - Wi-Fi - AWS IoT
Device Shadow

## Implementation

### IR Remote Control

IR signals are captured through a GPIO interrupt. Timer measurements are
used to distinguish between short and long pulses and reconstruct the
transmitted bit pattern.

Decoded button values are mapped to vehicle commands including forward,
backward, left, right, rotation, and stop.

### Motor Control

The two motors are controlled through GPIO direction signals and
PWM-generated speed control. Different PWM duty cycles are used to
control the left and right motors and support directional movement and
turning.

### Accelerometer & OLED

Accelerometer measurements are read over I2C and converted from raw
sensor values into acceleration in m/s².

The OLED display communicates with the CC3200 over SPI and provides
local display of sensor information.

### AWS IoT

The CC3200 can communicate with AWS IoT over Wi-Fi and publish
accelerometer measurements to an AWS IoT Device Shadow using HTTP
requests over a TLS connection.

AWS-specific endpoint and Thing identifiers have been replaced with
placeholders in the public repository. Device credentials are not
included.

## Repository Structure

-   `main.c` --- Main application logic, IR decoding, motor control,
    accelerometer processing, OLED interaction, and AWS communication
-   `gpio_if.c` --- GPIO interface utilities
-   `i2c_if.c` --- I2C interface utilities
-   `timer_if.c` --- Timer configuration and utilities
-   `uart_if.c` --- UART interface utilities
-   `network_common.c` --- Network configuration and connectivity
-   `Adafruit_*` --- OLED graphics and display functionality
-   `syscfg/` --- Generated pin-multiplexing configuration
-   `utils/` --- Network utilities
-   `timer_ours_3.0.syscfg` --- TI SysConfig project configuration
-   `CC3200.ccxml` --- CC3200 target configuration

## Project Context

Developed as an embedded systems project at the University of
California, Davis.

The project provided hands-on experience integrating hardware
interfaces, interrupts, timers, motor control, sensor communication,
local display output, networking, and cloud connectivity within a single
embedded system.
