# Quadbot: Wi-Fi Controlled Quadruped Robot (STM32)

A 3D-printed, four-legged robot with 8 servos, inverse kinematics and a browser-based controller.

![Quadbot](images/robot_main.jpg)

## Demo

![Walking forward](images/walking.gif)

## Features

- Walk forward and backward
- Turn left and right
- Sit and stand
- Shake and say hi
- Phone control with no router or internet connection

## Hardware

| Part | Role |
|---|---|
| STM32F103C8T6 | Main controller: commands and kinematics |
| ESP-01 | Wi-Fi access point and web server |
| PCA9685 | Servo PWM driver |
| 8 x MG90S servos | 2 per leg |
| 2 x Li-ion cells | Onboard power |
| 3D-printed parts | Body and legs |

## Architecture

<img src="images/architecture.png" alt="System architecture" width="400">

| Link | Interface |
|---|---|
| Phone to ESP-01 | Wi-Fi |
| ESP-01 to STM32 | UART |
| STM32 to PCA9685 | I2C |
| PCA9685 to servos | PWM |

## How it works

1. The ESP-01 creates an access point and serves the control page at `192.168.4.1`.
2. Each button sends a command byte to the STM32 over UART.
3. A UART interrupt on the STM32 receives the byte.
4. Inverse kinematics converts foot positions into joint angles.
5. The STM32 writes the servo positions to the PCA9685 over I2C.
6. The robot replies with an acknowledgement, shown on the control page.

Example command bytes:

| Command | Byte |
|---|---|
| Sit | `0x02` |
| Say Hi | `0x05` |
| Stop | `0x09` |

## Using the robot

1. Insert the cells and switch the robot on.
2. Connect your phone to the robot's Wi-Fi network.
3. Open `192.168.4.1` in a browser.
4. Tap a command.

## Gallery

| Front | Standing |
|---|---|
| ![Front](images/robot_front.jpg) | <img src="images/robot_standing.jpg" alt="Standing" width="300"> |

| Battery and switch | Web controller |
|---|---|
| <img src="images/robot_battery.jpg" alt="Battery" width="300"> | <img src="images/web_controller.jpg" alt="Web controller" width="300"> |
