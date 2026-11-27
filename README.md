# 🧠 Mind Control Car

A brain-controlled robotic car that explores the use of EEG (Electroencephalography) signals to control vehicle movement through brainwave-based commands.

The project aims to enable hands-free robotic movement by processing brainwave signals and transmitting control commands to a NodeMCU ESP8266.

## 🚀 Features

- EEG-based brainwave signal acquisition
- Hands-free robotic control
- Wireless communication using NodeMCU ESP8266
- Motor control using L293D motor driver
- Forward, backward, left and right movement
- Brain-computer interface (BCI) experimentation

## 🛠️ Hardware Components

- NodeMCU ESP8266
- BioAmp EXG Pill (EEG Sensor)
- L293D Motor Driver
- DC Motors
- Robot Chassis
- Battery / Power Supply
- Connecting Wires

## 💻 Software & Tools

- Arduino IDE
- Embedded C/C++
- Python (only if used in the signal-processing implementation)

## ⚙️ Working Principle

1. The BioAmp EXG Pill acquires electrical signals from the brain.
2. The acquired signals are processed to identify control patterns.
3. Corresponding movement commands are transmitted to the NodeMCU.
4. The NodeMCU controls the motors through the L293D motor driver.
5. The robotic car moves according to the interpreted commands.

## 🎯 Project Objective

The main objective is to explore Brain-Computer Interface (BCI) technology and its application in robotics, wireless communication, and hands-free vehicle control.

## 🔧 Setup

1. Install Arduino IDE.
2. Install ESP8266 board support.
3. Connect the NodeMCU and motor driver according to the circuit configuration.
4. Connect the EEG sensor according to its hardware requirements.
5. Upload the appropriate Arduino code.
6. Power the system and test the control mechanism.

## ⚠️ Disclaimer

This project is developed for educational and experimental purposes. EEG signals are not direct or reliable indicators of specific thoughts. Use appropriate electrical safety precautions while testing the hardware.

## 👨‍💻 Author

**Viren Rathore**

B.Tech – Artificial Intelligence & Data Science
