# ECG and PPG Heart Rate Monitoring System
Capstone Project - ESP32 based heart rate monitoring system using ECG and PPG Sensors

## Authors
Fatima Khalid, Harshitha Mummidivarapu, Manasa Naraharisetty, Silvana Shammami

## Faculty Advisor
Dr. Amar Basu, Department of Electrical & Computer Engineering 

## Project Overview
This project implements an ESP32-based heart rate monitoring system using two different measurement methods: Electrocardiography (ECG) and Photoplethysmography (PPG).

The ECG sensor measures the electrical activity of the heart, while the PPG sensor uses optical signals to detect changes in blood volume. The system processes both signals, calculates heart rate in beats per minute (BPM), and displays the results on a 16x2 LCD.

## Hardware Components
- ESP32 development board
- AD8232 ECG sensor
- MAX30102 PPG sensor
- 16x2 LCD
- ECG electrodes
- Connecting wires and other components

# Hardware Setup
<img width="479" height="555" alt="image" src="https://github.com/user-attachments/assets/1d499636-c477-4825-a213-e02c58b893c5" />

## Software and Tools
- Arduino IDE – ESP32 programming
- Python – Serial data collection and processing
- Visual Studio Code – Python development
- Excel – Data analysis and visualization
- Altium Designer – PCB schematic and layout design

## Project Features
- ECG signal acquisition and filtering
- Adaptive threshold-based R-peak detection
- PPG pulse detection using the MAX30102 sensor
- BPM calculation from both sensors
- Real-time heart rate display on an LCD
- Python-based serial data collection
- CSV and Excel data logging
- BPM comparison and visualization using Excel

## How to Run
1. Connect the AD8232 and MAX30102 sensors to the ESP32.
2. Open the Arduino source file in Arduino IDE.
3. Select the appropriate ESP32 board and COM port.
4. Upload the program to the ESP32.
5. Open the Serial Monitor to verify sensor readings.
6. Close the Serial Monitor before running the Python script.
7. Update the COM port in the Python script if necessary.
8. Run the Python script to collect and save sensor measurements.

## Results
The system was tested using continuous ECG and PPG measurements. The recorded BPM values were saved and analyzed using Excel to observe changes over time and compare the readings from both sensors.

## Future Improvements
- Complete and test the custom PCB.
- Implement wireless data transmission.
- Explore Pulse Arrival Time (PAT) and Pulse Transit Time (PTT) measurements.
- Improve signal processing and motion artifact reduction.
