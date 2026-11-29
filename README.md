# Autonomous Pet Companion RC Car & Collar (ESP32)

An autonomous interactive pet companion robot built with two ESP32 DevKit V1 boards (Car + Wearable Collar) using a hybrid sensor-fusion stack: **ESP-NOW + U-shaped aluminum foil directional shield**, **one-way synced ultrasonic ranging**, **3× 38 kHz optical IR receivers**, and **3× obstacle-avoidance ultrasonics**.

## Repository Structure
- `Car/20-11/20-11.ino` — Car ESP32 firmware (360° step-by-step radar scan, Fast GO sprint, 3× obstacle avoidance, 3× IR steering/turnaround, synced ultrasonic arrival stop)
- `Collar/collar_20-11/collar_20-11.ino` — Collar/Beacon ESP32 firmware (ESP-NOW Ch 1 broadcast, 38 kHz IR bursts, synced ultrasonic trigger)
- `Collar/collar_20-11/Collar_Wiring_Diagram.pdf` — Collar circuit schematic & pinout
- `Smart_Pet_Companion_Project_Context.pdf` — Full system architecture, hardware evolution, pin maps & engineering log
