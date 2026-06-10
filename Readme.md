# Nexus AV Autonomous Driving CV Dashboard & Simulation

A real-time, browser-based Computer Vision (CV) cockpit and autonomous vehicle (AV) simulation system. The application uses a custom-made OutRun-style pseudo-3D road simulator to demonstrate lane detection, vehicle detection, distance/depth estimation, and collision warning logic in real-time.

![Nexus AV Dashboard Dashboard Mockup](https://raw.githubusercontent.com/google/assets/main/avatar.png) <!-- Decorative or fallback illustration if user has image views -->

## Features

- **Real-Time Object Detection**: Integrated with **TensorFlow.js (COCO-SSD Lite)** to detect cars, trucks, buses, motorcycles, and pedestrians on video and webcam streams.
- **Dynamic Lane Tracking (CV)**: Algorithmic pixel-scanning and thresholding to locate road boundaries (yellow/white markings), calculate road center offsets, and trigger Lane Departure Warnings (LDW).
- **Depth & TTC Calculations**: Geometric depth estimation ($D = F \cdot H_{real} / H_{box}$) and Time-to-Collision ($TTC = D / V_{rel}$) tracking algorithms.
- **Autonomous Emergency Braking (AEB)**: Dynamic collision corridor checking that automatically engages brakes and triggers warning HUD alarms when collision risk becomes critical.
- **Interactive Autopilot Simulation**: A pseudo-3D highway simulator with autonomous cars, raycasting sensors (simulated LiDAR), Adaptive Cruise Control (ACC), and Autonomous Lane Changes (ALC).
- **HUD HUD Instrument Panel**: Features polar scanning radar sweeps, analog speedometer gauges, logs console, and rolling diagnostics graphs.
- **No Native Dependencies**: Pinned to CDN-hosted assets. Zero installations required.

## Project Structure

```
autonomous-driving-cv/
├── index.html           # Main dashboard layout and CSS/JS integrations
├── style.css            # Dark glassmorphic sci-fi HUD styling
├── app.js               # Central DOM binding, sound synthesizer and main loop
├── cvEngine.js          # Lane fitting, depth heuristics and TF.js tracker
├── simulationEngine.js  # 3D traffic simulation, raycasts and autopilot AI
└── README.md            # Project documentation and guide
```

## How to Run Locally

Because the application uses ES6 Javascript Modules (`type="module"`), modern browsers block these files when opened directly via the double-click file system (`file://` protocol) due to CORS security restrictions.

**You must serve the project folder using a local web server.**

Choose one of these easy methods:

### Method 1: Using Python (Recommended if python is installed)
1. Open PowerShell or Command Prompt.
2. Navigate to the project directory:
   ```cmd
   cd C:\Users\LENOVO\.gemini\antigravity\scratch\autonomous-driving-cv
   ```
3. Run the Python HTTP server:
   ```cmd
   python -m http.server 3000
   ```
4. Open your browser and navigate to: **[http://localhost:3000](http://localhost:3000)**

### Method 2: Using Node.js / npx
1. Open PowerShell or Command Prompt.
2. Run a zero-install static server command:
   ```cmd
   npx serve C:\Users\LENOVO\.gemini\antigravity\scratch\autonomous-driving-cv
   ```
3. Open the browser link output in the console (usually `http://localhost:3000` or `http://localhost:5000`).

### Method 3: Using VS Code Extension
1. Open the folder `autonomous-driving-cv` in VS Code.
2. Install the **Live Server** extension by Ritwick Dey.
3. Click the **"Go Live"** button in the bottom-right status bar of VS Code.

## Telemetry Metrics Guide

- **LIDAR Depth Map**: The circular radar sweep representing spatial coordinates of obstacles relative to the ego vehicle. Points fade with time and color from green (safe) to orange (warning) to pink (danger).
- **TTC (Time-to-Collision)**: The calculated time in seconds before a collision will occur if relative speeds remain constant. A value under 2.0s triggers warning states and AEB brakes.
- **Lane Offset**: Deviations from the exact center of the lane. If the car shifts more than 0.8m, it flashes the rumble borders and sound alert.
- **Diagnostics Chart**: Line charts updating at 30Hz plotting Speed (Cyan), Distance to closest obstacle (Orange), and Time-to-Collision (Pink).
