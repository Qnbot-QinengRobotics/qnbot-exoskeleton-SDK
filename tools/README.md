# Remote Manipulator Data Recording Guide

## Overview

The Remote Manipulator Data Reader now supports full data recording and analysis, including:

- Real-time data logging to CSV files
- Automatic generation of joint position and velocity analysis charts
- Joystick data visualization
- Detailed statistical analysis summary

## Usage

### 1. Data Recording Mode (Recommended)

```bash
python tools/remote_manipulator_data_reader.py --record
```

This mode is dedicated to data recording:
- Displays real-time recording status (duration, data points, sample rate)
- Automatically generates all analysis charts after pressing Ctrl+C
- Generates a detailed statistical summary

### 2. Console Demo Mode

```bash
python tools/remote_manipulator_data_reader.py
```

Basic console demo with data recording enabled.

### 3. GUI Demo Mode

```bash
python tools/remote_manipulator_data_reader.py --gui
```

Graphical interface demo with data recording enabled.

### 4. Help Information

```bash
python tools/remote_manipulator_data_reader.py --help
```

## Generated Files

After the program finishes, the following files are generated in the same directory:

### 1. CSV Data File
- Filename: `remote_manipulator_data_YYYYMMDD_HHMMSS.csv`
- Contains all raw data: timestamps, joystick data, raw joint values, joint radian values

### 2. Charts Directory
- Directory name: `charts_YYYYMMDD_HHMMSS/`
- Contains the following PNG charts:
  - `left_arm_joint_positions.png` - Left arm joint position curves
  - `right_arm_joint_positions.png` - Right arm joint position curves
  - `left_arm_joint_velocities.png` - Left arm joint velocity curves
  - `right_arm_joint_velocities.png` - Right arm joint velocity curves
  - `joystick_data.png` - Joystick data curves

### 3. Analysis Summary File
- Filename: `analysis_summary_YYYYMMDD_HHMMSS.txt`
- Contains:
  - Recording duration and data point statistics
  - Per-joint statistics (mean, standard deviation, min/max)
  - Average sample rate

## Charts Description

### Joint Position Charts
- Shows position changes for 8 joints (radians)
- Each subplot shows one joint's time series
- Includes mean and standard deviation statistics

### Joint Velocity Charts
- Shows velocity changes for 8 joints (rad/s)
- Calculated via numerical differentiation of position data
- Includes mean, standard deviation, and maximum velocity statistics

### Joystick Data Charts
- Shows X/Y axis data for left and right joysticks
- Reflects the operator's control input in real time

## Programmatic Usage

```python
from tools.remote_manipulator_data_reader import RemoteManipulatorReader

# Create reader (with data logging enabled)
reader = RemoteManipulatorReader(
    port="/dev/tty.usbmodemCMSIS_DAP2", 
    baudrate=2000000, 
    enable_logging=True
)

# Start reading data
reader.start()

# Your application logic...

# Stop reading (charts are auto-generated)
reader.stop()

# Optional: save analysis summary
reader.save_analysis_summary()

# Get logged data
logged_data = reader.get_logged_data()
```

## Dependencies

Ensure the following Python packages are installed:

```bash
pip install numpy matplotlib pyserial
```

For GUI features, also install:

```bash
pip install PyQt5
```

## Notes

1. Data logging is enabled by default; set `enable_logging=False` if not needed
2. Chart generation requires matplotlib; ensure it is installed
3. Velocity is calculated using simple numerical differentiation, which may contain noise
4. Long recordings may generate large amounts of data; monitor disk space
5. Chart generation at the end of the program may take a few seconds
