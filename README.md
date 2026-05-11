# Autonomous/Piloted Aerial Drone Control System

A comprehensive Python-based drone control system supporting both autonomous flight and manual piloting with multiple flight modes, safety features, and realistic physics simulation.

## Features

### Flight Modes
- **MANUAL**: Direct motor control without stabilization
- **STABILIZE**: Self-leveling flight with attitude stabilization
- **ALTITUDE_HOLD**: Maintains altitude while allowing manual control
- **POSITION_HOLD**: GPS-based position hold
- **AUTONOMOUS**: Waypoint navigation with automatic mission execution
- **RETURN_TO_HOME**: Automatic return to launch position
- **LAND**: Autonomous landing sequence

### Safety Features
- Pre-arm safety checks (battery, GPS, sensors)
- Low battery detection and automatic landing
- Maximum altitude enforcement (400ft/120m default)
- Geofence boundary protection
- Emergency stop capability
- GPS fix requirement for autonomous modes

### Control Systems
- PID-based attitude stabilization (roll, pitch, yaw)
- Altitude hold controller
- GPS position hold
- Autonomous waypoint navigation
- Quadcopter X-configuration motor mixing

### Sensor Integration
- GPS positioning (latitude, longitude, altitude)
- IMU (roll, pitch, yaw attitude)
- Velocity estimation
- Battery monitoring
- GPS satellite tracking

## Architecture

### Core Components

1. **DroneController** - Main controller managing all subsystems
2. **FlightController** - PID-based stabilization and control
3. **AutonomousNavigator** - Waypoint navigation and path planning
4. **DroneSimulator** - Physics simulation for testing
5. **PIDController** - Reusable PID implementation

## Installation

```bash
pip install numpy
```

## Quick Start

### Basic Manual Flight

```python
from drone_controller import DroneController, FlightMode
from drone_simulator import DroneSimulator

# Initialize
drone = DroneController()
sim = DroneSimulator()

# Set initial sensor data
drone.update_sensors(sim.get_sensor_data())

# Configure and arm
drone.set_flight_mode(FlightMode.STABILIZE)
drone.arm()

# Main control loop
for i in range(1000):
    # Set manual inputs (0-100 for throttle, -100 to 100 for roll/pitch/yaw)
    drone.set_manual_input(throttle=60, roll=0, pitch=0, yaw=0)

    # Update controller
    motors = drone.update(dt=0.01)

    # Update simulation
    sim.update(motors, dt=0.01)
    drone.update_sensors(sim.get_sensor_data())

    # Get status
    status = drone.get_status()
    print(f"Altitude: {status['position']['alt']:.2f}m")

# Land and disarm
drone.set_flight_mode(FlightMode.LAND)
```

### Autonomous Mission

```python
from drone_controller import DroneController, FlightMode, Position

drone = DroneController()
sim = DroneSimulator()

drone.update_sensors(sim.get_sensor_data())

# Define mission waypoints
drone.navigator.add_waypoint(Position(latitude=37.7749, longitude=-122.4194, altitude=10))
drone.navigator.add_waypoint(Position(latitude=37.7750, longitude=-122.4194, altitude=15))
drone.navigator.add_waypoint(Position(latitude=37.7750, longitude=-122.4193, altitude=15))

# Set to autonomous mode and arm
drone.set_flight_mode(FlightMode.AUTONOMOUS)
drone.arm()

# Mission execution loop
while drone.is_armed and drone.flight_mode != FlightMode.POSITION_HOLD:
    motors = drone.update(dt=0.01)
    sim.update(motors, dt=0.01)
    drone.update_sensors(sim.get_sensor_data())

    # Check waypoint progress
    current_wp = drone.navigator.get_current_target()
    if current_wp:
        print(f"Flying to: {current_wp.latitude}, {current_wp.longitude}")

# Mission complete - land
drone.set_flight_mode(FlightMode.LAND)
```

## Running the Demos

The included simulator demonstrates all flight modes:

```bash
python drone_simulator.py
```

This runs four demo scenarios:
1. Manual flight with stabilization
2. Altitude hold mode
3. Autonomous waypoint mission
4. Return to home failsafe

## API Reference

### DroneController

#### Methods

**arm() -> bool**
- Arms the drone after pre-arm checks
- Returns True if successful

**disarm()**
- Disarms the drone and stops motors

**set_flight_mode(mode: FlightMode) -> bool**
- Changes flight mode
- Returns True if successful

**set_manual_input(throttle, roll, pitch, yaw)**
- Sets manual control inputs
- throttle: 0-100
- roll/pitch/yaw: -100 to 100

**update(dt: float) -> MotorOutputs**
- Main control loop update
- dt: time step in seconds
- Returns motor outputs

**update_sensors(sensor_data: SensorData)**
- Updates sensor readings

**get_status() -> dict**
- Returns current drone status

**emergency_stop()**
- Immediately kills motors

### AutonomousNavigator

#### Methods

**set_home(position: Position)**
- Sets home position for return-to-home

**add_waypoint(position: Position)**
- Adds waypoint to mission

**clear_waypoints()**
- Clears all waypoints

**get_current_target() -> Optional[Position]**
- Gets current target waypoint

### FlightController

#### Methods

**stabilize(control: ControlInputs, sensor: SensorData) -> MotorOutputs**
- Stabilized flight control

**altitude_hold(target_altitude: float, control: ControlInputs, sensor: SensorData) -> MotorOutputs**
- Altitude hold control

**position_hold(target_position: Position, sensor: SensorData) -> MotorOutputs**
- GPS position hold control

## Configuration

### PID Tuning

Adjust PID gains in FlightController initialization:

```python
# Attitude control
self.roll_pid = PIDController(kp=2.5, ki=0.1, kd=0.8)
self.pitch_pid = PIDController(kp=2.5, ki=0.1, kd=0.8)
self.yaw_pid = PIDController(kp=3.0, ki=0.05, kd=0.5)

# Altitude control
self.altitude_pid = PIDController(kp=5.0, ki=0.5, kd=2.0)

# Position control
self.position_x_pid = PIDController(kp=1.0, ki=0.1, kd=0.5)
self.position_y_pid = PIDController(kp=1.0, ki=0.1, kd=0.5)
```

### Safety Parameters

Configure in DroneController initialization:

```python
self.min_battery_voltage = 10.5      # Volts
self.max_altitude = 120.0            # Meters (400ft)
self.geofence_radius = 500.0         # Meters
```

### Waypoint Tolerance

Adjust in AutonomousNavigator:

```python
self.waypoint_tolerance = 2.0  # meters
```

## Motor Configuration

Quadcopter X configuration:

```
    3(FL)      1(FR)
       \        /
         \    /
          \  /
           \/
           /\
          /  \
         /    \
       /        \
    2(RL)      4(RR)
```

Motor numbering:
- Motor 1: Front-Right
- Motor 2: Rear-Left
- Motor 3: Front-Left
- Motor 4: Rear-Right

## Safety Guidelines

1. Always perform pre-arm checks
2. Test in simulation before real hardware
3. Set appropriate geofence boundaries
4. Monitor battery levels
5. Have emergency stop ready
6. Ensure GPS fix for autonomous modes
7. Test in open areas away from obstacles
8. Follow local aviation regulations

## Hardware Integration

To integrate with real hardware, implement interfaces for:

1. **Motor Controllers (ESCs)**
   - PWM/DSHOT output for motor control
   - Typically 1000-2000μs pulses

2. **IMU Sensor**
   - Read accelerometer and gyroscope
   - Implement sensor fusion (complementary filter or Kalman)

3. **GPS Module**
   - NMEA or UBX protocol parsing
   - Position and velocity updates

4. **Barometer**
   - Altitude estimation
   - Vertical velocity calculation

5. **Radio Receiver**
   - RC input for manual control
   - Failsafe handling

Example integration pattern:

```python
from drone_controller import DroneController, SensorData, Position, Attitude

class HardwareInterface:
    def read_sensors(self) -> SensorData:
        # Read from actual sensors
        imu_data = self.imu.read()
        gps_data = self.gps.read()

        return SensorData(
            position=Position(
                latitude=gps_data.lat,
                longitude=gps_data.lon,
                altitude=gps_data.alt
            ),
            attitude=Attitude(
                roll=imu_data.roll,
                pitch=imu_data.pitch,
                yaw=imu_data.yaw
            ),
            # ... other sensor data
        )

    def write_motors(self, motors: MotorOutputs):
        # Convert to PWM signals
        self.esc1.write_pwm(1000 + motors.motor1 * 10)
        self.esc2.write_pwm(1000 + motors.motor2 * 10)
        self.esc3.write_pwm(1000 + motors.motor3 * 10)
        self.esc4.write_pwm(1000 + motors.motor4 * 10)

# Usage
hw = HardwareInterface()
drone = DroneController()

while True:
    sensor_data = hw.read_sensors()
    drone.update_sensors(sensor_data)
    motors = drone.update(dt=0.01)
    hw.write_motors(motors)
```

## Extending the System

### Adding New Flight Modes

```python
# In DroneController.update()
elif self.flight_mode == FlightMode.YOUR_MODE:
    # Your custom flight logic
    self.motor_outputs = custom_controller(...)
```

### Custom Navigation Algorithms

Extend AutonomousNavigator:

```python
class CustomNavigator(AutonomousNavigator):
    def compute_path(self, start, goal):
        # Your path planning algorithm (A*, RRT, etc.)
        pass
```

### Sensor Fusion

Implement Kalman filter or complementary filter for better state estimation:

```python
class StateEstimator:
    def fuse_sensors(self, imu, gps, baro):
        # Sensor fusion logic
        return fused_state
```

## Performance Considerations

- Control loop should run at 100-400Hz for stable flight
- Sensor fusion typically 100-200Hz
- GPS updates at 1-10Hz
- Waypoint navigation at 10-50Hz

## Troubleshooting

**Drone oscillates in stabilize mode**
- Reduce P gain or increase D gain
- Check for mechanical vibrations

**Altitude drifts in altitude hold**
- Tune altitude PID gains
- Check barometer calibration

**Position drifts in GPS modes**
- Ensure good GPS fix (6+ satellites)
- Tune position PID gains
- Check for GPS interference

**Motors don't spin**
- Check if armed
- Verify throttle input > 0
- Check motor output values

## License

MIT License - Feel free to use and modify for your projects.

## Disclaimer

This is educational/experimental software. Always follow local regulations for UAV operation. Test thoroughly in simulation before any real flight. The authors are not responsible for any damage or injury resulting from use of this software.