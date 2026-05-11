"""
Autonomous/Piloted Aerial Drone Control System
Supports both autonomous flight and manual piloting modes
"""

import numpy as np
from dataclasses import dataclass
from enum import Enum
from typing import Tuple, Optional
import time


class FlightMode(Enum):
    """Flight mode enumeration"""
    MANUAL = "manual"
    STABILIZE = "stabilize"
    ALTITUDE_HOLD = "altitude_hold"
    POSITION_HOLD = "position_hold"
    AUTONOMOUS = "autonomous"
    RETURN_TO_HOME = "return_to_home"
    LAND = "land"


class DroneState(Enum):
    """Drone operational state"""
    IDLE = "idle"
    ARMED = "armed"
    FLYING = "flying"
    LANDING = "landing"
    EMERGENCY = "emergency"


@dataclass
class Position:
    """3D position with GPS coordinates"""
    latitude: float = 0.0
    longitude: float = 0.0
    altitude: float = 0.0  # meters above sea level

    def distance_to(self, other: 'Position') -> float:
        """Calculate distance to another position (simplified)"""
        # Simplified 2D distance calculation
        lat_diff = (other.latitude - self.latitude) * 111000  # rough conversion to meters
        lon_diff = (other.longitude - self.longitude) * 111000 * np.cos(np.radians(self.latitude))
        horizontal = np.sqrt(lat_diff**2 + lon_diff**2)
        vertical = abs(other.altitude - self.altitude)
        return np.sqrt(horizontal**2 + vertical**2)


@dataclass
class Attitude:
    """Drone attitude (orientation)"""
    roll: float = 0.0   # degrees
    pitch: float = 0.0  # degrees
    yaw: float = 0.0    # degrees (heading)


@dataclass
class Velocity:
    """3D velocity vector"""
    vx: float = 0.0  # m/s north
    vy: float = 0.0  # m/s east
    vz: float = 0.0  # m/s up


@dataclass
class SensorData:
    """Aggregated sensor readings"""
    position: Position
    attitude: Attitude
    velocity: Velocity
    battery_voltage: float = 12.6  # volts
    battery_percentage: float = 100.0
    gps_fix: bool = False
    num_satellites: int = 0


@dataclass
class ControlInputs:
    """Manual control inputs (0-100 or -100 to 100)"""
    throttle: float = 0.0    # 0-100
    roll: float = 0.0        # -100 to 100
    pitch: float = 0.0       # -100 to 100
    yaw: float = 0.0         # -100 to 100


@dataclass
class MotorOutputs:
    """Motor output signals (0-100)"""
    motor1: float = 0.0  # front-right
    motor2: float = 0.0  # rear-left
    motor3: float = 0.0  # front-left
    motor4: float = 0.0  # rear-right


class PIDController:
    """PID controller for stabilization"""

    def __init__(self, kp: float, ki: float, kd: float, output_limit: float = 100.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit

        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()

    def update(self, setpoint: float, measured: float) -> float:
        """Update PID controller and return control output"""
        current_time = time.time()
        dt = current_time - self.last_time

        if dt <= 0:
            return 0.0

        # Calculate error
        error = setpoint - measured

        # Proportional term
        p_term = self.kp * error

        # Integral term with anti-windup
        self.integral += error * dt
        self.integral = np.clip(self.integral, -self.output_limit/self.ki, self.output_limit/self.ki)
        i_term = self.ki * self.integral

        # Derivative term
        d_term = self.kd * (error - self.last_error) / dt

        # Calculate output
        output = p_term + i_term + d_term
        output = np.clip(output, -self.output_limit, self.output_limit)

        # Update state
        self.last_error = error
        self.last_time = current_time

        return output

    def reset(self):
        """Reset PID controller state"""
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()


class FlightController:
    """Core flight controller with stabilization"""

    def __init__(self):
        # PID controllers for attitude control
        self.roll_pid = PIDController(kp=2.5, ki=0.1, kd=0.8)
        self.pitch_pid = PIDController(kp=2.5, ki=0.1, kd=0.8)
        self.yaw_pid = PIDController(kp=3.0, ki=0.05, kd=0.5)
        self.altitude_pid = PIDController(kp=5.0, ki=0.5, kd=2.0)

        # Position PIDs for autonomous flight
        self.position_x_pid = PIDController(kp=1.0, ki=0.1, kd=0.5)
        self.position_y_pid = PIDController(kp=1.0, ki=0.1, kd=0.5)

    def stabilize(self, control: ControlInputs, sensor: SensorData) -> MotorOutputs:
        """Stabilize drone using sensor feedback"""

        # Convert control inputs to target attitude
        target_roll = control.roll * 0.45  # max 45 degrees
        target_pitch = control.pitch * 0.45
        target_yaw_rate = control.yaw * 2.0  # degrees per second

        # Calculate PID corrections
        roll_correction = self.roll_pid.update(target_roll, sensor.attitude.roll)
        pitch_correction = self.pitch_pid.update(target_pitch, sensor.attitude.pitch)
        yaw_correction = self.yaw_pid.update(target_yaw_rate, 0)  # yaw rate control

        # Mix controls to motor outputs (quadcopter X configuration)
        base_throttle = control.throttle

        motors = MotorOutputs(
            motor1=base_throttle - roll_correction + pitch_correction + yaw_correction,  # FR
            motor2=base_throttle + roll_correction - pitch_correction + yaw_correction,  # RL
            motor3=base_throttle + roll_correction + pitch_correction - yaw_correction,  # FL
            motor4=base_throttle - roll_correction - pitch_correction - yaw_correction   # RR
        )

        # Constrain motor outputs
        motors.motor1 = np.clip(motors.motor1, 0, 100)
        motors.motor2 = np.clip(motors.motor2, 0, 100)
        motors.motor3 = np.clip(motors.motor3, 0, 100)
        motors.motor4 = np.clip(motors.motor4, 0, 100)

        return motors

    def altitude_hold(self, target_altitude: float, control: ControlInputs,
                     sensor: SensorData) -> MotorOutputs:
        """Hold altitude using altitude sensor"""

        # Calculate altitude correction
        altitude_correction = self.altitude_pid.update(target_altitude, sensor.position.altitude)

        # Override throttle with altitude hold
        modified_control = ControlInputs(
            throttle=50 + altitude_correction,  # 50 = hover throttle baseline
            roll=control.roll,
            pitch=control.pitch,
            yaw=control.yaw
        )

        return self.stabilize(modified_control, sensor)

    def position_hold(self, target_position: Position, sensor: SensorData) -> MotorOutputs:
        """Hold position using GPS"""

        # Calculate position error
        lat_error = (target_position.latitude - sensor.position.latitude) * 111000
        lon_error = (target_position.longitude - sensor.position.longitude) * 111000

        # Convert to body frame (simplified, assumes north-aligned)
        heading_rad = np.radians(sensor.attitude.yaw)
        x_error = lat_error * np.cos(heading_rad) + lon_error * np.sin(heading_rad)
        y_error = -lat_error * np.sin(heading_rad) + lon_error * np.cos(heading_rad)

        # Calculate corrections
        pitch_cmd = self.position_x_pid.update(0, x_error)  # negative feedback
        roll_cmd = self.position_y_pid.update(0, y_error)

        # Create control inputs
        control = ControlInputs(
            throttle=50,  # hover
            roll=np.clip(roll_cmd, -30, 30),
            pitch=np.clip(pitch_cmd, -30, 30),
            yaw=0
        )

        return self.altitude_hold(target_position.altitude, control, sensor)


class AutonomousNavigator:
    """Autonomous navigation and path planning"""

    def __init__(self):
        self.waypoints: list[Position] = []
        self.current_waypoint_idx = 0
        self.waypoint_tolerance = 2.0  # meters
        self.home_position: Optional[Position] = None

    def set_home(self, position: Position):
        """Set home position for return-to-home"""
        self.home_position = Position(
            latitude=position.latitude,
            longitude=position.longitude,
            altitude=position.altitude
        )

    def add_waypoint(self, position: Position):
        """Add waypoint to mission"""
        self.waypoints.append(position)

    def clear_waypoints(self):
        """Clear all waypoints"""
        self.waypoints.clear()
        self.current_waypoint_idx = 0

    def get_current_target(self) -> Optional[Position]:
        """Get current target waypoint"""
        if 0 <= self.current_waypoint_idx < len(self.waypoints):
            return self.waypoints[self.current_waypoint_idx]
        return None

    def update(self, current_position: Position) -> Tuple[Optional[Position], bool]:
        """
        Update navigation state
        Returns: (target_position, mission_complete)
        """
        if not self.waypoints or self.current_waypoint_idx >= len(self.waypoints):
            return None, True

        target = self.waypoints[self.current_waypoint_idx]
        distance = current_position.distance_to(target)

        # Check if waypoint reached
        if distance < self.waypoint_tolerance:
            self.current_waypoint_idx += 1
            if self.current_waypoint_idx >= len(self.waypoints):
                return None, True
            return self.waypoints[self.current_waypoint_idx], False

        return target, False


class DroneController:
    """Main drone controller managing all subsystems"""

    def __init__(self):
        self.state = DroneState.IDLE
        self.flight_mode = FlightMode.MANUAL

        self.flight_controller = FlightController()
        self.navigator = AutonomousNavigator()

        self.sensor_data = SensorData(
            position=Position(),
            attitude=Attitude(),
            velocity=Velocity()
        )

        self.manual_inputs = ControlInputs()
        self.motor_outputs = MotorOutputs()

        self.target_altitude = 0.0
        self.is_armed = False

        # Safety thresholds
        self.min_battery_voltage = 10.5
        self.max_altitude = 120.0  # meters (400 feet)
        self.geofence_radius = 500.0  # meters

    def arm(self) -> bool:
        """Arm the drone"""
        if not self._pre_arm_checks():
            print("Pre-arm checks failed!")
            return False

        self.is_armed = True
        self.state = DroneState.ARMED
        print("Drone ARMED")
        return True

    def disarm(self):
        """Disarm the drone"""
        self.is_armed = False
        self.state = DroneState.IDLE
        self.motor_outputs = MotorOutputs()
        print("Drone DISARMED")

    def _pre_arm_checks(self) -> bool:
        """Perform pre-arm safety checks"""
        checks = []

        # Battery check
        battery_ok = self.sensor_data.battery_voltage > self.min_battery_voltage
        checks.append(("Battery voltage", battery_ok))

        # GPS check for autonomous modes
        if self.flight_mode in [FlightMode.AUTONOMOUS, FlightMode.POSITION_HOLD]:
            gps_ok = self.sensor_data.gps_fix and self.sensor_data.num_satellites >= 6
            checks.append(("GPS fix", gps_ok))

        # Sensor check
        sensors_ok = True  # Would check actual sensor health
        checks.append(("Sensors", sensors_ok))

        # Print results
        for check_name, result in checks:
            status = "OK" if result else "FAIL"
            print(f"  {check_name}: {status}")

        return all(result for _, result in checks)

    def set_flight_mode(self, mode: FlightMode) -> bool:
        """Change flight mode"""
        if mode == self.flight_mode:
            return True

        # Check if mode is available
        if mode in [FlightMode.AUTONOMOUS, FlightMode.POSITION_HOLD, FlightMode.RETURN_TO_HOME]:
            if not self.sensor_data.gps_fix:
                print(f"Cannot switch to {mode.value}: No GPS fix")
                return False

        # Set home position if switching to autonomous mode
        if mode == FlightMode.AUTONOMOUS and not self.navigator.home_position:
            self.navigator.set_home(self.sensor_data.position)

        self.flight_mode = mode
        print(f"Flight mode changed to: {mode.value}")
        return True

    def set_manual_input(self, throttle: float, roll: float, pitch: float, yaw: float):
        """Set manual control inputs"""
        self.manual_inputs = ControlInputs(
            throttle=np.clip(throttle, 0, 100),
            roll=np.clip(roll, -100, 100),
            pitch=np.clip(pitch, -100, 100),
            yaw=np.clip(yaw, -100, 100)
        )

    def update_sensors(self, sensor_data: SensorData):
        """Update sensor readings"""
        self.sensor_data = sensor_data

    def emergency_stop(self):
        """Emergency stop - kill motors"""
        self.state = DroneState.EMERGENCY
        self.motor_outputs = MotorOutputs()
        self.is_armed = False
        print("EMERGENCY STOP ACTIVATED!")

    def _check_safety(self) -> bool:
        """Check safety constraints"""
        # Battery check
        if self.sensor_data.battery_voltage < self.min_battery_voltage:
            print("WARNING: Low battery! Initiating emergency landing")
            self.set_flight_mode(FlightMode.LAND)
            return False

        # Altitude check
        if self.sensor_data.position.altitude > self.max_altitude:
            print("WARNING: Maximum altitude exceeded!")
            return False

        # Geofence check (if home is set)
        if self.navigator.home_position:
            distance = self.sensor_data.position.distance_to(self.navigator.home_position)
            if distance > self.geofence_radius:
                print("WARNING: Geofence breach! Returning to home")
                self.set_flight_mode(FlightMode.RETURN_TO_HOME)
                return False

        return True

    def update(self, dt: float) -> MotorOutputs:
        """
        Main update loop - runs at high frequency (e.g., 100Hz)
        dt: time step in seconds
        """
        # Safety checks
        if not self._check_safety():
            if self.state == DroneState.EMERGENCY:
                return MotorOutputs()

        # If not armed, motors off
        if not self.is_armed:
            return MotorOutputs()

        # Update state
        if self.state == DroneState.ARMED and self.manual_inputs.throttle > 10:
            self.state = DroneState.FLYING

        # Flight mode logic
        if self.flight_mode == FlightMode.MANUAL:
            # Direct manual control (no stabilization)
            self.motor_outputs = self._manual_control()

        elif self.flight_mode == FlightMode.STABILIZE:
            # Stabilized flight
            self.motor_outputs = self.flight_controller.stabilize(
                self.manual_inputs,
                self.sensor_data
            )

        elif self.flight_mode == FlightMode.ALTITUDE_HOLD:
            # Hold altitude
            if self.state == DroneState.ARMED:
                self.target_altitude = self.sensor_data.position.altitude
            self.motor_outputs = self.flight_controller.altitude_hold(
                self.target_altitude,
                self.manual_inputs,
                self.sensor_data
            )

        elif self.flight_mode == FlightMode.POSITION_HOLD:
            # Hold position
            target = Position(
                latitude=self.sensor_data.position.latitude,
                longitude=self.sensor_data.position.longitude,
                altitude=self.target_altitude
            )
            self.motor_outputs = self.flight_controller.position_hold(
                target,
                self.sensor_data
            )

        elif self.flight_mode == FlightMode.AUTONOMOUS:
            # Autonomous waypoint navigation
            target, mission_complete = self.navigator.update(self.sensor_data.position)

            if mission_complete:
                print("Mission complete - switching to position hold")
                self.set_flight_mode(FlightMode.POSITION_HOLD)
            elif target:
                self.motor_outputs = self.flight_controller.position_hold(
                    target,
                    self.sensor_data
                )

        elif self.flight_mode == FlightMode.RETURN_TO_HOME:
            # Return to home position
            if self.navigator.home_position:
                self.motor_outputs = self.flight_controller.position_hold(
                    self.navigator.home_position,
                    self.sensor_data
                )

                # Check if home reached
                distance = self.sensor_data.position.distance_to(self.navigator.home_position)
                if distance < 2.0:
                    print("Home reached - initiating landing")
                    self.set_flight_mode(FlightMode.LAND)

        elif self.flight_mode == FlightMode.LAND:
            # Autonomous landing
            self.motor_outputs = self._auto_land()

        return self.motor_outputs

    def _manual_control(self) -> MotorOutputs:
        """Direct manual control without stabilization"""
        return MotorOutputs(
            motor1=self.manual_inputs.throttle,
            motor2=self.manual_inputs.throttle,
            motor3=self.manual_inputs.throttle,
            motor4=self.manual_inputs.throttle
        )

    def _auto_land(self) -> MotorOutputs:
        """Autonomous landing sequence"""
        # Slowly descend
        target_altitude = max(0, self.sensor_data.position.altitude - 0.5)

        control = ControlInputs(throttle=30, roll=0, pitch=0, yaw=0)
        motors = self.flight_controller.altitude_hold(
            target_altitude,
            control,
            self.sensor_data
        )

        # Disarm when on ground
        if self.sensor_data.position.altitude < 0.3:
            self.disarm()
            print("Landing complete")

        return motors

    def get_status(self) -> dict:
        """Get current drone status"""
        return {
            "state": self.state.value,
            "flight_mode": self.flight_mode.value,
            "is_armed": self.is_armed,
            "position": {
                "lat": self.sensor_data.position.latitude,
                "lon": self.sensor_data.position.longitude,
                "alt": self.sensor_data.position.altitude
            },
            "attitude": {
                "roll": self.sensor_data.attitude.roll,
                "pitch": self.sensor_data.attitude.pitch,
                "yaw": self.sensor_data.attitude.yaw
            },
            "battery": {
                "voltage": self.sensor_data.battery_voltage,
                "percentage": self.sensor_data.battery_percentage
            },
            "gps": {
                "fix": self.sensor_data.gps_fix,
                "satellites": self.sensor_data.num_satellites
            }
        }
