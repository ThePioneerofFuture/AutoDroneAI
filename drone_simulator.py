"""
Drone Simulator - Simulates drone physics and sensor readings
"""

import numpy as np
from drone_controller import (
    DroneController, SensorData, Position, Attitude, Velocity,
    FlightMode, MotorOutputs
)
import time


class DroneSimulator:
    """Simulates drone physics and environment"""

    def __init__(self, initial_position: Position = None):
        # Physical properties
        self.mass = 1.5  # kg
        self.drag_coefficient = 0.1
        self.gravity = 9.81  # m/s^2

        # State
        if initial_position:
            self.position = initial_position
        else:
            self.position = Position(latitude=32.59050, longitude=-85.51156, altitude=0.0)

        self.velocity = Velocity(vx=0, vy=0, vz=0)
        self.attitude = Attitude(roll=0, pitch=0, yaw=0)
        self.angular_velocity = np.array([0.0, 0.0, 0.0])  # rad/s [roll, pitch, yaw]

        # Battery simulation
        self.battery_voltage = 12.6
        self.battery_capacity = 5000  # mAh
        self.battery_remaining = 5000  # mAh

        # GPS simulation
        self.gps_fix = True
        self.num_satellites = 12

        # Environmental factors
        self.wind = np.array([0.0, 0.0, 0.0])  # m/s [north, east, down]

    def update(self, motor_outputs: MotorOutputs, dt: float):
        """Update simulation physics"""

        # Calculate total thrust from motors (simplified)
        avg_motor = (motor_outputs.motor1 + motor_outputs.motor2 +
                    motor_outputs.motor3 + motor_outputs.motor4) / 4.0

        thrust = (avg_motor / 100.0) * self.mass * self.gravity * 2.0  # max 2G

        # Calculate roll/pitch moments from differential thrust
        roll_moment = (motor_outputs.motor1 + motor_outputs.motor4 -
                      motor_outputs.motor2 - motor_outputs.motor3) / 100.0
        pitch_moment = (motor_outputs.motor1 + motor_outputs.motor3 -
                       motor_outputs.motor2 - motor_outputs.motor4) / 100.0
        yaw_moment = (motor_outputs.motor1 + motor_outputs.motor2 -
                     motor_outputs.motor3 - motor_outputs.motor4) / 100.0

        # Update angular velocities
        self.angular_velocity[0] += roll_moment * dt * 10  # roll
        self.angular_velocity[1] += pitch_moment * dt * 10  # pitch
        self.angular_velocity[2] += yaw_moment * dt * 5    # yaw

        # Apply damping
        self.angular_velocity *= 0.95

        # Update attitude
        self.attitude.roll += np.degrees(self.angular_velocity[0] * dt)
        self.attitude.pitch += np.degrees(self.angular_velocity[1] * dt)
        self.attitude.yaw += np.degrees(self.angular_velocity[2] * dt)

        # Constrain attitude
        self.attitude.roll = np.clip(self.attitude.roll, -45, 45)
        self.attitude.pitch = np.clip(self.attitude.pitch, -45, 45)
        self.attitude.yaw = self.attitude.yaw % 360

        # Calculate acceleration in body frame
        roll_rad = np.radians(self.attitude.roll)
        pitch_rad = np.radians(self.attitude.pitch)

        # Vertical acceleration
        az = (thrust / self.mass) * np.cos(roll_rad) * np.cos(pitch_rad) - self.gravity

        # Horizontal accelerations due to tilt
        ax = (thrust / self.mass) * np.sin(pitch_rad)
        ay = -(thrust / self.mass) * np.sin(roll_rad) * np.cos(pitch_rad)

        # Update velocities
        self.velocity.vx += ax * dt
        self.velocity.vy += ay * dt
        self.velocity.vz += az * dt

        # Apply drag
        drag_factor = 1.0 - self.drag_coefficient * dt
        self.velocity.vx *= drag_factor
        self.velocity.vy *= drag_factor
        self.velocity.vz *= drag_factor

        # Update position
        self.position.altitude += self.velocity.vz * dt

        # Ground collision
        if self.position.altitude < 0:
            self.position.altitude = 0
            self.velocity.vz = 0
            self.velocity.vx *= 0.5
            self.velocity.vy *= 0.5

        # Update GPS position (simplified)
        meters_to_degrees_lat = 1.0 / 111000.0
        meters_to_degrees_lon = 1.0 / (111000.0 * np.cos(np.radians(self.position.latitude)))

        self.position.latitude += self.velocity.vx * dt * meters_to_degrees_lat
        self.position.longitude += self.velocity.vy * dt * meters_to_degrees_lon

        # Battery drain (simplified)
        current_draw = avg_motor * 0.1  # Amps (simplified)
        self.battery_remaining -= current_draw * (dt / 3600.0) * 1000.0  # mAh
        self.battery_remaining = max(0, self.battery_remaining)

        battery_percent = (self.battery_remaining / self.battery_capacity) * 100.0
        self.battery_voltage = 10.0 + (battery_percent / 100.0) * 2.6

    def get_sensor_data(self) -> SensorData:
        """Get current sensor readings with realistic noise"""

        # Add sensor noise
        position_noise = Position(
            latitude=self.position.latitude + np.random.normal(0, 0.000001),
            longitude=self.position.longitude + np.random.normal(0, 0.000001),
            altitude=self.position.altitude + np.random.normal(0, 0.1)
        )

        attitude_noise = Attitude(
            roll=self.attitude.roll + np.random.normal(0, 0.5),
            pitch=self.attitude.pitch + np.random.normal(0, 0.5),
            yaw=self.attitude.yaw + np.random.normal(0, 1.0)
        )

        velocity_noise = Velocity(
            vx=self.velocity.vx + np.random.normal(0, 0.1),
            vy=self.velocity.vy + np.random.normal(0, 0.1),
            vz=self.velocity.vz + np.random.normal(0, 0.1)
        )

        return SensorData(
            position=position_noise,
            attitude=attitude_noise,
            velocity=velocity_noise,
            battery_voltage=self.battery_voltage,
            battery_percentage=(self.battery_remaining / self.battery_capacity) * 100.0,
            gps_fix=self.gps_fix,
            num_satellites=self.num_satellites
        )


def run_manual_flight_demo():
    """Demo: Manual flight with stabilization"""
    print("\n" + "="*60)
    print("DEMO 1: Manual Flight with Stabilization")
    print("="*60)

    # Initialize
    drone = DroneController()
    sim = DroneSimulator()

    # Set initial sensor data
    drone.update_sensors(sim.get_sensor_data())

    # Set to stabilize mode
    drone.set_flight_mode(FlightMode.STABILIZE)

    # Arm the drone
    if not drone.arm():
        return

    print("\nTaking off...")
    # Takeoff
    for i in range(100):
        drone.set_manual_input(throttle=70, roll=0, pitch=0, yaw=0)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if i % 20 == 0:
            status = drone.get_status()
            print(f"Altitude: {status['position']['alt']:.2f}m")

    print("\nHovering and maneuvering...")
    # Hover and maneuver
    for i in range(200):
        # Gentle roll and pitch inputs
        roll = 20 * np.sin(i * 0.05)
        pitch = 15 * np.cos(i * 0.03)

        drone.set_manual_input(throttle=50, roll=roll, pitch=pitch, yaw=10)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if i % 40 == 0:
            status = drone.get_status()
            print(f"Alt: {status['position']['alt']:.2f}m | "
                  f"Roll: {status['attitude']['roll']:.1f}° | "
                  f"Pitch: {status['attitude']['pitch']:.1f}°")

    print("\nLanding...")
    # Land
    for i in range(100):
        drone.set_manual_input(throttle=30, roll=0, pitch=0, yaw=0)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if i % 20 == 0:
            status = drone.get_status()
            print(f"Altitude: {status['position']['alt']:.2f}m")

    drone.disarm()
    print("\nManual flight demo complete!")


def run_autonomous_mission_demo():
    """Demo: Autonomous waypoint mission"""
    print("\n" + "="*60)
    print("DEMO 2: Autonomous Waypoint Mission")
    print("="*60)

    # Initialize
    drone = DroneController()
    sim = DroneSimulator(Position(latitude=32.59046, longitude=-85.51156, altitude=0))

    # Set initial sensor data
    drone.update_sensors(sim.get_sensor_data())

    # Define mission waypoints
    waypoints = [
        Position(latitude=32.59046, longitude=-85.51156, altitude=10.0),  # Takeoff
        Position(latitude=32.59046, longitude=-85.51156, altitude=15.0),  # North
        Position(latitude=32.59046, longitude=-85.51156, altitude=15.0),  # East
        Position(latitude=32.59046, longitude=-85.51156, altitude=15.0),  # South
        Position(latitude=32.59046, longitude=-85.51156, altitude=10.0),  # West (back)
    ]

    for wp in waypoints:
        drone.navigator.add_waypoint(wp)

    print(f"Mission planned with {len(waypoints)} waypoints")

    # Set autonomous mode
    drone.set_flight_mode(FlightMode.AUTONOMOUS)

    # Arm
    if not drone.arm():
        return

    print("\nExecuting autonomous mission...")

    # Run mission
    mission_time = 0
    last_waypoint = -1

    for step in range(2000):  # 20 seconds max
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        mission_time += 0.01

        # Check waypoint progress
        if drone.navigator.current_waypoint_idx != last_waypoint:
            last_waypoint = drone.navigator.current_waypoint_idx
            if last_waypoint < len(waypoints):
                wp = waypoints[last_waypoint]
                print(f"\nWaypoint {last_waypoint + 1}/{len(waypoints)}: "
                      f"({wp.latitude:.6f}, {wp.longitude:.6f}, {wp.altitude:.1f}m)")

        # Status updates
        if step % 50 == 0:
            status = drone.get_status()
            print(f"  T={mission_time:.1f}s | "
                  f"Pos: ({status['position']['lat']:.6f}, "
                  f"{status['position']['lon']:.6f}, "
                  f"{status['position']['alt']:.1f}m) | "
                  f"Mode: {status['flight_mode']}")

        # Check if mission complete
        if drone.flight_mode == FlightMode.POSITION_HOLD:
            print("\nMission complete!")
            break

    # Land
    print("\nInitiating landing...")
    drone.set_flight_mode(FlightMode.LAND)

    for step in range(300):
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if not drone.is_armed:
            break

    print("Autonomous mission demo complete!")


def run_altitude_hold_demo():
    """Demo: Altitude hold mode"""
    print("\n" + "="*60)
    print("DEMO 3: Altitude Hold Mode")
    print("="*60)

    drone = DroneController()
    sim = DroneSimulator()

    drone.update_sensors(sim.get_sensor_data())
    drone.set_flight_mode(FlightMode.ALTITUDE_HOLD)

    if not drone.arm():
        return

    print("\nTaking off to 10m...")
    # Takeoff
    for i in range(150):
        drone.set_manual_input(throttle=70, roll=0, pitch=0, yaw=0)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if sim.position.altitude >= 10.0:
            break

    drone.target_altitude = sim.position.altitude
    print(f"Holding altitude at {drone.target_altitude:.2f}m")

    # Hold altitude while maneuvering
    print("\nManeuvering while holding altitude...")
    for i in range(300):
        roll = 30 * np.sin(i * 0.03)
        pitch = 20 * np.cos(i * 0.04)

        drone.set_manual_input(throttle=50, roll=roll, pitch=pitch, yaw=5)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if i % 60 == 0:
            status = drone.get_status()
            print(f"Alt: {status['position']['alt']:.2f}m (target: {drone.target_altitude:.2f}m) | "
                  f"Roll: {status['attitude']['roll']:.1f}° | "
                  f"Pitch: {status['attitude']['pitch']:.1f}°")

    drone.set_flight_mode(FlightMode.LAND)

    for step in range(200):
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if not drone.is_armed:
            break

    print("Altitude hold demo complete!")


def run_return_to_home_demo():
    """Demo: Return to home failsafe"""
    print("\n" + "="*60)
    print("DEMO 4: Return to Home Failsafe")
    print("="*60)

    drone = DroneController()
    sim = DroneSimulator(Position(latitude=37.7749, longitude=-122.4194, altitude=0))

    drone.update_sensors(sim.get_sensor_data())
    drone.set_flight_mode(FlightMode.STABILIZE)

    if not drone.arm():
        return

    # Set home position
    drone.navigator.set_home(sim.position)
    home = drone.navigator.home_position
    print(f"Home set at: ({home.latitude:.6f}, {home.longitude:.6f})")

    # Takeoff and fly away
    print("\nTaking off and flying away from home...")
    for i in range(200):
        drone.set_manual_input(throttle=60, roll=30, pitch=30, yaw=0)
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

    status = drone.get_status()
    print(f"Current position: ({status['position']['lat']:.6f}, "
          f"{status['position']['lon']:.6f}, {status['position']['alt']:.1f}m)")

    # Trigger return to home
    print("\nTriggering RETURN TO HOME...")
    drone.set_flight_mode(FlightMode.RETURN_TO_HOME)

    for step in range(1000):
        motors = drone.update(dt=0.01)
        sim.update(motors, dt=0.01)
        drone.update_sensors(sim.get_sensor_data())

        if step % 100 == 0:
            status = drone.get_status()
            distance = sim.position.distance_to(home)
            print(f"Distance to home: {distance:.2f}m | Mode: {status['flight_mode']}")

        if drone.flight_mode == FlightMode.LAND or not drone.is_armed:
            break

    print("Return to home demo complete!")


if __name__ == "__main__":
    print("\n" + "="*60)
    print("AUTONOMOUS/PILOTED DRONE SIMULATION")
    print("="*60)

    # Run all demos
    run_manual_flight_demo()
    time.sleep(1)

    run_altitude_hold_demo()
    time.sleep(1)

    run_autonomous_mission_demo()
    time.sleep(1)

    run_return_to_home_demo()

    print("\n" + "="*60)
    print("All demos completed!")
    print("="*60)