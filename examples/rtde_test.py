# Must run before anything else is imported: makes threading, socket and time cooperative
# with eventlet. Without it, the robot thread's blocking RTDE calls and its sio.emit() calls
# from another OS thread freeze the Socket.IO server until a trajectory finishes.
import eventlet
eventlet.monkey_patch()

import sys
import logging
from pathlib import Path
import time
import threading
import socket
import os
import requests
import json
import psycopg2
from psycopg2 import sql
from datetime import datetime, timezone


import socketio

sys.path.append(str(Path(__file__).resolve().parent.parent))  # finds the rtde package from any folder

import rtde.rtde as rtde
import rtde.rtde_config as rtde_config

# === Configuration ===
ROBOT_HOST = "192.168.68.107"  # URSim VM (bridged on Wi-Fi)
ROBOT_PORT = 30004
DASHBOARD_PORT = 29999  # UR Dashboard Server port
CONFIG_FILENAME = str(Path(__file__).resolve().parent / "control_loop_configuration.xml")
LOG_INTERVAL = 2  # seconds
SOCKETIO_PORT = 5000
GO_DELAY_CYCLES = 3  # RTDE cycles (8 ms each) between writing a pose and starting the move
SOCKETIO_HOST = "0.0.0.0"
COBOT_REFERENCE = "UR-test"  # Update with your cobot reference

# PostgreSQL connection settings
POSTGRES_HOST = "127.0.0.1"
POSTGRES_PORT = 5432
POSTGRES_USER = "postgres"
POSTGRES_PASSWORD = "1234"
POSTGRES_DATABASE = "cobot_control_database"

# Set up Socket.IO server
sio = socketio.Server(
    cors_allowed_origins="*",
    ping_timeout=60,
    ping_interval=25,
    async_mode='eventlet'
)

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("UR_RTDE")

app = socketio.WSGIApp(sio)

# Global counter for produced pieces
produced_pieces = 0

# --- Dashboard Server Client ---
class DashboardClient:
    def __init__(self, host, port=29999):
        self.host = host
        self.port = port
        self.socket = None
        self.is_connected = False
        
    def connect(self):
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.settimeout(2)  # 2 second timeout
            self.socket.connect((self.host, self.port))
            self.is_connected = True
            welcome_msg = self.socket.recv(1024).decode('utf-8').strip()
            logger.info(f"Dashboard server connected: {welcome_msg}")
            return True
        except Exception as e:
            logger.error(f"Failed to connect to dashboard server: {e}")
            self.is_connected = False
            return False
            
    def disconnect(self):
        if self.socket:
            self.socket.close()
        self.is_connected = False
        
    def send_command(self, command):
        if not self.is_connected:
            if not self.connect():
                return "Dashboard connection failed"
        
        try:
            full_command = command + "\n"
            self.socket.sendall(full_command.encode('utf-8'))
            response = self.socket.recv(1024).decode('utf-8').strip()
            logger.info(f"Dashboard command '{command}' response: {response}")
            return response
        except Exception as e:
            logger.error(f"Dashboard command '{command}' failed: {e}")
            self.is_connected = False
            return f"Error: {str(e)}"
    
    def load_program(self, program_name):
        return self.send_command(f"load {program_name}")
        
    def play(self):
        return self.send_command("play")
        
    def stop(self):
        return self.send_command("stop")
        
    def pause(self):
        return self.send_command("pause")
        
    def power_on(self):
        return self.send_command("power on")
        
    def power_off(self):
        return self.send_command("power off")
        
    def release_brake(self):
        return self.send_command("brake release")
        
    def close_safety_popup(self):
        return self.send_command("close safety popup")
        
    def unlock_protective_stop(self):
        return self.send_command("unlock protective stop")
        
    def get_loaded_program(self):
        return self.send_command("get loaded program")
        
    def get_robot_mode(self):
        return self.send_command("robotmode")

# --- Setpoint helpers ---
def setp_to_list(sp):
    return [getattr(sp, f"input_double_register_{i}") for i in range(6)]

def list_to_setp(sp, values):
    for i in range(6):
        setattr(sp, f"input_double_register_{i}", values[i])
    return sp

# --- KPI Database Functions ---
def save_kpi_to_database(start_time, end_time, duration):
    """
    Save KPI data directly to the PostgreSQL database
    """
    global produced_pieces

    try:
        # Use datetime (with timezone) for proper timestamp handling
        start_date = datetime.fromtimestamp(start_time, tz=timezone.utc)
        end_date = datetime.fromtimestamp(end_time, tz=timezone.utc)
        spraying_time = float(duration) if duration is not None else None

        insert_query = sql.SQL("""
            INSERT INTO kpi (
                "cobotReference", "startDate", "endDate", "sprayingTime", "createdAt"
            ) VALUES (%s, %s, %s, %s, NOW())
        """)

        values = (
            COBOT_REFERENCE,
            start_date,
            end_date,
            spraying_time
        )

        conn = psycopg2.connect(
            host=POSTGRES_HOST,
            port=POSTGRES_PORT,
            user=POSTGRES_USER,
            password=POSTGRES_PASSWORD,
            dbname=POSTGRES_DATABASE
        )
        conn.autocommit = True
        cur = conn.cursor()
        cur.execute(insert_query, values)
        cur.close()
        conn.close()
        logger.info(f"KPI data saved to PostgreSQL: {values}")
        return True

    except Exception as e:
        logger.error(f"Error saving KPI data to PostgreSQL: {str(e)}")
        return False
# Global setpoint storage
setpoints = []

# Robot control thread
class RobotThread(threading.Thread):
    def __init__(self, start_time):
        super().__init__()
        self.running = False
        self.paused = False
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()  # Start unpaused
        self.dashboard = DashboardClient(ROBOT_HOST)
        self.setpoints = []
        self.trajectory_start_time = start_time
        self.trajectory_end_time = None
        self.manual_start_time = start_time  # Store the button press time

    def set_setpoints(self, points):
        self.setpoints = points

    def stop(self):
        self.running = False
        self._stop_event.set()

    def pause(self):
        self.paused = True
        self._pause_event.clear()
        # Pause the program on the robot too, so it doesn't sit waiting on registers
        # while the control loop below only keeps the RTDE link alive.
        self.dashboard.pause()
        logger.info("Robot thread paused")
        sio.emit("robot_status", {"status": "paused"})

    def resume(self):
        self.paused = False
        self._pause_event.set()
        self.dashboard.play()
        logger.info("Robot thread resumed")
        sio.emit("robot_status", {"status": "running"})

    def run(self):
        global setpoints, produced_pieces
        logger.info("Robot thread started.")
        
        # Connect to dashboard server
        dashboard_connected = self.dashboard.connect()
        if dashboard_connected:
            sio.emit("dashboard_connected", {"status": "connected"})
        else:
            sio.emit("dashboard_error", {"message": "Failed to connect to Dashboard Server"})
        
        # Check configuration file
        if not Path(CONFIG_FILENAME).exists():
            logger.error(f"Config file not found: {CONFIG_FILENAME}")
            sio.emit("robot_error", {"message": "Config file not found"})
            return

        # Load RTDE configuration
        conf = rtde_config.ConfigFile(CONFIG_FILENAME)
        state_names, state_types = conf.get_recipe("state")
        setp_names, setp_types = conf.get_recipe("setp")
        watchdog_names, watchdog_types = conf.get_recipe("watchdog")

        # Connect to the robot
        con = rtde.RTDE(ROBOT_HOST, ROBOT_PORT)
        try:
            con.connect()
        except Exception as e:
            logger.error(f"Failed to connect to robot at {ROBOT_HOST}:{ROBOT_PORT}: {e}")
            sio.emit("robot_error", {"message": f"Failed to connect: {e}"})
            return

        # Get robot controller version
        controller_version = con.get_controller_version()
        logger.info(f"Connected to controller version: {controller_version}")

        # Setup RTDE
        if not con.send_output_setup(state_names, state_types):
            logger.error("Unable to setup RTDE output")
            sio.emit("robot_error", {"message": "Unable to setup RTDE output"})
            return
        
        setp = con.send_input_setup(setp_names, setp_types)
        watchdog = con.send_input_setup(watchdog_names, watchdog_types)

        # Setup initial setpoint
        setpoint_idx = 0
        active_setpoints = self.setpoints if self.setpoints else setpoints
        if not active_setpoints:
            sio.emit("robot_error", {"message": "No setpoints provided"})
            return

        list_to_setp(setp, active_setpoints[setpoint_idx])
        watchdog.input_int_register_0 = 0

        # Start RTDE synchronization
        if not con.send_start():
            logger.error("Unable to start RTDE synchronization")
            sio.emit("robot_error", {"message": "Unable to start RTDE synchronization"})
            return
        logger.info("RTDE synchronization started")

        # Emit trajectory start with manual start time
        sio.emit("trajectory_start", {
            "start_time": self.manual_start_time
        })

        # Start robot if dashboard is connected
        if dashboard_connected:
            self.dashboard.play()
            sio.emit("robot_status", {"status": "running"})

        last_log_time = 0
        self.running = True
        move_completed = True
        go_countdown = None  # cycles left before raising "go" for a freshly written pose

        try:
            while not self._stop_event.is_set():
                if not self.running:
                    logger.info("Robot thread stopped.")
                    break
                # Receive robot state (also while paused: if we stop reading and writing,
                # the controller drops the RTDE client and raises C207A0
                # "Fieldbus input disconnected").
                state = con.receive()
                if state is None:
                    logger.warning("No state received. Exiting loop.")
                    sio.emit("robot_error", {"message": "No state received"})
                    break

                if not self._pause_event.is_set():
                    con.send(watchdog)  # keep the input registers fed, hold the handshake
                    continue

                # Safety mode handling
                if hasattr(state, "safety_mode"):
                    # UR robots: 1=normal, 2=reduce, 3=protective stop, 4=system emergency stop, etc.
                    if getattr(state, "safety_mode", 0) in [3, 4]:
                        logger.error("Protective Stop or Emergency Stop detected! Attempting recovery...")
                        sio.emit("robot_error", {
                            "message": "Protective Stop or Emergency Stop detected! Attempting recovery...",
                            "code": "PROTECTIVE_STOP"
                        })
                        self.dashboard.unlock_protective_stop()
                        self.dashboard.play()
                        time.sleep(1)
                        continue

                # Log robot state periodically
                now = time.time()
                if now - last_log_time >= LOG_INTERVAL:
                    try:
                        data = {
                            "timestamp": getattr(state, 'timestamp', 0),
                            "robot_mode": getattr(state, 'robot_mode', "?"),
                            "safety_mode": getattr(state, 'safety_mode', "?"),
                            "actual_q": getattr(state, 'actual_q', "?"),
                            "actual_TCP_pose": getattr(state, 'actual_TCP_pose', "?"),
                            "actual_TCP_speed": getattr(state, 'actual_TCP_speed', "?"),
                            "actual_TCP_force": getattr(state, 'actual_TCP_force', "?"),
                            "speed_scaling": getattr(state, 'speed_scaling', 0),
                            "runtime_state": getattr(state, 'runtime_state', "?"),
                            "robot_status_bits": getattr(state, 'robot_status_bits', 0),
                            "safety_status_bits": getattr(state, 'safety_status_bits', 0)
                        }
                        sio.emit("robot_state", data)
                        logger.info(f"Robot State: {data}")
                    except Exception as e:
                        logger.warning(f"Could not log all state fields: {e}")
                    last_log_time = now

                # --- Setpoint handshake with rtde_control_loop.urp ---
                # Program: output_int_register_0 = 1 -> ready for a point; it runs MoveL when
                # input_int_register_0 (watchdog) = 1, then sets output 0 -> move done.
                # The program copies the pose registers into `setp` in a separate thread, so the
                # pose must be written a few cycles BEFORE raising "go"; sending both together
                # made every MoveL use the previous pose (last waypoint never executed).
                if hasattr(state, "output_int_register_0"):
                    robot_ready = getattr(state, "output_int_register_0", 0) == 1
                    if go_countdown is not None:
                        go_countdown -= 1
                        if go_countdown <= 0:
                            go_countdown = None
                            move_completed = False
                            watchdog.input_int_register_0 = 1
                    elif move_completed and robot_ready:
                        if setpoint_idx >= len(active_setpoints):
                            # Record end time when trajectory is complete
                            self.trajectory_end_time = time.time()
                        
                            # Calculate duration
                            duration = self.trajectory_end_time - self.manual_start_time
                        
                            # Increment produced pieces count
                            global produced_pieces
                            produced_pieces += 1
                        
                            # Save KPI to database
                            kpi_saved = save_kpi_to_database(
                                self.manual_start_time, 
                                self.trajectory_end_time, 
                                duration
                            )
                        
                            # Send trajectory completion event with timing data and produced pieces
                            sio.emit("trajectory_end", {
                                "start_time": self.manual_start_time,
                                "end_time": self.trajectory_end_time,
                                "duration": duration,
                                "produced_pieces": produced_pieces,
                                "kpi_saved": kpi_saved
                            })
                        
                            logger.info(f"Trajectory completed. End Time: {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.trajectory_end_time))}, Duration: {duration:.2f}s, Produced Pieces: {produced_pieces}, KPI Saved: {kpi_saved}")
                            break
                        new_setp = active_setpoints[setpoint_idx]
                        list_to_setp(setp, new_setp)
                        con.send(setp)
                        logger.info(f"Waypoint {setpoint_idx + 1}/{len(active_setpoints)} = {new_setp}")
                        setpoint_idx += 1
                        go_countdown = GO_DELAY_CYCLES
                    elif not move_completed and not robot_ready:
                        logger.info(f"Reached waypoint {setpoint_idx}/{len(active_setpoints)}")
                        move_completed = True
                        watchdog.input_int_register_0 = 0

                    con.send(watchdog)

        except Exception as e:
            logger.error(f"Robot loop error: {e}")
            sio.emit("robot_error", {"message": str(e)})

        finally:
            # Stop the robot program BEFORE dropping RTDE. The program reads RTDE input
            # registers; if it is still running when this client disconnects, the
            # controller raises a protective stop (C207A0 "Fieldbus input disconnected")
            # that has to be cleared by hand with "Enable Robot".
            if dashboard_connected:
                self.dashboard.stop()
                for _ in range(25):  # up to ~0.2 s, keeping the registers fed meanwhile
                    try:
                        con.send(watchdog)
                        if con.receive() is None:
                            break
                    except Exception:
                        break
            # Clean up connections
            con.send_pause()
            con.disconnect()
            if dashboard_connected:
                self.dashboard.disconnect()
            logger.info("Disconnected from robot.")
            sio.emit("robot_status", {"status": "stopped"})

# Global robot thread instance
robot_thread = None

# --- Socket.IO event handlers ---
@sio.event
def connect(sid, environ):
    logger.info(f"Client {sid} connected.")
    # Emitting here would reach the client before the connection is acknowledged,
    # which makes Socket.IO clients reject the connection. Send it just after instead.
    sio.start_background_task(send_initial_state, sid)

def send_initial_state(sid):
    sio.sleep(0.1)
    sio.emit("robot_status", {"status": "connected"}, to=sid)
    # Send current produced pieces count to new clients
    sio.emit("produced_pieces", {"count": produced_pieces}, to=sid)

@sio.event
def disconnect(sid):
    logger.info(f"Client {sid} disconnected.")

@sio.on("set_setpoints")
def on_set_setpoints(sid, data):
    global robot_thread, setpoints
    points = data.get("setpoints")
    if not points or not isinstance(points, list) or not all(isinstance(pt, list) and len(pt) == 6 for pt in points):
        sio.emit("robot_error", {"message": "Invalid setpoints format"})
        return

    setpoints = points
    if robot_thread and robot_thread.is_alive():
        robot_thread.set_setpoints(points)
        logger.info("Setpoints updated for running robot thread.")
    else:
        logger.info("Setpoints updated globally (will be used on next start).")
    sio.emit("setpoints_updated", {"count": len(points)})

@sio.on("start")
def start_robot(sid):
    global robot_thread, setpoints
    if robot_thread and robot_thread.is_alive():
        if robot_thread.paused:
            robot_thread.resume()
            sio.emit("robot_status", {"status": "running"})
        else:
            sio.emit("robot_status", {"status": "already_running"})
        return
    
    # Create and start a new robot thread with current time as start time
    start_time = time.time()
    robot_thread = RobotThread(start_time)
    robot_thread.set_setpoints(setpoints)
    robot_thread.start()
    sio.emit("robot_status", {"status": "running"})

@sio.on("pause")
def pause_robot(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive() and not robot_thread.paused:
        robot_thread.pause()
    else:
        sio.emit("robot_status", {"status": "cannot_pause"})

@sio.on("stop")
def stop_robot(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        # Record end time if trajectory was interrupted
        end_time = time.time()
        if robot_thread.manual_start_time and not robot_thread.trajectory_end_time:
            duration = end_time - robot_thread.manual_start_time
            
            # Save KPI for interrupted trajectory
            kpi_saved = save_kpi_to_database(
                robot_thread.manual_start_time, 
                end_time, 
                duration
            )
            
            sio.emit("trajectory_stopped", {
                "start_time": robot_thread.manual_start_time,
                "end_time": end_time,
                "duration": duration,
                "kpi_saved": kpi_saved
            })
        
        robot_thread.stop()
        robot_thread.join(timeout=2)
        sio.emit("robot_status", {"status": "stopped"})
    else:
        sio.emit("robot_status", {"status": "already_stopped"})

@sio.on("get_produced_pieces")
def get_produced_pieces(sid):
    """Return the current produced pieces count"""
    global produced_pieces
    sio.emit("produced_pieces", {"count": produced_pieces}, to=sid)

@sio.on("reset_produced_pieces")
def reset_produced_pieces(sid):
    """Reset the produced pieces counter to zero"""
    global produced_pieces
    produced_pieces = 0
    sio.emit("produced_pieces", {"count": produced_pieces})
    logger.info("Produced pieces counter reset to 0")

@sio.on("power_on")
def handle_power_on(sid):
    if robot_thread and robot_thread.dashboard:
        result = robot_thread.dashboard.power_on()
        sio.emit("robot_status", {"status": "power_on", "detail": result})

@sio.on("power_off")
def handle_power_off(sid):
    if robot_thread and robot_thread.dashboard:
        result = robot_thread.dashboard.power_off()
        sio.emit("robot_status", {"status": "power_off", "detail": result})

@sio.on("brake_release")
def handle_brake_release(sid):
    if robot_thread and robot_thread.dashboard:
        result = robot_thread.dashboard.release_brake()
        sio.emit("robot_status", {"status": "brake_release", "detail": result})

@sio.on("recover_protective_stop")
def handle_recover_protective_stop(sid):
    if robot_thread and robot_thread.dashboard:
        result = robot_thread.dashboard.unlock_protective_stop()
        sio.emit("robot_status", {"status": "protective_stop_recovery", "detail": result})

# Main entry point
# --- Live pose stream for the 3D digital twin ---
# A read-only RTDE connection (outputs only, never writes registers) so it can run alongside
# the control loop. A real thread reads from the robot; a Socket.IO background task emits the
# latest sample, so emitting always happens on the eventlet hub.
POSE_STREAM_HZ = 20
latest_pose = None
latest_pose_lock = threading.Lock()


class PoseReaderThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)

    def run(self):
        global latest_pose
        names = ["actual_q", "actual_TCP_pose", "robot_mode", "safety_mode", "runtime_state"]
        types = ["VECTOR6D", "VECTOR6D", "INT32", "INT32", "UINT32"]
        while True:
            con = rtde.RTDE(ROBOT_HOST, ROBOT_PORT)
            try:
                con.connect()
                con.get_controller_version()
                if not con.send_output_setup(names, types, frequency=POSE_STREAM_HZ * 2):
                    raise RuntimeError("pose stream output setup rejected")
                if not con.send_start():
                    raise RuntimeError("pose stream could not start")
                logger.info("Pose stream connected to robot.")
                while True:
                    s = con.receive()
                    if s is None:
                        raise RuntimeError("pose stream lost connection")
                    with latest_pose_lock:
                        latest_pose = {
                            "q": list(s.actual_q),
                            "tcp": list(s.actual_TCP_pose),
                            "robot_mode": s.robot_mode,
                            "safety_mode": s.safety_mode,
                            "runtime_state": s.runtime_state,
                            "t": time.time(),
                        }
            except Exception as e:
                logger.warning(f"Pose stream unavailable ({e}); retrying in 3 s")
                with latest_pose_lock:
                    latest_pose = None
            finally:
                try:
                    con.disconnect()
                except Exception:
                    pass
            time.sleep(3)


def emit_pose_loop():
    last_sent = None
    while True:
        with latest_pose_lock:
            pose = latest_pose
        if pose is not None and pose is not last_sent:
            sio.emit("robot_pose", pose)
            last_sent = pose
        sio.sleep(1 / POSE_STREAM_HZ)


if __name__ == "__main__":
    PoseReaderThread().start()
    sio.start_background_task(emit_pose_loop)
    # Start the Socket.IO server
    logger.info(f"Starting Socket.IO server on {SOCKETIO_HOST}:{SOCKETIO_PORT}")
    eventlet.wsgi.server(eventlet.listen((SOCKETIO_HOST, SOCKETIO_PORT)), app)