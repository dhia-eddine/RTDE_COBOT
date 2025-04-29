import sys
import logging
from pathlib import Path
import time
import threading
import socket
import os

import socketio

sys.path.append("..")

import rtde.rtde as rtde
import rtde.rtde_config as rtde_config

# === Configuration ===
ROBOT_HOST = "192.168.8.141"
ROBOT_PORT = 30004
DASHBOARD_PORT = 29999  # UR Dashboard Server port
CONFIG_FILENAME = "control_loop_configuration.xml"
LOG_INTERVAL = 2  # seconds
SOCKETIO_PORT = 5000
SOCKETIO_HOST = "0.0.0.0"

sio = socketio.Server(
    cors_allowed_origins="*",
    ping_timeout=60,
    ping_interval=25,
    async_mode='eventlet'
)

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("UR_RTDE")

sio = socketio.Server(cors_allowed_origins="*")
app = socketio.WSGIApp(sio)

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
            
            # Read and log the welcome message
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
            # Send command with newline
            full_command = command + "\n"
            self.socket.sendall(full_command.encode('utf-8'))
            
            # Receive response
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

# Global setpoints variable (initially empty)
setpoints = []

class RobotThread(threading.Thread):
    def __init__(self):
        super().__init__()
        self.running = False
        self.paused = False
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()  # Start unpaused
        self.dashboard = DashboardClient(ROBOT_HOST)
        self.setpoints = []
    
    def set_setpoints(self, points):
        self.setpoints = points

    def run(self):
        global setpoints
        logger.info("Robot thread started.")
        
        # Initialize Dashboard Server
        dashboard_connected = self.dashboard.connect()
        if dashboard_connected:
            sio.emit("dashboard_connected", {"status": "connected"})
        else:
            sio.emit("dashboard_error", {"message": "Failed to connect to Dashboard Server"})
        
        # Check config file
        if not Path(CONFIG_FILENAME).exists():
            logger.error(f"Config file not found: {CONFIG_FILENAME}")
            sio.emit("robot_error", {"message": "Config file not found"})
            return

        # Setup RTDE
        conf = rtde_config.ConfigFile(CONFIG_FILENAME)
        state_names, state_types = conf.get_recipe("state")
        setp_names, setp_types = conf.get_recipe("setp")
        watchdog_names, watchdog_types = conf.get_recipe("watchdog")

        con = rtde.RTDE(ROBOT_HOST, ROBOT_PORT)
        try:
            con.connect()
        except Exception as e:
            logger.error(f"Failed to connect to robot at {ROBOT_HOST}:{ROBOT_PORT}: {e}")
            sio.emit("robot_error", {"message": f"Failed to connect: {e}"})
            return

        controller_version = con.get_controller_version()
        logger.info(f"Connected to controller version: {controller_version}")

        if not con.send_output_setup(state_names, state_types):
            logger.error("Unable to setup RTDE output")
            sio.emit("robot_error", {"message": "Unable to setup RTDE output"})
            return
        setp = con.send_input_setup(setp_names, setp_types)
        watchdog = con.send_input_setup(watchdog_names, watchdog_types)

        # Setpoint cycling variables
        setpoint_idx = 0

        active_setpoints = self.setpoints if self.setpoints else setpoints
        if not active_setpoints:
            sio.emit("robot_error", {"message": "No setpoints provided"})
            return

        list_to_setp(setp, active_setpoints[setpoint_idx])
        watchdog.input_int_register_0 = 0

        if not con.send_start():
            logger.error("Unable to start RTDE synchronization")
            sio.emit("robot_error", {"message": "Unable to start RTDE synchronization"})
            return
        logger.info("RTDE synchronization started")

        # Start from dashboard if available
        if dashboard_connected:
            self.dashboard.play()
            sio.emit("robot_status", {"status": "running"})

        last_log_time = 0
        self.running = True
        move_completed = True

        try:
            while not self._stop_event.is_set():
                if not self.running:
                    logger.info("Robot thread stopped.")
                    break
                self._pause_event.wait()  # Block here if paused

                state = con.receive()
                if state is None:
                    logger.warning("No state received. Exiting loop.")
                    sio.emit("robot_error", {"message": "No state received"})
                    break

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
                        logger.info(f"Timestamp: {data['timestamp']:.3f} s")
                        logger.info(f"Robot Mode: {data['robot_mode']}")
                        logger.info(f"Safety Mode: {data['safety_mode']}")
                        logger.info(f"Actual Joint Positions (q): {data['actual_q']}")
                        logger.info(f"Actual TCP Pose: {data['actual_TCP_pose']}")
                        logger.info(f"Actual TCP Speed: {data['actual_TCP_speed']}")
                        logger.info(f"Actual TCP Force: {data['actual_TCP_force']}")
                        logger.info(f"Speed Scaling: {data['speed_scaling']:.2f}")
                        logger.info(f"Runtime State: {data['runtime_state']}")
                        logger.info(f"Robot Status Bits: {bin(data['robot_status_bits'])}")
                        logger.info(f"Safety Status Bits: {bin(data['safety_status_bits'])}")
                        sio.emit("robot_state", data)
                    except Exception as e:
                        logger.warning(f"Could not log all state fields: {e}")
                    last_log_time = now

                # --- Setpoint switch logic (cycles through setpoints) ---
                if hasattr(state, "output_int_register_0"):
                    if move_completed and getattr(state, "output_int_register_0", 0) == 1:
                        move_completed = False
                        setpoint_idx = (setpoint_idx + 1) % len(active_setpoints)
                        new_setp = active_setpoints[setpoint_idx]
                        list_to_setp(setp, new_setp)
                        logger.info(f"New pose = {new_setp}")
                        con.send(setp)
                        watchdog.input_int_register_0 = 1
                    elif not move_completed and getattr(state, "output_int_register_0", 0) == 0:
                        logger.info(f"Move to confirmed pose = {getattr(state, 'target_q', '?')}")
                        move_completed = True
                        watchdog.input_int_register_0 = 0
                    con.send(watchdog)

        except Exception as e:
            logger.error(f"Robot loop error: {e}")
            sio.emit("robot_error", {"message": str(e)})

        finally:
            con.send_pause()
            con.disconnect()
            
            # Close dashboard connection
            if dashboard_connected:
                self.dashboard.disconnect()
                
            logger.info("Disconnected from robot.")
            sio.emit("robot_status", {"status": "stopped"})

    def stop(self):
        self.running = False
        self._stop_event.set()
        self._pause_event.set()  # Unpause to allow exit
        
        # Use Dashboard to stop if connected
        if self.dashboard.is_connected:
            self.dashboard.stop()

    def pause(self):
        logger.info("Pausing robot state loop.")
        self.paused = True
        self._pause_event.clear()
        
        # Use Dashboard to pause if connected
        if self.dashboard.is_connected:
            self.dashboard.pause()
            
        sio.emit("robot_status", {"status": "paused"})

    def resume(self):
        logger.info("Resuming robot state loop.")
        self.paused = False
        self._pause_event.set()
        
        # Use Dashboard to play if connected
        if self.dashboard.is_connected:
            self.dashboard.play()
            
        sio.emit("robot_status", {"status": "running"})

robot_thread = None

@sio.event
def connect(sid, environ):
    logger.info(f"Client {sid} connected.")
    sio.emit("robot_status", {"status": "connected"}, to=sid)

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
    robot_thread = RobotThread()
    # pass in setpoints on start (global or previously set)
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
        robot_thread.stop()
        robot_thread.join(timeout=2)
        sio.emit("robot_status", {"status": "stopped"})
    else:
        sio.emit("robot_status", {"status": "already_stopped"})

# Additional Dashboard Server socket events
@sio.on("dashboard_load_program")
def load_program(sid, data):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        program_name = data.get("programName", "")
        if program_name:
            result = robot_thread.dashboard.load_program(program_name)
            sio.emit("dashboard_response", {"command": "load_program", "result": result})
        else:
            sio.emit("dashboard_error", {"message": "No program name provided"})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("dashboard_power_on")
def power_on(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.power_on()
        sio.emit("dashboard_response", {"command": "power_on", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("dashboard_power_off")
def power_off(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.power_off()
        sio.emit("dashboard_response", {"command": "power_off", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("dashboard_release_breaks")
def release_breaks(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.release_brake()
        sio.emit("dashboard_response", {"command": "release_breaks", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("dashboard_close_popup")
def close_popup(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.close_safety_popup()
        sio.emit("dashboard_response", {"command": "close_popup", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("dashboard_unlock_protective_stop")
def unlock_protective_stop(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.unlock_protective_stop()
        sio.emit("dashboard_response", {"command": "unlock_protective_stop", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

@sio.on("get_robot_mode")
def get_robot_mode(sid):
    global robot_thread
    if robot_thread and robot_thread.is_alive():
        result = robot_thread.dashboard.get_robot_mode()
        sio.emit("dashboard_response", {"command": "get_robot_mode", "result": result})
    else:
        sio.emit("dashboard_error", {"message": "Robot not running"})

if __name__ == "__main__":
    import eventlet
    import eventlet.wsgi
    logger.info(f"Starting Socket.IO server on {SOCKETIO_HOST}:{SOCKETIO_PORT}")
    eventlet.wsgi.server(eventlet.listen((SOCKETIO_HOST, SOCKETIO_PORT)), app)