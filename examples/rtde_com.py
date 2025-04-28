import sys
import logging
from pathlib import Path
import time

sys.path.append("..")

import rtde.rtde as rtde
import rtde.rtde_config as rtde_config

# === Configuration ===
ROBOT_HOST = "192.168.8.141"
ROBOT_PORT = 30004
CONFIG_FILENAME = "control_loop_configuration.xml"
LOG_INTERVAL = 0.1  # seconds

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("UR_RTDE")

def main():
    if not Path(CONFIG_FILENAME).exists():
        logger.error(f"Config file not found: {CONFIG_FILENAME}")
        sys.exit(1)

    conf = rtde_config.ConfigFile(CONFIG_FILENAME)
    state_names, state_types = conf.get_recipe("state")

    con = rtde.RTDE(ROBOT_HOST, ROBOT_PORT)
    try:
        con.connect()
    except Exception as e:
        logger.error(f"Failed to connect to robot at {ROBOT_HOST}:{ROBOT_PORT}: {e}")
        sys.exit(1)

    controller_version = con.get_controller_version()
    logger.info(f"Connected to controller version: {controller_version}")

    # Setup RTDE recipes
    if not con.send_output_setup(state_names, state_types):
        logger.error("Unable to setup RTDE output")
        sys.exit(1)

    # Start synchronization
    if not con.send_start():
        logger.error("Unable to start RTDE synchronization")
        sys.exit(1)
    logger.info("RTDE synchronization started")

    last_log_time = 0

    try:
        while True:
            state = con.receive()
            if state is None:
                logger.warning("No state received. Exiting loop.")
                break

            now = time.time()
            if now - last_log_time >= LOG_INTERVAL:
                try:
                    logger.info(f"Timestamp: {getattr(state, 'timestamp', 0):.3f} s")
                    logger.info(f"Robot Mode: {getattr(state, 'robot_mode', '?')}")
                    logger.info(f"Safety Mode: {getattr(state, 'safety_mode', '?')}")
                    logger.info(f"Actual Joint Positions (q): {getattr(state, 'actual_q', '?')}")
                    logger.info(f"Actual TCP Pose: {getattr(state, 'actual_TCP_pose', '?')}")
                    logger.info(f"Actual TCP Speed: {getattr(state, 'actual_TCP_speed', '?')}")
                    logger.info(f"Actual TCP Force: {getattr(state, 'actual_TCP_force', '?')}")
                    logger.info(f"Speed Scaling: {getattr(state, 'speed_scaling', 0):.2f}")
                    logger.info(f"Runtime State: {getattr(state, 'runtime_state', '?')}")
                    logger.info(f"Robot Status Bits: {bin(getattr(state, 'robot_status_bits', 0))}")
                    logger.info(f"Safety Status Bits: {bin(getattr(state, 'safety_status_bits', 0))}")
                except Exception as e:
                    logger.warning(f"Could not log all state fields: {e}")
                last_log_time = now

    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt detected. Shutting down...")

    finally:
        con.send_pause()
        con.disconnect()
        logger.info("Disconnected from robot.")

if __name__ == "__main__":
    main()