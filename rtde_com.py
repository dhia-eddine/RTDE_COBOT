import sys
import logging
from pathlib import Path

sys.path.append("..")

import rtde.rtde as rtde
import rtde.rtde_config as rtde_config

# Configuration
ROBOT_HOST = "192.168.68.108"  # URSim VM (bridged on Wi-Fi); real robot was 192.168.8.12
ROBOT_PORT = 30004
# Resolved from this script's folder, so it works wherever the project is moved
CONFIG_FILENAME = str(Path(__file__).resolve().parent / "examples" / "rtde_configuration.xml")

# Setup logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("UR_RTDE")

def main():
    keep_running = True

    # Load RTDE configuration
    if not Path(CONFIG_FILENAME).exists():
        logger.error(f"Config file not found: {CONFIG_FILENAME}")
        sys.exit(1)

    conf = rtde_config.ConfigFile(CONFIG_FILENAME)
    state_names, state_types = conf.get_recipe("state")

    # Connect to robot
    con = rtde.RTDE(ROBOT_HOST, ROBOT_PORT)
    # connect() returns None on success and raises on failure
    try:
        con.connect()
    except Exception as e:
        logger.error(f"Failed to connect to robot at {ROBOT_HOST}:{ROBOT_PORT}: {e}")
        sys.exit(1)

    # Get controller version
    controller_version = con.get_controller_version()
    logger.info(f"Connected to controller version: {controller_version}")

    # Setup output data
    if not con.send_output_setup(state_names, state_types):
        logger.error("Unable to setup RTDE output")
        sys.exit(1)

    # Start synchronization
    if not con.send_start():
        logger.error("Unable to start RTDE synchronization")
        sys.exit(1)

    logger.info("RTDE synchronization started")

    # Control loop
    try:
        while keep_running:
            state = con.receive()
            if state is None:
                logger.warning("No state received. Exiting...")
                break

            # Monitoring important robot state variables
            logger.info(f"Timestamp: {state.timestamp:.3f} s")
            logger.info(f"Robot Mode: {state.robot_mode}")
            logger.info(f"Safety Mode: {state.safety_mode}")
            logger.info(f"Actual Joint Positions (q): {state.actual_q}")
            logger.info(f"Actual TCP Pose: {state.actual_TCP_pose}")
            logger.info(f"Actual TCP Speed: {state.actual_TCP_speed}")
            logger.info(f"Actual TCP Force: {state.actual_TCP_force}")
            logger.info(f"Speed Scaling: {state.speed_scaling:.2f}")
            logger.info(f"Runtime State: {state.runtime_state}")
            logger.info(f"Robot Status Bits: {bin(state.robot_status_bits)}")
            logger.info(f"Safety Status Bits: {bin(state.safety_status_bits)}")


    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt detected. Shutting down...")

    finally:
        con.send_pause()
        con.disconnect()
        logger.info("Disconnected from robot.")

if __name__ == "__main__":
    main()
