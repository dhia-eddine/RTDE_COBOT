import socketio
import threading
import time
import argparse
import logging
from rtde_control import RTDEControlInterface
from rtde_receive import RTDEReceiveInterface

# Configure logging
logging.basicConfig(level=logging.INFO, 
                    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')
logger = logging.getLogger("UR10_Interface")

# Create a Socket.IO server for communication with NestJS
sio = socketio.Client()

# Global variables
robot = None
receiver = None
robot_ip = "192.168.8.108"  # Default IP, can be overridden
connected = False
status_thread = None
keep_running = True

# Connect event handler
@sio.event
def connect():
    logger.info("Connected to NestJS server")
    sio.emit('pythonClientConnected', {'status': 'connected'})

# Disconnect event handler
@sio.event
def disconnect():
    logger.info("Disconnected from NestJS server")
    global connected
    connected = False

# Move robot event handler
@sio.on('moveRobot')
def on_move_robot(data):
    logger.info(f"Received moveRobot command: {data}")
    if not robot:
        logger.error("Robot not connected")
        sio.emit('robotStatusUpdate', {'online': False, 'status': 'disconnected'})
        return
    
    try:
        # Extract position data
        x = data.get('x', 0)
        y = data.get('y', 0)
        z = data.get('z', 0)
        rx = data.get('roll', 0)
        ry = data.get('pitch', 0)
        rz = data.get('yaw', 0)
        
        # Move the robot (asynchronously)
        robot.moveL([x, y, z, rx, ry, rz], 0.5, 0.3)
        
        # Send status update
        sio.emit('robotStatusUpdate', {
            'online': True,
            'status': 'moving',
            'position': {
                'x': x, 'y': y, 'z': z,
                'roll': rx, 'pitch': ry, 'yaw': rz
            }
        })
    except Exception as e:
        logger.error(f"Error moving robot: {str(e)}")
        sio.emit('robotStatusUpdate', {
            'online': True, 
            'status': 'error',
            'error': str(e)
        })

# Execute trajectory event handler
@sio.on('executeTrajectory')
def on_execute_trajectory(data):
    logger.info(f"Received executeTrajectory command: {data}")
    if not robot:
        logger.error("Robot not connected")
        sio.emit('robotStatusUpdate', {'online': False, 'status': 'disconnected'})
        return
    
    try:
        # Get configuration points from the trajectory
        waypoints = data.get('configuration', [])
        
        # Execute each waypoint in the trajectory
        sio.emit('robotStatusUpdate', {'online': True, 'status': 'executing_trajectory'})
        
        for point in waypoints:
            x = point.get('x', 0)
            y = point.get('y', 0)
            z = point.get('z', 0)
            rx = point.get('roll', 0)
            ry = point.get('pitch', 0)
            rz = point.get('yaw', 0)
            
            # Move the robot to this waypoint
            robot.moveL([x, y, z, rx, ry, rz], 0.5, 0.3)
            time.sleep(0.5)  # Small delay between waypoints
        
        # Trajectory completed
        sio.emit('robotStatusUpdate', {'online': True, 'status': 'ready'})
    except Exception as e:
        logger.error(f"Error executing trajectory: {str(e)}")
        sio.emit('robotStatusUpdate', {
            'online': True, 
            'status': 'error',
            'error': str(e)
        })

# Function to continuously update robot status
def status_updater():
    global keep_running, receiver
    
    while keep_running:
        try:
            if receiver:
                # Get current position
                actual_q = receiver.getActualQ()
                actual_tcp = receiver.getActualTCPPose()
                robot_mode = receiver.getRobotMode()
                safety_status = receiver.getSafetyStatusBits()
                
                # Create status object
                status = {
                    'online': True,
                    'status': 'ready',  # Default status
                    'joints': actual_q if actual_q else [],
                    'tcp': actual_tcp if actual_tcp else [],
                    'robotMode': robot_mode,
                    'safetyStatus': safety_status,
                    'timestamp': time.time()
                }
                
                # Update status based on robot mode
                if robot_mode == 7:  # Running mode
                    status['status'] = 'running'
                elif robot_mode == 3:  # Idle mode
                    status['status'] = 'ready'
                else:
                    status['status'] = 'other'
                
                # Send status update to NestJS
                sio.emit('robotStatusUpdate', status)
            
            # Sleep for a bit to avoid flooding
            time.sleep(1)
            
        except Exception as e:
            logger.error(f"Error in status updater: {str(e)}")
            try:
                sio.emit('robotStatusUpdate', {
                    'online': connected,
                    'status': 'error',
                    'error': str(e)
                })
            except:
                pass
            time.sleep(5)  # Wait a bit longer if there was an error

def connect_to_robot(ip):
    global robot, receiver, connected
    
    try:
        logger.info(f"Connecting to robot at {ip}")
        robot = RTDEControlInterface(ip)
        receiver = RTDEReceiveInterface(ip)
        connected = True
        logger.info("Successfully connected to robot")
        
        # Send initial status update
        sio.emit('robotStatusUpdate', {'online': True, 'status': 'ready'})
        return True
    except Exception as e:
        logger.error(f"Failed to connect to robot: {str(e)}")
        robot = None
        receiver = None
        connected = False
        # Send failed status update
        sio.emit('robotStatusUpdate', {
            'online': False,
            'status': 'disconnected',
            'error': str(e)
        })
        return False

def main():
    global robot_ip, status_thread, keep_running
    
    parser = argparse.ArgumentParser(description='UR10 Robot Interface')
    parser.add_argument('--robot-ip', type=str, default="192.168.8.102",
                        help='IP address of the UR10 robot')
    parser.add_argument('--server-url', type=str, default="http://localhost:3000",
                        help='URL of the NestJS server')
    
    args = parser.parse_args()
    robot_ip = args.robot_ip
    server_url = args.server_url
    
    try:
        # Connect to NestJS Socket.IO server
        logger.info(f"Connecting to NestJS server at {server_url}")
        sio.connect(server_url)
        
        # Connect to robot
        connect_to_robot(robot_ip)
        
        # Start status updater thread
        status_thread = threading.Thread(target=status_updater)
        status_thread.daemon = True
        status_thread.start()
        
        # Keep the main thread alive
        while True:
            time.sleep(1)
            
    except KeyboardInterrupt:
        logger.info("Shutting down...")
        keep_running = False
        if status_thread and status_thread.is_alive():
            status_thread.join(timeout=2)
        if sio.connected:
            sio.disconnect()
    except Exception as e:
        logger.error(f"Unexpected error: {str(e)}")
    finally:
        # Clean up
        if robot:
            robot.disconnect()
        if receiver:
            receiver.disconnect()

if __name__ == "__main__":
    main()