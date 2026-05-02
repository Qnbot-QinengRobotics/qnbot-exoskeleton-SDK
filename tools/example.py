import time

from remote_manipulator_data_reader import RemoteManipulatorReader

# Create reader instance
reader = RemoteManipulatorReader(port="/dev/tty.usbmodemCMSIS_DAP2", baudrate=2000000)

# Read data
# Start data reading
if not reader.start():
    print("ERROR: Failed to start data reader") 
    exit()

print("Data reader started, press Ctrl+C to exit...")


try:
    while True:
        latest_data = reader.get_latest_data()
        print(f"Latest fetched data:\n{latest_data.arm_joint_right_rad}")
        time.sleep(0.1)
except KeyboardInterrupt:
    print("\nStopping data reader...")
    # Stop reading when done
    reader.stop()

