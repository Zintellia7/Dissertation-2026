import airsim
import time

client = airsim.MultirotorClient()
client.confirmConnection()

client.enableApiControl(True)
client.armDisarm(True)

print("Taking off...")
client.takeoffAsync(timeout_sec=8).join()

print("Small upward movement...")
client.moveByVelocityZAsync(0, 0, -5, 3, 3).join()

print("Move forward briefly...")
client.moveByVelocityAsync(2, 0, 0, 3).join()

print("Hover...")
client.hoverAsync().join()
time.sleep(2)

print("Done - leaving drone in API control")