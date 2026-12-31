import matplotlib.pyplot as plt

import rustaerial

drone = rustaerial.Simulation(rustaerial.example("quadrotor.xml"), {"actuator/*/control": 3.0})
times, heights = [], []
for _ in range(200):
    times.append(drone.step(5).time)
    heights.append(drone["body/chassis/position/z"])
plt.plot(times, heights)
plt.show()
