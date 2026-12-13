import matplotlib.pyplot as plt
import json
import numpy as np

with open('./data/bottle_rocket.json') as f:

    flight_data  = json.loads(f.read())

t = np.linspace(0, flight_data['dataRateMs']/1000 * len(flight_data['data']), len(flight_data['data']))
x = np.array(flight_data['data'])
x = x - x[1]

a = np.diff(x, 2) * 1000/flight_data['dataRateMs']

t_start = np.where(t > 54)[0][0] 
t_end = np.where(t > 58)[0][0] 


plt.plot(t[t_start:], x[t_start:])
plt.xlabel('Time (s)')
plt.ylabel('Alt (m)')

plt.show()

plt.plot(t[t_start:t_end], a[t_start:t_end])
plt.xlabel('Time (s)')
plt.ylabel('Acceleration ($m s^{-1}$)')

plt.show()