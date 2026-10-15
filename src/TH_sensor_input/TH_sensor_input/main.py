from Signal_Simulator import SensorSimulator

simulator = SensorSimulator()

readings = simulator.read_all()

for sensor_name, value in readings.items():
    print(sensor_name, value)