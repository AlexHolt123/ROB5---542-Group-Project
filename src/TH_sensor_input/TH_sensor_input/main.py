from Signal_Simulator import SignalSimulator

simulator = SignalSimulator()

readings = simulator.read_all()

for sensor_name, value in readings.items():
    print(sensor_name, value)