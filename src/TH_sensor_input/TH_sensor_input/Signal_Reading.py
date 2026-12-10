# Selects the simulation reader now and leaves a clear boundary for hardware IO.
from Signal_Simulator import SignalSimulator

class SignalReader:
    def __init__(self, mode="simulation"):

        self.mode = mode

        if self.mode == "simulation":
            self.simulator = SignalSimulator()

        elif self.mode == "hardware":

            raise NotImplementedError(
                "Hardware reading is not implemnted yet."
            )

        else: 
            raise ValueError(
                "Mode must be 'simulation' or 'hardware'."
            )

    def read_all(self):

        if self.mode == "simulation":
            return self.simulator.read_all()

        elif self.mode == "hardware":
            pass

    def set_force(self, sensor_id, force_level):
        # Dette bruger vi kun når vi er i simulation mode

        if self.mode == "simulation":
            self.simulator.set_force(
                sensor_id,
                force_level
            )

    def set_slip(self, sensor_id, slip_level):
        #Dette bruger vi kun når vi er i simulation mode

        if self.mode == "simulation":
            self.simulator.set_slip(
                sensor_id,
                slip_level
            )