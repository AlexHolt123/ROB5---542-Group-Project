# Displays tactile sensor data without blocking the processing node.
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Int32MultiArray
from std_msgs.msg import Float32MultiArray

from TH_sensor_input.Sensor_Config import SENSORS
from TH_sensor_input.Signal_Plotting import SignalPlotter


class TactilePlottingNode(Node):

    def __init__(self):

        super().__init__(
            "tactile_plotting_node"
        )


        # Plot Settings

        self.plot_rate = 10.0


        # Latest Messages

        self.latest_raw = None
        self.latest_slip = None
        self.latest_force = None


        # Sensor Groups

        self.piezo_sensors = []
        self.resistive_sensors = []

        for sensor_id in sorted(SENSORS.keys()):

            sensor = SENSORS[sensor_id]

            if sensor["type"] == "piezoelectric":

                self.piezo_sensors.append(
                    sensor["name"]
                )

            elif sensor["type"] == "piezoresistive":

                self.resistive_sensors.append(
                    sensor["name"]
                )


        # Lookup Tables

        self.piezo_index = {
            sensor_name: index
            for index, sensor_name
            in enumerate(self.piezo_sensors)
        }

        self.resistive_index = {
            sensor_name: index
            for index, sensor_name
            in enumerate(self.resistive_sensors)
        }


        # Plotter

        # This node only receives 10 samples per second
        # for visualization.

        self.plotter = SignalPlotter(
            sample_rate=self.plot_rate,
            window_seconds=5,
            update_rate=self.plot_rate
        )


        # ROS2 Subscribers

        self.raw_subscription = self.create_subscription(
            Int32MultiArray,
            "/tactile/raw",
            self.raw_callback,
            qos_profile_sensor_data
        )

        self.slip_subscription = self.create_subscription(
            Float32MultiArray,
            "/tactile/slip_magnitude",
            self.slip_callback,
            qos_profile_sensor_data
        )

        self.force_subscription = self.create_subscription(
            Float32MultiArray,
            "/tactile/force",
            self.force_callback,
            qos_profile_sensor_data
        )


        # Timing

        self.start_time = time.perf_counter()

        self.resources_closed = False


        # Plot Timer

        self.plot_timer = self.create_timer(
            1.0 / self.plot_rate,
            self.update_plot
        )


        self.get_logger().info(
            "Tactile plotting node started."
        )


    # Raw Callback

    def raw_callback(self, msg):

        if len(msg.data) != 10:
            return

        self.latest_raw = list(
            msg.data
        )


    # Slip Callback

    def slip_callback(self, msg):

        if len(msg.data) != 5:
            return

        self.latest_slip = list(
            msg.data
        )


    # Force Callback

    def force_callback(self, msg):

        if len(msg.data) != 5:
            return

        self.latest_force = list(
            msg.data
        )


    # Plot Update

    def update_plot(self):

        if self.latest_raw is None:
            return

        if self.latest_slip is None:
            return

        if self.latest_force is None:
            return


        elapsed_time = (
            time.perf_counter()
            - self.start_time
        )


        processed = {}


        for sensor_id in sorted(
            SENSORS.keys()
        ):

            sensor = SENSORS[sensor_id]

            sensor_name = sensor["name"]

            raw_value = float(
                self.latest_raw[sensor_id]
            )


            if sensor["type"] == "piezoelectric":

                slip_index = (
                    self.piezo_index[
                        sensor_name
                    ]
                )

                processed[sensor_name] = {
                    "raw": raw_value,
                    "bandpass": 0.0,
                    "slip_magnitude": float(
                        self.latest_slip[
                            slip_index
                        ]
                    )
                }


            elif sensor["type"] == "piezoresistive":

                force_index = (
                    self.resistive_index[
                        sensor_name
                    ]
                )

                force_value = float(
                    self.latest_force[
                        force_index
                    ]
                )

                processed[sensor_name] = {
                    "raw": raw_value,
                    "force_signal": force_value,
                    "force_newton": force_value
                }


        self.plotter.add_sample(
            elapsed_time,
            processed
        )


    # Shutdown

    def close_resources(self):

        if self.resources_closed:
            return

        self.resources_closed = True

        self.plotter.close()


    def destroy_node(self):

        self.close_resources()

        super().destroy_node()


# ROS2 Main

def main(args=None):

    rclpy.init(args=args)

    node = TactilePlottingNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()