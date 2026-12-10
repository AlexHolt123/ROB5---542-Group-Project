# Bridges raw tactile ROS messages to filtered force, slip, plots, and logging.
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Int32MultiArray
from std_msgs.msg import Float32MultiArray

from TH_sensor_input.Sensor_Config import SENSORS
from TH_sensor_input.Signal_Processing import SignalProcessing
from TH_sensor_input.Signal_Plotting import SignalPlotter
from TH_sensor_input.Data_Logging import DataLogger


class TactileProcessingNode(Node):

    def __init__(self):

        super().__init__(
            "tactile_processing_node"
        )



        # Settings


        # ROB5 hand_ui CHANGE: was a fixed 500. The Pico never reached 500 Hz
        # (measured ~333 Hz), so every filter cutoff was off by a factor 2/3.
        # Must match SAMPLE_RATE_HZ in raspberry_pi_firmware/main.py (250).
        # Can be overridden with: --ros-args -p sample_rate:=<Hz>
        self.sample_rate = float(
            self.declare_parameter("sample_rate", 250.0).value
        )

        self.get_logger().info(
            f"Signal processing assumes {self.sample_rate:.0f} Hz "
            f"(must match SAMPLE_RATE_HZ in the Pico firmware)"
        )



        # Signal Processing


        self.processor = SignalProcessing(
            sample_rate=self.sample_rate
        )



        # Live Plotting


        self.plotter = SignalPlotter(
            sample_rate=self.sample_rate,
            window_seconds=5,
            update_rate=10
        )



        # CSV Logging


        self.logger = DataLogger()



        # ROS2 Subscriber


        self.subscription = self.create_subscription(
            Int32MultiArray,
            "/tactile/raw",
            self.sensor_callback,
            qos_profile_sensor_data
        )



        # ROS2 Publichers


        self.slip_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/slip_magnitude",
            qos_profile_sensor_data
        )

        self.force_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/force",
            qos_profile_sensor_data
        )

        # ROB5 hand_ui CHANGE: 1 = piezo ADC clipped (slip value unreliable),
        # order Thumb, Index, Middle, Ring, Pinky
        self.clipped_publisher = self.create_publisher(
            Int32MultiArray,
            "/tactile/piezo_clipped",
            qos_profile_sensor_data
        )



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



        # Timing


        self.start_time = time.perf_counter()

        self.sample_counter = 0

        self.resources_closed = False


        self.get_logger().info(
            "Waiting for tactile sensor data..."
        )



    # Sensor Callback


    def sensor_callback(self, msg):


        # Check Message Size


        if len(msg.data) != 10:

            self.get_logger().warning(
                f"Expected 10 sensor values, "
                f"received {len(msg.data)}"
            )

            return



        # Time


        current_time = time.perf_counter()

        elapsed_time = (
            current_time
            - self.start_time
        )



        # Convert ROS2 Array


        readings = {}

        for sensor_id in sorted(
            SENSORS.keys()
        ):

            sensor_name = (
                SENSORS[sensor_id]["name"]
            )

            readings[sensor_name] = (
                msg.data[sensor_id]
            )



        # Signal Processing


        processed = (
            self.processor.process_all(
                readings
            )
        )



        # Create Slip Message


        slip_message = Float32MultiArray()

        slip_message.data = [
            float(
                processed[sensor_name][
                    "slip_magnitude"
                ]
            )
            for sensor_name in self.piezo_sensors
        ]



        # Create Force Message


        force_message = Float32MultiArray()

        force_message.data = [
            float(
                processed[sensor_name][
                    "force_signal"
                ]
            )
            for sensor_name in self.resistive_sensors
        ]



        # Publish Prossed Data


        self.slip_publisher.publish(
            slip_message
        )

        self.force_publisher.publish(
            force_message
        )

        # ROB5 hand_ui CHANGE
        clipped_message = Int32MultiArray()

        clipped_message.data = [
            int(processed[sensor_name]["clipped"])
            for sensor_name in self.piezo_sensors
        ]

        self.clipped_publisher.publish(
            clipped_message
        )



        # CSV Logging


        self.logger.log(
            elapsed_time,
            processed
        )



        # Live Plotting


        #self.plotter.add_sample(
            #elapsed_time,
            #processed
        #)



        # Terminal Output


        self.sample_counter += 1

        if self.sample_counter >= 250:

            print(
                "Piezoelectric - Slip Magnitude"
            )

            for sensor_name in self.piezo_sensors:

                raw = (
                    processed[sensor_name]["raw"]
                )

                slip = (
                    processed[sensor_name][
                        "slip_magnitude"
                    ]
                )

                print(
                    f"{sensor_name:<18}"
                    f"Raw: {raw:<6}"
                    f"Slip: {slip:>8.2f}"
                )


            print(
                "\nPiezoresistive - Force Signal"
            )

            for sensor_name in self.resistive_sensors:

                raw = (
                    processed[sensor_name]["raw"]
                )

                force = (
                    processed[sensor_name][
                        "force_signal"
                    ]
                )

                print(
                    f"{sensor_name:<18}"
                    f"Raw: {raw:<6}"
                    f"Force: {force:>8.2f}"
                )


            self.sample_counter = 0



    # Shutdown


    def close_resources(self):

        if self.resources_closed:
            return

        self.resources_closed = True

        self.logger.close()
        self.plotter.close()


    def destroy_node(self):

        self.close_resources()

        super().destroy_node()



# ROS2 Main


def main(args=None):

    rclpy.init(args=args)

    node = TactileProcessingNode()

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