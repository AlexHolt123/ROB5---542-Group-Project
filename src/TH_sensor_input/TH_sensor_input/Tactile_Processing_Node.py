import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Int32MultiArray

from TH_sensor_input.Sensor_Config import SENSORS
from TH_sensor_input.Signal_Processing import SignalProcessing
from TH_sensor_input.Signal_Plotting import SignalPlotter
from TH_sensor_input.Data_Logging import DataLogger


class TactileProcessingNode(Node):

    def __init__(self):

        super().__init__(
            "tactile_processing_node"
        )


        # ========================================
        # SETTINGS
        # ========================================

        self.sample_rate = 500


        # ========================================
        # SIGNAL PROCESSING
        # ========================================

        self.processor = SignalProcessing(
            sample_rate=self.sample_rate
        )


        # ========================================
        # LIVE PLOTTING
        # ========================================

        self.plotter = SignalPlotter(
            sample_rate=self.sample_rate,
            window_seconds=5,
            update_rate=10
        )


        # ========================================
        # CSV LOGGING
        # ========================================

        self.logger = DataLogger()


        # ========================================
        # ROS2 SUBSCRIBER
        # ========================================

        self.subscription = self.create_subscription(
            Int32MultiArray,
            "/tactile/raw",
            self.sensor_callback,
            qos_profile_sensor_data
        )


        # ========================================
        # TIMING
        # ========================================

        self.start_time = time.perf_counter()

        self.sample_counter = 0

        self.resources_closed = False


        self.get_logger().info(
            "Waiting for tactile sensor data..."
        )


    # ============================================
    # SENSOR CALLBACK
    # ============================================

    def sensor_callback(self, msg):

        # ----------------------------------------
        # CHECK MESSAGE SIZE
        # ----------------------------------------

        if len(msg.data) != 12:

            self.get_logger().warning(
                f"Expected 12 sensor values, "
                f"received {len(msg.data)}"
            )

            return


        # ========================================
        # TIME
        # ========================================

        current_time = time.perf_counter()

        elapsed_time = (
            current_time
            - self.start_time
        )


        # ========================================
        # CONVERT ROS2 ARRAY
        # ========================================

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


        # ========================================
        # SIGNAL PROCESSING
        # ========================================

        processed = (
            self.processor.process_all(
                readings
            )
        )


        # ========================================
        # CSV LOGGING
        # ========================================

        self.logger.log(
            elapsed_time,
            processed
        )


        # ========================================
        # LIVE PLOTTING
        # ========================================

        self.plotter.add_sample(
            elapsed_time,
            processed
        )


        # ========================================
        # TERMINAL OUTPUT
        # ========================================

        self.sample_counter += 1

        # Approximately twice per second
        # when receiving 500 Hz.

        if self.sample_counter >= 250:

            print(
                "\n========================================"
            )

            print(
                "Piezoelectric - Slip Magnitude"
            )

            print(
                "----------------------------------------"
            )

            for sensor_id in sorted(
                SENSORS.keys()
            ):

                sensor = SENSORS[
                    sensor_id
                ]

                if (
                    sensor["type"]
                    == "piezoelectric"
                ):

                    name = sensor["name"]

                    raw = (
                        processed[name]["raw"]
                    )

                    slip = (
                        processed[name][
                            "slip_magnitude"
                        ]
                    )

                    print(
                        f"{name:<18}"
                        f"Raw: {raw:<6}"
                        f"Slip: {slip:>8.2f}"
                    )


            print(
                "\nPiezoresistive - Force Signal"
            )

            print(
                "----------------------------------------"
            )

            for sensor_id in sorted(
                SENSORS.keys()
            ):

                sensor = SENSORS[
                    sensor_id
                ]

                if (
                    sensor["type"]
                    == "piezoresistive"
                ):

                    name = sensor["name"]

                    raw = (
                        processed[name]["raw"]
                    )

                    print(
                        f"{name:<18}"
                        f"Raw: {raw}"
                    )


            self.sample_counter = 0


    # ============================================
    # CLEAN SHUTDOWN
    # ============================================

    def close_resources(self):

        if self.resources_closed:
            return

        self.resources_closed = True

        self.logger.close()
        self.plotter.close()


    def destroy_node(self):

        self.close_resources()

        super().destroy_node()


# ================================================
# ROS2 MAIN
# ================================================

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