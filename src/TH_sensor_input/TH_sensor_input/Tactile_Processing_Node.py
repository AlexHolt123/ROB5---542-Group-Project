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
        # ROS2 PUBLISHERS
        # ========================================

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


        # ========================================
        # SENSOR GROUPS
        # ========================================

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
        # CREATE SLIP MESSAGE
        # ========================================

        slip_message = Float32MultiArray()

        slip_message.data = [
            float(
                processed[sensor_name][
                    "slip_magnitude"
                ]
            )
            for sensor_name in self.piezo_sensors
        ]


        # ========================================
        # CREATE FORCE MESSAGE
        # ========================================

        force_message = Float32MultiArray()

        force_message.data = [
            float(
                processed[sensor_name][
                    "force_signal"
                ]
            )
            for sensor_name in self.resistive_sensors
        ]


        # ========================================
        # PUBLISH PROCESSED DATA
        # ========================================

        self.slip_publisher.publish(
            slip_message
        )

        self.force_publisher.publish(
            force_message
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

            print(
                "----------------------------------------"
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