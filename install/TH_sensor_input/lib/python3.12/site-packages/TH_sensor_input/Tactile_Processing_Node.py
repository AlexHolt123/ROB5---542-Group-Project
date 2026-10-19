import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Int32MultiArray

from TH_sensor_input.Sensor_Config import SENSORS
from TH_sensor_input.Signal_Processing import SignalProcessing


class TactileProcessingNode(Node):

    def __init__(self):

        super().__init__(
            "tactile_processing_node"
        )


        self.processor = SignalProcessing(
            sample_rate=500
        )
        
        # ROS2 Subscriber
        

        self.subscription = self.create_subscription(
            Int32MultiArray,
            "/tactile/raw",
            self.sensor_callback,
            qos_profile_sensor_data
        )

        # Status Counter
        

        self.sample_counter = 0


        self.get_logger().info(
            "Waiting for tactile sensor data..."
        )


    def sensor_callback(self, msg):


        if len(msg.data) != 12:

            self.get_logger().warning(
                f"Expected 12 sensor values, "
                f"received {len(msg.data)}"
            )

            return

        # Convert Ros Array into Sensor Format
        

        readings = {}

        for sensor_id in sorted(SENSORS.keys()):

            sensor_name = (
                SENSORS[sensor_id]["name"]
            )

            readings[sensor_name] = (
                msg.data[sensor_id]
            )

        # Process Sensor Signals
        

        processed = (
            self.processor.process_all(
                readings
            )
        )

        # Terminal Output
        

        self.sample_counter += 1

        if self.sample_counter >= 250:

            print("\n========================================")

            print("Piezoelectric - Slip Magnitude")
            print("----------------------------------------")

            for sensor_id in sorted(SENSORS.keys()):

                sensor = SENSORS[sensor_id]

                if sensor["type"] == "piezoelectric":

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


            print("\nPiezoresistive - Force Signal")
            print("----------------------------------------")

            for sensor_id in sorted(SENSORS.keys()):

                sensor = SENSORS[sensor_id]

                if sensor["type"] == "piezoresistive":

                    name = sensor["name"]

                    raw = (
                        processed[name]["raw"]
                    )

                    print(
                        f"{name:<18}"
                        f"Raw: {raw}"
                    )


            self.sample_counter = 0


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