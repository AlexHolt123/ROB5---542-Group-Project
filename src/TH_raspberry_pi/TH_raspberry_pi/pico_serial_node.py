
# Reads newline-delimited Pico packets and publishes validated tactile arrays.
import rclpy 
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Int32MultiArray

import serial



class PicoSerialNode(Node):

    def __init__(self):

        super().__init__("pico_serial_node")

        #Settings

        self.serial_port = "/dev/ttyACM0"
        self.baud_rate = 115200

        #ROS2 Publisher

        self.publisher = self.create_publisher(Int32MultiArray, "/tactile/raw", qos_profile_sensor_data)

        #Open Pico

        try: 

            self.serial = serial.Serial(
                self.serial_port,
                self.baud_rate,
                timeout = 0
            )

            self.get_logger().info(
                f"Connected to Pico on"
                f"{self.serial_port}"
            )

        except serial.SerialException as error:

            self.get_logger().error(
                f"Could not open Pico: {error}"
            )

            raise

        #Receive Buffer

        self.receive_buffer = ""

        # Counter (Terminal)

        self.packet_counter = 0

        #Store previous sequence number

        self.previous_sequence = None

        #Timer, dette tjekker USB buffer hvert 1 ms

        self.timer = self.create_timer(
            0.001,
            self.read_serial
        )

    def read_serial(self):

        bytes_waiting = self.serial.in_waiting

        if bytes_waiting <= 0:
            return

        try: 

            new_data = self.serial.read(bytes_waiting).decode("utf-8", errors = "ignore")

        except serial.SerialException as error:

            self.get_logger().error(f"Serial read error: {error}")

            return

        #Add incoming data to our buffer
        self.receive_buffer += new_data

        #Process every line

        while "\n" in self.receive_buffer:

            line, self.receive_buffer = (self.receive_buffer.split("\n",1))

            line = line.strip()

            if line:
                self.parse_packet(line)

    def parse_packet(self, line):

        parts = line.split(",")

        if len(parts) != 14: 
            return

        if parts[0].upper() != "DATA":
            return 

        try:

            sequence_number = int(parts[1])

            sensor_values = [int(value) for value in parts [2:14]]

        except ValueError:
            return

        # Check seqence number

        if self.previous_sequence is not None:

            expected_sequence = (self.previous_sequence + 1)

            if sequence_number != expected_sequence:

                self.get_logger().warning(
                    f"Packet Sequence Jump: "
                    f"Expected {expected_sequence}"
                    f"Received {sequence_number}"
                ) 
        self.previous_sequence = sequence_number

        #Create ROS2 Message

        message = Int32MultiArray()

        message.data = sensor_values

        #Publish

        self.publisher.publish(message)

        #Terminal Status

        self.packet_counter += 1

        if self.packet_counter >= 250:

            self.get_logger().info(
                f"Sequence: {sequence_number} | "
                f"Publsihed: {sensor_values}"

            )

            self.packet_counter = 0


    #Shutdown

    def destroy_node(self):

        if hasattr(self, "serial"):

            if self.serial.is_open:

                self.serial.close()

        super().destroy_node()


    #ROS2 Main

def main(args=None):

    rclpy.init(args=args)

    node = PicoSerialNode()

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