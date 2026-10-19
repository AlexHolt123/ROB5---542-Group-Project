
import rclpy 
from rclpy.node import Node
import serial

class PicoSerialNode(Node):

    def __init__(self):

        super().__init__("pico_serial_node")

        #Settings

        self.serial_port = "/dev/ttyACM0"
        self.baud_rate = 115200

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


        # Counter 

        self.packet_counter = 0

        #Timer, dette tjekker USB buffer hvert 1 ms

        self.timer = self.create_timer(
            0.001,
            self.read_serial
        )

    def read_serial(self):

        while self.serial.in_waiting > 0:

            try:

                line = (self.serial.readline().decode("utf-8").strip())

            except UnicodeDecodeError:

                return

            if not line:
                continue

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

        self.packet_counter += 1

        #Temporary test output

        if self.packet_counter >= 250:

            self.get_logger().info(
                f"Sequence: {sequence_number} | "
                f"ADC values: {sensor_values}"
            )

            self.packet_counter = 0


    #Shutdown

    def destroy_node(self):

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

        rclpy.shutdown()


if __name__ == "__main__":

    main()