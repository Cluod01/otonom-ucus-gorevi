import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition


class IHAKontrolNode(Node):
    def __init__(self):
        super().__init__('iha_kontrol_node')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publisher'lar (PX4 v1.18)
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command_v1', qos_profile)

        # Subscriber (Anlık konum)
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.pos_callback, qos_profile)

        self.current_pos = None
        self.state = 'INIT'
        self.counter = 0
        self.turn_counter = 0

        # 10 Hz kontrol döngüsü
        self.timer = self.create_timer(0.1, self.control_loop)

    def pos_callback(self, msg):
        self.current_pos = msg

    def get_timestamp(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self.get_timestamp()
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self, x: float, y: float, z: float, yaw: float = 0.0):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw)
        msg.timestamp = self.get_timestamp()
        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(params.get("param1", 0.0))
        msg.param2 = float(params.get("param2", 0.0))
        msg.param3 = float(params.get("param3", 0.0))
        msg.param4 = float(params.get("param4", 0.0))
        msg.param5 = float(params.get("param5", 0.0))
        msg.param6 = float(params.get("param6", 0.0))
        msg.param7 = float(params.get("param7", 0.0))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self.get_timestamp()
        self.vehicle_cmd_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info("Arm komutu gönderildi.")

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info("Offboard moduna geçiliyor.")

    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info("İniş komutu gönderildi.")

    def reached_target(self, tx: float, ty: float, tz: float, tolerance: float = 0.6) -> bool:
        if self.current_pos is None:
            return False
        dx = self.current_pos.x - tx
        dy = self.current_pos.y - ty
        dz = self.current_pos.z - tz
        return math.sqrt(dx * dx + dy * dy + dz * dz) < tolerance

    def control_loop(self):
        if self.state == 'DONE':
            return

        # İniş komutu verilene kadar Offboard kalp atışını sürdür
        self.publish_offboard_control_mode()

        if self.state == 'INIT':
            self.publish_trajectory_setpoint(0.0, 0.0, -5.0, yaw=0.0)
            self.counter += 1
            if self.counter == 10:
                self.engage_offboard_mode()
                self.arm()
                self.state = 'TAKEOFF'
                self.get_logger().info("1. Aşama: 5m irtifaya kalkış yapılıyor...")

        elif self.state == 'TAKEOFF':
            self.publish_trajectory_setpoint(0.0, 0.0, -5.0, yaw=0.0)
            if self.reached_target(0.0, 0.0, -5.0):
                self.state = 'FORWARD'
                self.get_logger().info("2. Aşama: 10m ileri gidiliyor...")

        elif self.state == 'FORWARD':
            self.publish_trajectory_setpoint(10.0, 0.0, -5.0, yaw=0.0)
            if self.reached_target(10.0, 0.0, -5.0):
                self.state = 'TURN_LEFT'
                self.turn_counter = 0
                self.get_logger().info("3. Aşama: 90 derece sola dönülüyor...")

        elif self.state == 'TURN_LEFT':
            # NED koordinat sisteminde sola 90 derece dönüş: -pi/2 radyan
            self.publish_trajectory_setpoint(10.0, 0.0, -5.0, yaw=-math.pi / 2)
            self.turn_counter += 1
            # Dönüşün tamamlanması için 2.5 saniye bekle
            if self.turn_counter >= 25:
                self.state = 'MOVE_LEFT'
                self.get_logger().info("4. Aşama: Sol yönde 5m ilerleniyor...")

        elif self.state == 'MOVE_LEFT':
            # Sola (Batı) yönü NED sisteminde -Y eksenidir
            self.publish_trajectory_setpoint(10.0, -5.0, -5.0, yaw=-math.pi / 2)
            if self.reached_target(10.0, -5.0, -5.0):
                self.state = 'LAND'

        elif self.state == 'LAND':
            self.land()
            self.state = 'DONE'
            self.get_logger().info("Görev tamamlandı, İHA inişe geçti.")


def main(args=None):
    rclpy.init(args=args)
    node = IHAKontrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
