"""ROS 2 Foxy Nav2 waypoint collector and Wi-Fi RSSI measurer for AgileX LIMO PRO."""

from collections import namedtuple
import datetime
import math
import os
import time

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty
import tf2_ros
import yaml

from limo_wifi_heatmap.rssi_reader import measure_mean_rssi
from limo_wifi_heatmap_interfaces.msg import RssiAtWaypoint

GridWaypoint = namedtuple('GridWaypoint', 'row col')
WorldWaypoint = namedtuple('WorldWaypoint', 'x y')


def resolve_map_image_path(yaml_path: str, image_field: str) -> str:
    if os.path.isabs(image_field):
        return image_field
    return os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_field)


class LimoWaypointRssiCollector(Node):
    def __init__(self):
        super().__init__('waypoint_rssi_collector')

        default_yaml = os.path.expanduser(
            '~/limo_ros2_ws/src/limo_ros2/limo_bringup/maps/map11.yaml'
        )
        default_output = os.path.expanduser('~/heatmaps')

        self.declare_parameter('path_to_yaml', default_yaml)
        self.declare_parameter('output_dir', default_output)
        self.declare_parameter('density', 10)
        self.declare_parameter('collision_range', 6)
        self.declare_parameter('num_measurements', 10)
        self.declare_parameter('measurement_interval', 0.5)
        self.declare_parameter('goal_timeout', 60.0)
        self.declare_parameter('wifi_interface', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('order_waypoints', True)
        self.declare_parameter('show_preview', False)
        self.declare_parameter('simulate_rssi', False)
        self.declare_parameter('ap_x', 2.0)
        self.declare_parameter('ap_y', 1.5)
        self.declare_parameter('estimated_speed', 0.22)

        self.yaml_path = os.path.expanduser(
            self.get_parameter('path_to_yaml').get_parameter_value().string_value
        )
        self.output_dir = os.path.expanduser(
            self.get_parameter('output_dir').get_parameter_value().string_value
        )
        self.density = int(
            self.get_parameter('density').get_parameter_value().integer_value
        )
        self.collision_range = int(
            self.get_parameter('collision_range').get_parameter_value().integer_value
        )
        self.num_measurements = int(
            self.get_parameter('num_measurements').get_parameter_value().integer_value
        )
        self.measurement_interval = float(
            self.get_parameter('measurement_interval').get_parameter_value().double_value
        )
        self.goal_timeout = float(
            self.get_parameter('goal_timeout').get_parameter_value().double_value
        )
        self.wifi_interface = (
            self.get_parameter('wifi_interface').get_parameter_value().string_value
        )
        self.map_frame = (
            self.get_parameter('map_frame').get_parameter_value().string_value
        )
        self.base_frame = (
            self.get_parameter('base_frame').get_parameter_value().string_value
        )
        self.order_waypoints = bool(
            self.get_parameter('order_waypoints').get_parameter_value().bool_value
        )
        self.show_preview = bool(
            self.get_parameter('show_preview').get_parameter_value().bool_value
        )
        self.simulate_rssi = bool(
            self.get_parameter('simulate_rssi').get_parameter_value().bool_value
        )
        self.ap_x = float(
            self.get_parameter('ap_x').get_parameter_value().double_value
        )
        self.ap_y = float(
            self.get_parameter('ap_y').get_parameter_value().double_value
        )
        self.estimated_speed = float(
            self.get_parameter('estimated_speed').get_parameter_value().double_value
        )

        # Publishers
        self.rssi_pub = self.create_publisher(RssiAtWaypoint, '/rssi_data', 50)
        trigger_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.trigger_pub = self.create_publisher(
            Empty, '/heatmap_generator_trigger', trigger_qos
        )

        # TF2 listener to capture actual robot pose at measurement time
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Nav2 NavigateToPose action client (works out-of-the-box with limo_nav2.launch.py)
        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # Load map metadata and image
        if not os.path.isfile(self.yaml_path):
            raise FileNotFoundError(f'Map YAML file not found: {self.yaml_path}')

        with open(self.yaml_path, 'r', encoding='utf-8') as f:
            map_meta = yaml.safe_load(f)

        self.origin = WorldWaypoint(
            float(map_meta['origin'][0]), float(map_meta['origin'][1])
        )
        self.resolution = float(map_meta['resolution'])
        image_path = resolve_map_image_path(self.yaml_path, map_meta['image'])
        self.map_img = cv2.imread(image_path)
        if self.map_img is None:
            raise IOError(f'Failed to load map image: {image_path}')

        self.height, self.width = self.map_img.shape[:2]
        self.get_logger().info(
            f'Loaded map {image_path} ({self.width}x{self.height}, '
            f'res={self.resolution:.3f}m/px, origin=({self.origin.x:.2f}, {self.origin.y:.2f}))'
        )

    def _is_safe(self, row: int, col: int) -> bool:
        r_min = max(0, row - self.collision_range)
        r_max = min(self.height - 1, row + self.collision_range)
        c_min = max(0, col - self.collision_range)
        c_max = min(self.width - 1, col + self.collision_range)
        patch = self.map_img[r_min:r_max + 1, c_min:c_max + 1, 0]
        return bool((patch >= 250).all())

    @staticmethod
    def _format_duration(seconds: float) -> str:
        total_sec = int(round(max(0.0, seconds)))
        hours, rem = divmod(total_sec, 3600)
        minutes, secs = divmod(rem, 60)
        if hours > 0:
            return f'{hours} h {minutes:02d} min {secs:02d} s'
        if minutes > 0:
            return f'{minutes} min {secs:02d} s'
        return f'{secs} s'

    def _log_survey_estimate(
        self, world_waypoints, rejected_count: int, preview_path: str
    ):
        n_pts = len(world_waypoints)
        spacing_m = self.density * self.resolution
        dist_m = 0.0
        for i in range(1, n_pts):
            dist_m += math.hypot(
                world_waypoints[i].x - world_waypoints[i - 1].x,
                world_waypoints[i].y - world_waypoints[i - 1].y,
            )

        meas_per_pt_s = self.num_measurements * self.measurement_interval
        meas_time_s = n_pts * meas_per_pt_s
        # Factor 1.35 accounts for detours around walls + 4.0 s Nav2 stop/maneuver overhead per point
        move_time_s = (
            (dist_m * 1.35) / max(0.05, self.estimated_speed) + n_pts * 4.0
            if n_pts > 0
            else 0.0
        )
        total_time_s = meas_time_s + move_time_s

        summary = (
            '\n============================================================\n'
            ' RESUMO DA DISTRIBUICAO DE WAYPOINTS (LIMO Wi-Fi Heatmap)\n'
            '------------------------------------------------------------\n'
            f' Pontos validos gerados : {n_pts} (descartados: {rejected_count})\n'
            f' Espacamento da grade   : {spacing_m:.2f} m (density={self.density} px)\n'
            f' Percurso estimado      : ~{dist_m:.1f} m\n'
            f' Tempo medindo RSSI     : ~{self._format_duration(meas_time_s)} '
            f'({self.num_measurements} amostras x {self.measurement_interval:.1f}s/pt)\n'
            f' Tempo de deslocamento  : ~{self._format_duration(move_time_s)} '
            f'(vel. media ~{self.estimated_speed:.2f} m/s)\n'
            f' TEMPO TOTAL ESTIMADO   : ~{self._format_duration(total_time_s)}\n'
            f' Previa salva em        : {preview_path}\n'
            '============================================================'
        )
        self.get_logger().info(summary)

    def generate_waypoints(self):
        preview_img = self.map_img.copy()
        valid_grid_wps = []
        rejected_count = 0

        for row_idx, r in enumerate(range(0, self.height, self.density)):
            col_indices = list(range(0, self.width, self.density))
            # Boustrophedon (snake) traversal reduces total travel distance
            if self.order_waypoints and (row_idx % 2 == 1):
                col_indices.reverse()

            for c in col_indices:
                if self.map_img[r, c, 0] >= 250:
                    if self._is_safe(r, c):
                        valid_grid_wps.append(GridWaypoint(r, c))
                        cv2.circle(preview_img, (c, r), 3, (0, 255, 0), -1)
                    else:
                        rejected_count += 1
                        cv2.circle(preview_img, (c, r), 2, (0, 0, 255), -1)

        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        preview_path = os.path.join(
            self.output_dir, f'waypoints_preview_{timestamp}.png'
        )
        cv2.imwrite(preview_path, preview_img)

        world_waypoints = []
        for wp in valid_grid_wps:
            wx = wp.col * self.resolution + self.origin.x
            wy = (self.height - 1 - wp.row) * self.resolution + self.origin.y
            world_waypoints.append(WorldWaypoint(wx, wy))

        self._log_survey_estimate(world_waypoints, rejected_count, preview_path)

        if self.show_preview and os.environ.get('DISPLAY'):
            try:
                cv2.imshow(
                    'LIMO PRO Waypoints Preview (Green=Valid, Red=Rejected)',
                    preview_img,
                )
                cv2.waitKey(1500)
            except Exception as exc:
                self.get_logger().warn(f'Could not open preview window: {exc}')

        return world_waypoints

    def _get_robot_pose(self, fallback_wp: WorldWaypoint) -> Point:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
            t = transform.transform.translation
            return Point(x=float(t.x), y=float(t.y), z=float(t.z))
        except Exception:
            return Point(x=float(fallback_wp.x), y=float(fallback_wp.y), z=0.0)

    def _spin_sleep(self, duration_sec: float):
        end_time = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end_time - time.monotonic())))

    def _navigate_to(self, wp: WorldWaypoint) -> bool:
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp.x)
        pose.pose.position.y = float(wp.y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        goal_msg.pose = pose

        send_future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done() or send_future.result() is None:
            self.get_logger().warn(
                f'Timed out sending goal ({wp.x:.2f}, {wp.y:.2f}) to /navigate_to_pose'
            )
            return False

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(
                f'Goal ({wp.x:.2f}, {wp.y:.2f}) rejected by Nav2'
            )
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.goal_timeout
        )
        if not result_future.done():
            self.get_logger().warn(
                f'Timed out reaching ({wp.x:.2f}, {wp.y:.2f}) after {self.goal_timeout:.0f}s; canceling...'
            )
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
            return False

        status = result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            return True

        self.get_logger().warn(
            f'Nav2 failed for waypoint ({wp.x:.2f}, {wp.y:.2f}) with status {status}'
        )
        return False

    def run(self):
        waypoints = self.generate_waypoints()
        if not waypoints:
            self.get_logger().error(
                'No valid waypoints found! Try decreasing collision_range or density.'
            )
            return

        self.get_logger().info('Waiting for Nav2 /navigate_to_pose action server...')
        while rclpy.ok() and not self._action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().info('Still waiting for /navigate_to_pose...')

        if not rclpy.ok():
            return

        self.get_logger().info('Connected to Nav2! Starting autonomous RSSI survey...')
        self._spin_sleep(1.0)

        measured_count = 0
        total = len(waypoints)
        for idx, wp in enumerate(waypoints, start=1):
            if not rclpy.ok():
                self.get_logger().warn('Shutdown requested, stopping survey early.')
                break

            self.get_logger().info(
                f'[{idx}/{total}] Navigating to ({wp.x:.2f}, {wp.y:.2f})...'
            )
            if not self._navigate_to(wp):
                continue

            pose_pt = self._get_robot_pose(wp)
            mode_label = 'simulated Wi-Fi' if self.simulate_rssi else 'Wi-Fi'
            self.get_logger().info(
                f'[{idx}/{total}] Reached waypoint. Measuring {mode_label} RSSI ({self.num_measurements} samples)...'
            )
            mean_rssi = measure_mean_rssi(
                num_measurements=self.num_measurements,
                interval_sec=self.measurement_interval,
                interface=self.wifi_interface,
                sleep_fn=self._spin_sleep,
                should_stop_fn=lambda: not rclpy.ok(),
                simulate=self.simulate_rssi,
                robot_xy=(pose_pt.x, pose_pt.y),
                ap_xy=(self.ap_x, self.ap_y),
                map_img=self.map_img,
                origin=(self.origin.x, self.origin.y),
                resolution=self.resolution,
            )
            if mean_rssi is None:
                self.get_logger().warn(
                    f'[{idx}/{total}] Could not read Wi-Fi RSSI (check Wi-Fi / wifi_interface). Skipping.'
                )
                continue

            msg = RssiAtWaypoint()
            msg.coordinates = pose_pt
            msg.rssi = int(max(-128, min(0, mean_rssi)))
            self.rssi_pub.publish(msg)
            measured_count += 1
            self.get_logger().info(
                f'[{idx}/{total}] Recorded RSSI = {msg.rssi} dBm at ({pose_pt.x:.2f}, {pose_pt.y:.2f})'
            )

        self.get_logger().info(
            f'Survey complete ({measured_count}/{total} waypoints measured). '
            'Triggering heatmap generation...'
        )
        self.trigger_pub.publish(Empty())
        self._spin_sleep(2.0)

        if self.show_preview and os.environ.get('DISPLAY'):
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = LimoWaypointRssiCollector()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node._action_client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
