"""ROS 2 Foxy node that aggregates RSSI measurements and generates heatmaps."""

from collections import namedtuple
import csv
import datetime
import os

import matplotlib
try:
    if not os.environ.get('DISPLAY'):
        matplotlib.use('Agg')
    else:
        import tkinter  # noqa: F401
except ImportError:
    matplotlib.use('Agg')

import cv2
from matplotlib import gridspec, pyplot as plt
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty
import yaml

from limo_wifi_heatmap.generate_heatmap import (
    RssiWaypoint,
    add_heatmap,
    add_waypoints,
    cmapGR,
    generate_heatmap,
)
from limo_wifi_heatmap_interfaces.msg import RssiAtWaypoint

Waypoint = namedtuple('Waypoint', 'x y')


def resolve_map_image_path(yaml_path: str, image_field: str) -> str:
    if os.path.isabs(image_field):
        return image_field
    return os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image_field)


class HeatmapGeneratorNode(Node):
    def __init__(self):
        super().__init__('heatmap_generator')

        default_yaml = os.path.expanduser(
            '~/limo_ros2_ws/src/limo_ros2/limo_bringup/maps/map11.yaml'
        )
        default_output = os.path.expanduser('~/heatmaps')

        self.declare_parameter('path_to_yaml', default_yaml)
        self.declare_parameter('output_dir', default_output)
        self.declare_parameter('show_gui', False)

        self.yaml_path = os.path.expanduser(
            self.get_parameter('path_to_yaml').get_parameter_value().string_value
        )
        self.output_dir = os.path.expanduser(
            self.get_parameter('output_dir').get_parameter_value().string_value
        )
        self.show_gui = bool(
            self.get_parameter('show_gui').get_parameter_value().bool_value
        )

        if not os.path.isfile(self.yaml_path):
            raise FileNotFoundError(f'Map YAML file not found: {self.yaml_path}')

        with open(self.yaml_path, 'r', encoding='utf-8') as f:
            map_meta = yaml.safe_load(f)

        self.map_origin = Waypoint(
            float(map_meta['origin'][0]), float(map_meta['origin'][1])
        )
        self.map_resolution = float(map_meta['resolution'])
        image_path = resolve_map_image_path(self.yaml_path, map_meta['image'])
        self.map_img = cv2.imread(image_path)
        if self.map_img is None:
            raise IOError(f'Failed to load map image: {image_path}')

        self.height, self.width = self.map_img.shape[:2]
        self.rssi_data = []
        self.raw_records = []
        self.generated = False
        self._live_csv_path = None

        self.rssi_sub = self.create_subscription(
            RssiAtWaypoint, '/rssi_data', self.rssi_data_callback, 50
        )
        trigger_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.trigger_sub = self.create_subscription(
            Empty, '/heatmap_generator_trigger', self.trigger_callback, trigger_qos
        )

        self.get_logger().info(
            f'Heatmap generator ready (map={image_path}, output_dir={self.output_dir})'
        )

    def _log_info(self, message: str):
        try:
            if rclpy.ok():
                self.get_logger().info(message)
                return
        except Exception:
            pass
        print(f'[heatmap_generator] {message}', flush=True)

    def _append_live_csv(self, record):
        os.makedirs(self.output_dir, exist_ok=True)
        if self._live_csv_path is None:
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            self._live_csv_path = os.path.join(
                self.output_dir, f'rssi_measurements_live_{ts}.csv'
            )
            with open(self._live_csv_path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(
                    ['world_x_m', 'world_y_m', 'map_col', 'map_row', 'rssi_dbm']
                )
        with open(self._live_csv_path, 'a', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(record)
            f.flush()

    def rssi_data_callback(self, msg: RssiAtWaypoint):
        col = int(round((msg.coordinates.x - self.map_origin.x) / self.map_resolution))
        row = (self.height - 1) - int(
            round((msg.coordinates.y - self.map_origin.y) / self.map_resolution)
        )
        col = max(0, min(self.width - 1, col))
        row = max(0, min(self.height - 1, row))

        rssi_val = int(msg.rssi)
        record = (msg.coordinates.x, msg.coordinates.y, col, row, rssi_val)
        self.rssi_data.append(RssiWaypoint(col, row, rssi_val))
        self.raw_records.append(record)
        self.generated = False
        self._append_live_csv(record)
        self.get_logger().info(
            f'Received RSSI sample #{len(self.rssi_data)}: {rssi_val} dBm at pixel ({col}, {row})'
        )

    def _save_csv(self, timestamp: str):
        csv_path = os.path.join(
            self.output_dir, f'rssi_measurements_{timestamp}.csv'
        )
        with open(csv_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['world_x_m', 'world_y_m', 'map_col', 'map_row', 'rssi_dbm'])
            for rec in self.raw_records:
                writer.writerow(rec)
        self._log_info(f'Saved raw RSSI CSV to {csv_path}')

    def _save_and_plot_figures(
        self,
        map_with_waypoints,
        final_map,
        rel_final_map,
        rssi_bounds,
        timestamp: str,
        allow_gui: bool = True,
    ):
        # Figure 1: Absolute RSSI heatmap (-100 to 0 dBm)
        fig1 = plt.figure(figsize=(8, 7))
        fig1.suptitle('Absolute Wi-Fi RSSI Heatmap (LIMO PRO)')
        gs1 = gridspec.GridSpec(
            ncols=1, nrows=2, wspace=0.01, hspace=0.35, height_ratios=[25, 1]
        )
        ax1 = fig1.add_subplot(gs1[0, 0])
        ax1.imshow(final_map)
        xticks = ax1.get_xticks()
        yticks = ax1.get_yticks()
        ax1.set_xticks(xticks)
        ax1.set_yticks(yticks)
        ax1.set_xticklabels([round(t * self.map_resolution, 2) for t in xticks])
        ax1.set_yticklabels([round(t * self.map_resolution, 2) for t in yticks])
        ax1.set_xlabel('[m]')
        ax1.set_ylabel('[m]')

        ax2 = fig1.add_subplot(gs1[1, 0])
        norm_abs = matplotlib.colors.Normalize(vmin=-100, vmax=0)
        matplotlib.colorbar.ColorbarBase(
            ax2, cmap=cmapGR, norm=norm_abs, orientation='horizontal'
        )
        ax2.set_title('RSSI [dBm]')
        fig1.savefig(
            os.path.join(self.output_dir, f'figure_absolute_heatmap_{timestamp}.png'),
            dpi=150,
            bbox_inches='tight',
        )

        # Figure 2: Relative RSSI heatmap (min to max measured)
        fig2 = plt.figure(figsize=(8, 7))
        fig2.suptitle('Relative Wi-Fi RSSI Heatmap (LIMO PRO)')
        gs2 = gridspec.GridSpec(
            ncols=1, nrows=2, wspace=0.01, hspace=0.35, height_ratios=[25, 1]
        )
        ax3 = fig2.add_subplot(gs2[0, 0])
        ax3.imshow(rel_final_map)
        ax3.set_xticks(xticks)
        ax3.set_yticks(yticks)
        ax3.set_xticklabels([round(t * self.map_resolution, 2) for t in xticks])
        ax3.set_yticklabels([round(t * self.map_resolution, 2) for t in yticks])
        ax3.set_xlabel('[m]')
        ax3.set_ylabel('[m]')

        ax4 = fig2.add_subplot(gs2[1, 0])
        vmin, vmax = rssi_bounds[0], rssi_bounds[1]
        if vmin == vmax:
            vmin -= 1
            vmax += 1
        norm_rel = matplotlib.colors.Normalize(vmin=vmin, vmax=vmax)
        matplotlib.colorbar.ColorbarBase(
            ax4, cmap=cmapGR, norm=norm_rel, orientation='horizontal'
        )
        ax4.set_title('RSSI [dBm]')
        fig2.savefig(
            os.path.join(self.output_dir, f'figure_relative_heatmap_{timestamp}.png'),
            dpi=150,
            bbox_inches='tight',
        )

        # Figure 3: Waypoints map
        fig3 = plt.figure(figsize=(8, 7))
        fig3.suptitle('Measured RSSI Waypoints (LIMO PRO)')
        plt.axis('off')
        plt.imshow(map_with_waypoints)
        fig3.savefig(
            os.path.join(self.output_dir, f'figure_waypoints_{timestamp}.png'),
            dpi=150,
            bbox_inches='tight',
        )

        self._log_info(f'Saved annotated figures to {self.output_dir}')

        if allow_gui and self.show_gui and os.environ.get('DISPLAY'):
            plt.show()
        else:
            plt.close(fig1)
            plt.close(fig2)
            plt.close(fig3)

    def generate_and_save(self, reason: str = 'trigger'):
        if not self.rssi_data:
            self._log_info(
                f'Heatmap generation ({reason}) skipped: no RSSI measurements collected.'
            )
            return

        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self._save_csv(timestamp)

        self._log_info(
            f'Generating Wi-Fi RSSI heatmaps ({reason}) from {len(self.rssi_data)} measurements...'
        )
        map_with_waypoints = add_waypoints(self.map_img, self.rssi_data)
        heatmap, _ = generate_heatmap(
            self.rssi_data,
            self.height,
            self.width,
            resize_coeff=1,
            filtered=False,
            relative=False,
        )
        rel_heatmap, rssi_bounds = generate_heatmap(
            self.rssi_data,
            self.height,
            self.width,
            resize_coeff=1,
            filtered=True,
            relative=True,
        )
        final_map = add_heatmap(self.map_img, heatmap)
        rel_final_map = add_heatmap(self.map_img, rel_heatmap)

        cv2.imwrite(
            os.path.join(self.output_dir, f'map_with_waypoints_{timestamp}.png'),
            cv2.cvtColor(map_with_waypoints, cv2.COLOR_RGB2BGR),
        )
        cv2.imwrite(
            os.path.join(self.output_dir, f'heatmap_{timestamp}.png'),
            cv2.cvtColor(final_map, cv2.COLOR_RGB2BGR),
        )
        cv2.imwrite(
            os.path.join(self.output_dir, f'rel_heatmap_{timestamp}.png'),
            cv2.cvtColor(rel_final_map, cv2.COLOR_RGB2BGR),
        )
        self._log_info(f'Saved raw heatmap PNGs to {self.output_dir}')

        self._save_and_plot_figures(
            map_with_waypoints,
            final_map,
            rel_final_map,
            rssi_bounds,
            timestamp,
            allow_gui=(reason == 'trigger'),
        )
        self.generated = True
        self._log_info('Heatmap generation finished!')

    def trigger_callback(self, _msg: Empty):
        self.generate_and_save(reason='trigger')


def main(args=None):
    rclpy.init(args=args)
    node = HeatmapGeneratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.rssi_data and not node.generated:
            node._log_info(
                'Ctrl+C / shutdown detected with unsaved measurements. Generating partial heatmap...'
            )
            node.generate_and_save(reason='ctrl+c')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
