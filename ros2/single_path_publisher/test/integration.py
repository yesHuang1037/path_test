#!/usr/bin/env python3
"""真实 ROS 通信：缓存、频率、迟到订阅、失败上下文与无 GUI launch。"""
import argparse
from contextlib import contextmanager
from pathlib import Path
import os
import signal
import subprocess
import tempfile
import time

import yaml
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Path as PathMessage, OccupancyGrid
from visualization_msgs.msg import MarkerArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus


def spin_until(node, predicate, seconds=8):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert predicate(), 'timed out waiting for ROS messages'


@contextmanager
def running(command, log):
    with open(log, 'w', encoding='utf-8') as stream:
        proc = subprocess.Popen(command, cwd='/tmp', stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGCONT)
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--node', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    os.environ.setdefault('ROS_LOG_DIR', str(Path(tempfile.gettempdir()) / f'single-path-logs-{os.getpid()}'))
    rclpy.init()
    node = rclpy.create_node('single_path_integration_probe')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    types = {'search_path': PathMessage, 'simplified_path': PathMessage,
             'optimized_path': PathMessage, 'map': OccupancyGrid,
             'markers': MarkerArray, 'status': DiagnosticArray}
    subscriptions = []
    base = yaml.safe_load(Path(args.config).read_text())
    base['map']['image'] = str((Path(args.config).parent / base['map']['image']).resolve())
    with tempfile.TemporaryDirectory(prefix='single-path-ros-') as tmp:
        tmp = Path(tmp)
        try:
            # 默认频率实例检查六类话题及连续发布；慢速实例另行验证迟到订阅。
            command = [args.node, '--ros-args', '-r', '__ns:=/cached_test',
                       '-p', f'config_file:={args.config}']
            log = tmp / 'normal.log'
            with running(command, log) as proc:
                deadline = time.monotonic() + 15
                while 'Planned once.' not in log.read_text() and time.monotonic() < deadline:
                    assert proc.poll() is None, log.read_text()
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert 'Planned once.' in log.read_text(), log.read_text()
                assert 'success' in log.read_text(), log.read_text()
                spin_until(node, lambda: len(node.get_publishers_info_by_topic('/cached_test/status')) == 1)
                received = {name: [] for name in types}
                for name, msg_type in types.items():
                    subscriptions.append(node.create_subscription(
                        msg_type, '/cached_test/' + name,
                        lambda message, key=name: received[key].append(message), qos))
                spin_until(node, lambda: all(received.values()))
                spin_until(node, lambda: len(received['optimized_path']) >= 35)
                assert received['status'][-1].status[0].level == DiagnosticStatus.OK
                assert received['search_path'][-1].poses
                assert received['optimized_path'][-1].poses
                paths = received['optimized_path']
                stamps = [p.header.stamp.sec + p.header.stamp.nanosec * 1.e-9 for p in paths]
                rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
                assert 15 < rate < 25, rate
                geometry = lambda p: [(q.pose.position.x, q.pose.position.y) for q in p.poses]
                assert all(geometry(p) == geometry(paths[0]) for p in paths)
                assert log.read_text().count('Planned once.') == 1
                assert all(p.header.frame_id == 'map' for p in paths)
                diagnostic = received['status'][-1]
                initial = received['status'][0]
                assert diagnostic.status == initial.status
                def stamp(message):
                    header = (message.markers[-1].header if isinstance(message, MarkerArray)
                              else message.header)
                    return header.stamp.sec, header.stamp.nanosec
                common_stamps = set.intersection(*[
                    {stamp(message) for message in received[name]} for name in types])
                assert common_stamps, 'no common publication timestamp across six topics'
                for name in types:
                    info = node.get_publishers_info_by_topic('/cached_test/' + name)[0]
                    assert info.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    assert info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                    # Fast DDS 的 discovery 信息可能将未公开的 depth 返回为 0。
                    assert info.qos_profile.depth in (0, 1), info.qos_profile
                # 改为极慢频率启动另一实例，下次定时发布前必须收到启动缓存。
                print(f'six topics, immutable geometry/diagnostics, one plan, measured {rate:.2f} Hz')
            for sub in subscriptions:
                node.destroy_subscription(sub)
            subscriptions.clear()

            slow = dict(base)
            slow['publication'] = {'publish_rate_hz': 0.02, 'frame_id': 'test_frame'}
            slow_file = tmp / 'slow.yaml'
            slow_file.write_text(yaml.safe_dump(slow))
            with running([args.node, '--ros-args', '-r', '__ns:=/late_test',
                          '-p', f'config_file:={slow_file}'], tmp / 'slow.log') as proc:
                spin_until(node, lambda: len(node.get_publishers_info_by_topic('/late_test/status')) == 1, 15)
                late = []
                sub = node.create_subscription(DiagnosticArray, '/late_test/status', late.append, qos)
                spin_until(node, lambda: bool(late), 8)
                assert proc.poll() is None
                assert late[0].status[0].level == DiagnosticStatus.OK
                node.destroy_subscription(sub)
                print('late subscriber received cached startup result before 50-second timer')

            out = dict(base)
            out['start_m'] = [-0.1, 1.0]
            out_file = tmp / 'out.yaml'
            out_file.write_text(yaml.safe_dump(out))
            latest = {}
            with running([args.node, '--ros-args', '-r', '__ns:=/failure_test',
                          '-p', f'config_file:={out_file}'], tmp / 'out.log') as proc:
                for name, msg_type in types.items():
                    subscriptions.append(node.create_subscription(
                        msg_type, '/failure_test/' + name,
                        lambda message, key=name: latest.update({key: message}), qos))
                spin_until(node, lambda: len(latest) == 6)
                assert proc.poll() is None
                assert not latest['search_path'].poses and not latest['optimized_path'].poses
                assert latest['map'].data
                assert latest['status'].status[0].level == DiagnosticStatus.ERROR
                assert 'input_out_of_map' in latest['status'].status[0].message
                assert abs(latest['markers'].markers[1].pose.position.x + 0.1) < 1.e-6

            for name, update in [('bad_rate', {'publication': {'publish_rate_hz': 0}}),
                                 ('bad_type', {'start_m': ['bad', 1]}),
                                 ('missing_input', {'goal_m': None}),
                                 ('nonfinite', {'start_m': [float('nan'), 1]}),
                                 ('missing_map', {'map': {'image': '/no/such/map.png', 'resolution': .05}})]:
                invalid = dict(base); invalid.update(update)
                file = tmp / (name + '.yaml'); file.write_text(yaml.safe_dump(invalid))
                result = subprocess.run([args.node, '--ros-args', '-p', f'config_file:={file}'],
                                        cwd='/tmp', capture_output=True, text=True, timeout=15)
                assert result.returncode != 0, name
                assert 'ERROR' in result.stderr + result.stdout, (name, result)
            print('out-of-map context persists; invalid configs/maps exit nonzero')

            # 实际 launch，关闭 RViz 后不依赖 DISPLAY。
            os.environ.pop('DISPLAY', None)
            launched = []
            sub = node.create_subscription(DiagnosticArray, '/status', launched.append, qos)
            with running(['ros2', 'launch', 'single_path_publisher', 'single_path.launch.py',
                          'use_rviz:=false'], tmp / 'launch.log') as proc:
                spin_until(node, lambda: bool(launched), 15)
                assert proc.poll() is None
                assert launched[-1].status[0].level == DiagnosticStatus.OK
                assert 'rviz2-' not in (tmp / 'launch.log').read_text()
            node.destroy_subscription(sub)
            print('installed resources and headless launch work from /tmp')
        except Exception:
            for log in tmp.glob('*.log'):
                print(log.name, log.read_text())
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
