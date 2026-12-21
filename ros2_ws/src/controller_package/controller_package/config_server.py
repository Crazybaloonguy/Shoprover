"""
Config server: settings of the rover from the web page (DockerDemoRover).

Changes a curated set of parameters (PARAMS) live on the running nodes and/or
writes them into their YAML file, and lets the page read and write the YAML
files in config_dir. Values are written into the existing text, so comments
and layout of the files stay as they are. Before every write the old file is
kept as <file>.bak.

    ros2 launch controller_package rover_control.launch.py    # starts it

Which file holds which parameter:
    Nav2 nodes             nav2_params_file (the file start.sh passes to Nav2, default
                           nav2_mppi.yaml; with MPPI the controller settings are
                           FollowPath.vx_max / wz_max, see MPPI_PARAMS)
    uwb_node, loop_node    config_dir/rover_params.yaml (read by uwb.launch.py
                           and rover_control.launch.py, overrides their defaults)

Live: Nav2 and loop_node take most values at once. uwb_node reads its
parameters only at start: a change there works the next time the mode
"uwb" starts (the page offers to restart it).

Topics (JSON in std_msgs/String):
    config/params   out, latched  {key: {group, node, name, label, unit, min, max, step,
                                         live, saved, file, applies}}
    config/files    out, latched  {"dir": ..., "files": {name: content}}  (*.yaml in config_dir)
    config/result   out           {"id", "ok", "message", "live", "saved"}
    config/set      in            {"id", "key", "value", "save": bool, "live": bool}
    config/write    in            {"id", "file", "content"}
"""

import json
import os
import re
import shutil

import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rcl_interfaces.srv import GetParameters, SetParameters
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
FILE_NAME = re.compile(r'^[\w.-]+\.ya?ml$')
NAV2, ROVER = 'nav2', 'rover'

# key: (group, node, parameter[index], file, label, unit, min, max, step)
PARAMS = {
    # --- Nav2 (live)
    'nav.speed': ('nav2', 'controller_server', 'FollowPath.desired_linear_vel', NAV2,
                  'Fahrgeschwindigkeit', 'm/s', 0.1, 1.0, 0.05),
    'nav.max_vx': ('nav2', 'velocity_smoother', 'max_velocity[0]', NAV2,
                   'Höchstgeschwindigkeit (Smoother)', 'm/s', 0.1, 1.0, 0.05),
    'nav.max_wz': ('nav2', 'velocity_smoother', 'max_velocity[2]', NAV2,
                   'Höchste Drehrate', 'rad/s', 0.2, 2.0, 0.1),
    'nav.rotate': ('nav2', 'controller_server', 'FollowPath.rotate_to_heading_angular_vel', NAV2,
                   'Drehen auf der Stelle', 'rad/s', 0.2, 2.0, 0.1),
    'nav.xy_tol': ('nav2', 'controller_server', 'general_goal_checker.xy_goal_tolerance', NAV2,
                   'Ziel erreicht ab (Abstand)', 'm', 0.05, 1.0, 0.05),
    'nav.yaw_tol': ('nav2', 'controller_server', 'general_goal_checker.yaw_goal_tolerance', NAV2,
                    'Ziel erreicht ab (Winkel)', 'rad', 0.05, 3.2, 0.05),
    'nav.inflation_global': ('nav2', 'global_costmap/global_costmap', 'inflation_layer.inflation_radius',
                             NAV2, 'Sicherheitsabstand Planer', 'm', 0.3, 1.5, 0.05),
    'nav.inflation_local': ('nav2', 'local_costmap/local_costmap', 'inflation_layer.inflation_radius',
                            NAV2, 'Sicherheitsabstand Controller', 'm', 0.3, 1.5, 0.05),
    'nav.collision_time': ('nav2', 'collision_monitor', 'FootprintApproach.time_before_collision',
                           NAV2, 'Bremsen vor Kollision (Zeit)', 's', 0.3, 3.0, 0.1),
    # --- UWB (at the next start of the mode uwb)
    'uwb.goal_offset': ('uwb', 'uwb_node', 'goal_offset', ROVER,
                        'Ziel vor der Person', 'm', 0.5, 2.5, 0.05),
    'uwb.stop_distance': ('uwb', 'uwb_node', 'goal_stop_distance', ROVER,
                          'Anhalten bei Abstand', 'm', 1.0, 4.0, 0.05),
    'uwb.min_move': ('uwb', 'uwb_node', 'goal_min_move', ROVER,
                     'Neues Ziel ab Bewegung', 'm', 0.1, 2.0, 0.05),
    'uwb.period': ('uwb', 'uwb_node', 'publish_period', ROVER,
                   'Ziel höchstens alle', 's', 0.5, 10.0, 0.5),
    'uwb.follow_distance': ('uwb', 'uwb_node', 'follow_distance', ROVER,
                            'Abstand (Following Server)', 'm', 0.8, 3.0, 0.05),
    # --- Loop (live)
    'loop.retry_delay': ('loop', 'loop_node', 'retry_delay', ROVER,
                         'Warten vor neuem Versuch', 's', 0.5, 30.0, 0.5),
    'loop.max_retries': ('loop', 'loop_node', 'max_retries', ROVER,
                         'Versuche, dann überspringen', '', 0, 10, 1),
}
STARTUP_ONLY = {'uwb_node'}           # read their parameters only at start

# The controller in nav2_params_file decides the names of the controller settings.
# PARAMS holds the ones of Regulated Pure Pursuit; with MPPI these replace them.
MPPI_PARAMS = {
    'nav.speed': ('nav2', 'controller_server', 'FollowPath.vx_max', NAV2,
                  'Fahrgeschwindigkeit (MPPI vx_max)', 'm/s', 0.1, 1.0, 0.05),
    'nav.rotate': ('nav2', 'controller_server', 'FollowPath.wz_max', NAV2,
                   'Drehrate Controller (MPPI wz_max)', 'rad/s', 0.2, 2.0, 0.1),
}


def controller_plugin(path):
    """plugin of controller_server FollowPath in a Nav2 params file ('' if not found)."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        return str(data['controller_server']['ros__parameters']['FollowPath']['plugin'])
    except (OSError, yaml.YAMLError, KeyError, TypeError):
        return ''


# ------------------------------------------------------------------ YAML text editing
def format_value(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return repr(round(value, 6))
    return str(value)


def split_name(name):
    """'max_velocity[0]' -> ('max_velocity', 0); 'a.b' -> ('a.b', None)"""
    m = re.match(r'^(.*)\[(\d+)\]$', name)
    return (m.group(1), int(m.group(2))) if m else (name, None)


def set_yaml_value(text, path, value, index=None):
    """Replace the value at path (list of keys) in YAML text, keep comments and layout.
    index: element of a flow list ([a, b, c]). Raises KeyError if the key is not there."""
    lines = text.splitlines(keepends=True)
    stack = []
    for i, line in enumerate(lines):
        body = line.rstrip('\r\n')
        stripped = body.lstrip(' ')
        if not stripped or stripped.startswith('#') or stripped.startswith('-'):
            continue
        m = re.match(r'^("[^"]*"|\'[^\']*\'|[^\s:#]+)\s*:(.*)$', stripped)
        if not m:
            continue
        indent = len(body) - len(stripped)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        key = m.group(1).strip('"\'')
        stack.append((indent, key))
        if [k for _, k in stack] != path:
            continue
        vm = re.match(r'^(\s*)(.*?)(\s+#.*)?$', m.group(2))
        old = vm.group(2)
        if not old:
            raise KeyError('/'.join(path) + ' is a section, not a value')
        if index is not None:
            if not (old.startswith('[') and old.endswith(']')):
                raise KeyError('/'.join(path) + ' is not a list')
            items = [v.strip() for v in old[1:-1].split(',')]
            items[index] = format_value(value)
            new = '[' + ', '.join(items) + ']'
        else:
            new = format_value(value)
        ending = line[len(body):]
        lines[i] = body[:indent] + m.group(1) + ':' + (vm.group(1) or ' ') + new + (vm.group(3) or '') + ending
        return ''.join(lines)
    raise KeyError('/'.join(path) + ' not found')


def yaml_get(data, path, index=None):
    for key in path:
        if not isinstance(data, dict) or key not in data:
            return None
        data = data[key]
    if index is not None:
        return data[index] if isinstance(data, list) and index < len(data) else None
    return data


def param_path(node, name):
    base, index = split_name(name)
    return node.split('/') + ['ros__parameters'] + base.split('.'), index


# ------------------------------------------------------------------ node
class ConfigServer(Node):

    def __init__(self):
        super().__init__('config_server')
        self.declare_parameter('config_dir', os.path.expanduser('~/Shoprover/config'))
        self.declare_parameter('nav2_params_file', '')      # empty: config_dir/nav2_mppi.yaml
        self.declare_parameter('rover_params_file', '')     # empty: config_dir/rover_params.yaml
        self.dir = os.path.abspath(os.path.expanduser(self.get_parameter('config_dir').value))
        self.files = {
            NAV2: self.get_parameter('nav2_params_file').value
            or os.path.join(self.dir, 'nav2_mppi.yaml'),
            ROVER: self.get_parameter('rover_params_file').value
            or os.path.join(self.dir, 'rover_params.yaml'),
        }
        self.controller = controller_plugin(self.files[NAV2])
        if 'mppi' in self.controller.lower():
            PARAMS.update(MPPI_PARAMS)
        self.live = {}                 # key -> live value (None = node not running)
        self.clients_get, self.clients_set = {}, {}
        self.mtimes = {}
        self.last_params = ''

        self.pub_params = self.create_publisher(String, 'config/params', LATCHED)
        self.pub_files = self.create_publisher(String, 'config/files', LATCHED)
        self.pub_result = self.create_publisher(String, 'config/result', 10)
        self.create_subscription(String, 'config/set', self.guarded(self.on_set), 10)
        self.create_subscription(String, 'config/write', self.guarded(self.on_write), 10)
        self.create_timer(2.0, self.poll)
        self.get_logger().info(f'config dir {self.dir}, files {self.files}, '
                               f'controller {self.controller or "?"}')
        self.poll()

    # ------------------------------------------------------------ helpers
    def guarded(self, callback):
        """A bad request must not end the node: answer with the error instead."""
        def run(msg):
            try:
                callback(msg)
            except Exception as e:  # noqa: BLE001
                try:
                    rid = json.loads(msg.data).get('id')
                except (ValueError, AttributeError):
                    rid = None
                self.result(rid, False, f'Fehler: {e}')
        return run

    def client(self, kind, node):
        table, srv = (self.clients_get, GetParameters) if kind == 'get' else (self.clients_set, SetParameters)
        if node not in table:
            table[node] = self.create_client(srv, f'/{node}/{kind}_parameters')
        return table[node]

    def result(self, rid, ok, message, **extra):
        data = {'id': rid, 'ok': ok, 'message': message, **extra}
        self.pub_result.publish(String(data=json.dumps(data)))
        if ok:          # one call site per severity: rclpy refuses to mix them
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message)

    def read(self, path):
        with open(path, encoding='utf-8') as f:
            return f.read()

    def write_file(self, path, text):
        if os.path.isfile(path):
            shutil.copy2(path, path + '.bak')
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
        os.replace(tmp, path)
        self.mtimes.pop(path, None)

    # ------------------------------------------------------------ publishing
    def poll(self):
        # live values of the nodes that run
        for node in {p[1] for p in PARAMS.values()}:
            keys = [k for k, p in PARAMS.items() if p[1] == node]
            cli = self.client('get', node)
            if not cli.service_is_ready():
                for k in keys:
                    self.live[k] = None
                continue
            names = sorted({split_name(PARAMS[k][2])[0] for k in keys})
            future = cli.call_async(GetParameters.Request(names=names))
            future.add_done_callback(lambda f, keys=keys, names=names: self.on_live(f, keys, names))
        self.publish_files()
        self.publish_params()

    def on_live(self, future, keys, names):
        try:
            values = future.result().values
        except Exception:  # noqa: BLE001 - node went away meanwhile
            return
        got = {n: parameter_value_to_python(v) for n, v in zip(names, values)}
        for k in keys:
            base, index = split_name(PARAMS[k][2])
            v = got.get(base)
            if index is not None and v is not None:
                v = list(v)[index] if index < len(v) else None
            self.live[k] = v
        self.publish_params()

    def publish_params(self):
        saved = {}
        for which, path in self.files.items():
            try:
                saved[which] = yaml.safe_load(self.read(path)) or {}
            except (OSError, yaml.YAMLError):
                saved[which] = None
        out = {}
        for order, (k, (group, node, name, which, label, unit, lo, hi, step)) in enumerate(PARAMS.items()):
            path, index = param_path(node, name)
            out[k] = {'order': order, 'group': group, 'node': node, 'name': name, 'label': label, 'unit': unit,
                      'min': lo, 'max': hi, 'step': step, 'live': self.live.get(k),
                      'saved': yaml_get(saved[which], path, index) if saved[which] else None,
                      'file': os.path.basename(self.files[which]),
                      'applies': 'start' if node in STARTUP_ONLY else 'live'}
        text = json.dumps(out, sort_keys=True)
        if text != self.last_params:
            self.last_params = text
            self.pub_params.publish(String(data=text))

    def publish_files(self, force=False):
        try:
            names = sorted(n for n in os.listdir(self.dir) if FILE_NAME.match(n))
        except OSError as e:
            self.get_logger().error(f'{self.dir}: {e}')
            return
        mtimes = {n: os.path.getmtime(os.path.join(self.dir, n)) for n in names}
        if mtimes == self.mtimes and not force:
            return
        self.mtimes = mtimes
        files = {}
        for n in names:
            try:
                files[n] = self.read(os.path.join(self.dir, n))
            except (OSError, UnicodeDecodeError) as e:
                files[n] = f'# nicht lesbar: {e}'
        self.pub_files.publish(String(data=json.dumps({'dir': self.dir, 'files': files})))

    # ------------------------------------------------------------ requests
    def on_set(self, msg):
        rid = None
        try:
            req = json.loads(msg.data)
            rid, key = req.get('id'), req['key']
            group, node, name, which, label, unit, lo, hi, step = PARAMS[key]
            value = req['value']
            value = int(value) if isinstance(lo, int) and isinstance(step, int) else float(value)
            if not lo <= value <= hi:
                raise ValueError(f'{label}: {value} außerhalb {lo} … {hi}')
        except KeyError as e:
            self.result(rid, False, f'unbekannte Einstellung: {e}')
            return
        except (ValueError, TypeError) as e:
            self.result(rid, False, f'ungültig: {e}')
            return

        saved = False
        if req.get('save', True):
            path = self.files[which]
            try:
                text = self.read(path)
                ppath, index = param_path(node, name)
                new = set_yaml_value(text, ppath, value, index)
                check = yaml_get(yaml.safe_load(new), ppath, index)
                if check is None or abs(float(check) - value) > 1e-9:
                    raise ValueError('Prüfung nach dem Ändern fehlgeschlagen')
                self.write_file(path, new)
                saved = True
            except (OSError, KeyError, ValueError, yaml.YAMLError) as e:
                self.result(rid, False, f'{label}: nicht gespeichert ({e})', saved=False, live=None)
                return

        if not req.get('live', True) or node in STARTUP_ONLY:
            self.result(rid, True, f'{label} = {value:g} {unit} gespeichert'
                        + (', wirkt beim nächsten Start' if node in STARTUP_ONLY else ''),
                        saved=saved, live='start' if node in STARTUP_ONLY else None)
            self.poll()
            return
        self.set_live(rid, key, value, saved)

    def set_live(self, rid, key, value, saved):
        group, node, name, which, label, unit = PARAMS[key][:6]
        cli = self.client('set', node)
        if not cli.service_is_ready():
            self.result(rid, saved, f'{label}: {node} läuft nicht'
                        + (', gespeichert, wirkt beim nächsten Start' if saved else ''),
                        saved=saved, live='offline')
            self.poll()
            return
        base, index = split_name(name)
        if index is not None:
            lst = None
            # the whole list is needed: read it from the file (just saved) or the live values
            try:
                ppath, _ = param_path(node, base)
                lst = list(yaml_get(yaml.safe_load(self.read(self.files[which])), ppath))
            except (OSError, TypeError, yaml.YAMLError):
                pass
            if lst is None or index >= len(lst):
                self.result(rid, saved, f'{label}: Liste unbekannt, nicht live gesetzt', saved=saved,
                            live='failed')
                return
            lst = [float(v) for v in lst]
            lst[index] = float(value)
            param = Parameter(base, Parameter.Type.DOUBLE_ARRAY, lst)
        elif isinstance(value, int):
            param = Parameter(base, Parameter.Type.INTEGER, value)
        else:
            param = Parameter(base, Parameter.Type.DOUBLE, value)
        future = cli.call_async(SetParameters.Request(parameters=[param.to_parameter_msg()]))

        def done(f):
            try:
                res = f.result().results[0]
            except Exception as e:  # noqa: BLE001
                self.result(rid, saved, f'{label}: live fehlgeschlagen ({e})', saved=saved, live='failed')
                return
            if res.successful:
                self.result(rid, True, f'{label} = {value:g} {unit} live gesetzt'
                            + (' und gespeichert' if saved else ' (nicht gespeichert)'),
                            saved=saved, live='ok')
            else:
                self.result(rid, saved, f'{label}: vom Node abgelehnt ({res.reason or "nicht live änderbar"})'
                            + (', gespeichert, wirkt nach Neustart' if saved else ''),
                            saved=saved, live='rejected')
            self.poll()
        future.add_done_callback(done)

    def on_write(self, msg):
        rid = None
        try:
            req = json.loads(msg.data)
            rid, name, content = req.get('id'), req['file'], req['content']
            if not FILE_NAME.match(name):
                raise ValueError('nur .yaml-Dateien direkt im config-Ordner')
            yaml.safe_load(content)                  # must still be valid YAML
        except (ValueError, KeyError, TypeError, yaml.YAMLError) as e:
            self.result(rid, False, f'nicht gespeichert: {e}')
            return
        path = os.path.join(self.dir, name)
        existed = os.path.isfile(path)
        try:
            self.write_file(path, content)
        except OSError as e:
            self.result(rid, False, f'{name}: {e}')
            return
        self.result(rid, True, f'{name} gespeichert' + (f' (Sicherung: {name}.bak)' if existed else ''),
                    saved=True)
        self.publish_files(force=True)
        self.publish_params()


def main(args=None):
    rclpy.init(args=args)
    node = ConfigServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
