#!/usr/bin/env python3
"""Super-LIVO Web 服务：静态页面 + 服务端本地 PCD 读取 + 方案 A/B 启停控制。

静态目录：本文件所在目录（ego.html / pcd.html / libs）

接口：
    GET  /__local_pcd?path=<绝对路径>        读取服务端本地 PCD
    GET  /__plan/options                    方案与数据集清单（页面下拉用）
    GET  /__plan/status                     A/B 运行状态 + rosbridge 端口探测
    POST /__plan/start   {"plan":"a|b","seq":"move"}
    POST /__plan/stop    {"plan":"a|b"}
    GET  /__plan/log?plan=a&lines=80        节点日志尾部

启停口径与 README.md / experiments/scripts/paper_matrix/run_one.sh 一致：
SIGINT 优雅退出（走 shutdownAndSave 落盘彩色地图），禁止 kill -9。
"""
import glob
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

WEB_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(WEB_DIR)
LOG_DIR = os.environ.get('SUPERLIVO_WEB_LOGDIR', '/tmp/super_livo_web')
DEFAULT_PCD = os.path.join('/home/ywj/slam_data/output/move_a',
                           'super_livo_visual_a_colored.pcd')
ROSBRIDGE_PORT = int(os.environ.get('ROSBRIDGE_PORT', '9090'))

# 环境：与 run_one.sh 同源（livox_ros_driver2 的 typesupport 必须 source，
# 否则 /livox/lidar 的 CustomMsg 反序列化不了）
ENV_SETUP = [
    '/opt/ros/humble/setup.bash',
    os.path.join(REPO, 'third_party/Super-LIO/install/setup.bash'),
    os.path.join(REPO, 'install/setup.bash'),
]
DOG_WS_SETUP = '/home/ywj/git/3d_dog_navi_ros2/install/setup.bash'
# 仓库统一口径：节点 / bag / 探针必须同一个 DOMAIN 与同一个 RMW，
# 因此这里显式钉死，只有 SUPERLIVO_* 环境变量能覆盖（不受终端 ROS_DOMAIN_ID 影响）。
ROS_DOMAIN_ID = os.environ.get('SUPERLIVO_ROS_DOMAIN_ID', '93')
RMW_IMPLEMENTATION = os.environ.get('SUPERLIVO_RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')

SL_CFG_DIR = os.path.join(REPO, 'third_party/Super-LIO/src/super_lio/config')
EXP_CFG_DIR = os.path.join(REPO, 'experiments/config')
A_CFG_DIR = os.path.join(REPO, 'solution_a_lightweight/super_livo_visual_a/config')
B_CFG_DIR = os.path.join(REPO, 'solution_b_tight_coupled/super_livo_visual_b/config')

# 数据集 -> （LIO 主干参数, A 视觉参数, B 视觉参数, 图像时间偏移覆盖）
# lio 用 run_one.sh 的 SLK_CFG（关闭主干内置视觉，避免与 A/B 视觉重复）；
# img_offset 只在 move/test4 需要（bag 图像 header 是主机时钟，yaml 里写的是 0.0）。
SEQUENCES = {
    'move': {
        'label': 'move（自采走动建图）',
        'lio': os.path.join(SL_CFG_DIR, 'livox_360.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_move.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_move.yaml'),
        'img_offset': '-204262818.9974',
        'bag': '/home/ywj/slam_data/livo_bag/move_ros2',
    },
    'test4': {
        'label': 'test4（自采走动建图）',
        'lio': os.path.join(SL_CFG_DIR, 'livox_360.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_move.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_move.yaml'),
        'img_offset': '-204701439.4937',
        'bag': '/home/ywj/slam_data/livo_bag/test4_move_ros2',
    },
    'retail': {
        'label': 'retail（公开数据集）',
        'lio': os.path.join(REPO, 'config/retail_lio.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_params.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_params.yaml'),
        'img_offset': '',
        'bag': '/home/ywj/slam_data/Retail_Street',
    },
    'room': {
        'label': 'room（FAST-LIVO2 室内序列）',
        'lio': os.path.join(EXP_CFG_DIR, 'livox_360_visa_room_off.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_room.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_room.yaml'),
        'img_offset': '',
        'bag': '/home/ywj/slam_data/rosbag2_fastlivo2_2026_10_30-18_00_25',
    },
    'ntu01': {
        'label': 'ntu01（NTU-VIRAL）',
        'lio': os.path.join(SL_CFG_DIR, 'NTU.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_ntu.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_ntu.yaml'),
        'img_offset': '',
        'bag': '/home/ywj/slam_data/ntu_viral/bags2/eee_01',
    },
    'ntu03': {
        'label': 'ntu03（NTU-VIRAL）',
        'lio': os.path.join(SL_CFG_DIR, 'NTU.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_ntu.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_ntu.yaml'),
        'img_offset': '',
        'bag': '/home/ywj/slam_data/ntu_viral/bags2/eee_03',
    },
    'rtk': {
        'label': 'rtk（室外 RTK 序列）',
        'lio': os.path.join(EXP_CFG_DIR, 'livox_360_visa_off.yaml'),
        'a': os.path.join(A_CFG_DIR, 'visual_a_rtk.yaml'),
        'b': os.path.join(B_CFG_DIR, 'visual_b_rtk.yaml'),
        'img_offset': '',
        'bag': '/home/ywj/slam_data/rtk_slam/construction_seq2_r2',
    },
}

PLANS = {
    'a': {'label': '方案 A', 'pkg': 'super_livo_visual_a', 'exe': 'visual_a_app',
          'topic_ns': '/super_livo_visual_a'},
    'b': {'label': '方案 B', 'pkg': 'super_livo_visual_b', 'exe': 'visual_b_app',
          'topic_ns': '/super_livo_visual_b'},
}


class PlanRunner:
    """单个方案的进程句柄：setsid 独立进程组，停止时整组发 SIGINT。"""

    def __init__(self, plan):
        self.plan = plan
        self.proc = None
        self.seq = None
        self.started_at = None
        self.exit_code = None
        self.exit_at = None
        self.log_path = None
        self.stop_reason = None

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def status(self):
        if self.running:
            state = 'running'
        elif self.proc is not None and self.exit_code is None:
            state = 'stopping'
        elif self.exit_code is not None:
            state = 'stopped'
        else:
            state = 'idle'
        return {
            'plan': self.plan,
            'label': PLANS[self.plan]['label'],
            'state': state,
            'running': self.running,
            'seq': self.seq,
            'pid': self.proc.pid if self.running else None,
            'started_at': self.started_at,
            'exit_code': self.exit_code,
            'exit_at': self.exit_at,
            'stop_reason': self.stop_reason,
            'log': self.log_path,
            'topic_ns': PLANS[self.plan]['topic_ns'],
        }

    def build_command(self, seq, extra):
        info = PLANS[self.plan]
        cfg = SEQUENCES[seq]
        params = [cfg['lio'], cfg[self.plan]]
        overrides = []
        img_offset = cfg.get('img_offset') or ''
        if img_offset:
            overrides.append('-p super_livo_visual.img_time_offset:=%s' % img_offset)
        if extra:
            overrides.append(extra)

        parts = ['set -o pipefail']
        # 从 IDE / 终端继承的 LD_LIBRARY_PATH 可能带进旧版 libstdc++，rclpy 会直接起不来；
        # 先清空，再由下面的 setup.bash 填回 ROS 自己的库路径。
        parts.append('export LD_LIBRARY_PATH=')
        for setup in ENV_SETUP:
            parts.append('source %s 2>/dev/null' % _shq(setup))
        if os.path.exists(DOG_WS_SETUP):
            parts.append('source %s 2>/dev/null' % _shq(DOG_WS_SETUP))
        parts.append('export ROS_DOMAIN_ID=%s' % ROS_DOMAIN_ID)
        parts.append('export RMW_IMPLEMENTATION=%s' % RMW_IMPLEMENTATION)
        parts.append('unset ROS_LOCALHOST_ONLY')
        argv = ['ros2', 'run', info['pkg'], info['exe'], '--ros-args']
        for path in params:
            argv += ['--params-file', path]
        cmd = ' '.join(_shq(t) for t in argv)
        if overrides:
            cmd += ' ' + ' '.join(overrides)
        parts.append('exec ' + cmd)
        return ' && '.join(parts)

    def start(self, seq, extra=''):
        if self.running:
            raise RuntimeError('%s 已在运行（数据集 %s），请先停止'
                               % (PLANS[self.plan]['label'], self.seq))
        other = RUNNERS['b' if self.plan == 'a' else 'a']
        if other.running:
            raise RuntimeError('%s 正在运行，A/B 禁止并行（先停止 %s）'
                               % (other.status()['label'], other.plan.upper()))

        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.log_path = os.path.join(LOG_DIR, '%s_%s_%s.log' % (self.plan, seq, stamp))
        command = self.build_command(seq, extra)
        log_file = open(self.log_path, 'ab', buffering=0)
        try:
            proc = subprocess.Popen(
                ['bash', '-lc', command],
                stdout=log_file,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                cwd=REPO,
                preexec_fn=os.setsid,
                env=os.environ.copy(),
            )
        finally:
            log_file.close()

        self.proc = proc
        self.seq = seq
        self.started_at = stamp
        self.exit_code = None
        self.exit_at = None
        self.stop_reason = None
        threading.Thread(target=self._reap, args=(proc,), daemon=True).start()
        return self.status()

    def _reap(self, proc):
        code = proc.wait()
        if self.proc is proc and self.exit_code is None:
            self.exit_code = code
            self.exit_at = time.strftime('%Y%m%d_%H%M%S')

    def stop(self, grace=30):
        """SIGINT 到整个进程组（ros2 run 是 wrapper，必须带进程组一起发），超时再 SIGKILL。"""
        if not self.running:
            self.stop_reason = '未在运行'
            return self.status()
        pgid = os.getpgid(self.proc.pid)
        try:
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            pass
        deadline = time.time() + grace
        while time.time() < deadline and self.proc.poll() is None:
            time.sleep(0.3)
        if self.proc.poll() is None:
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.proc.wait()
            self.stop_reason = 'SIGINT %ss 内未退出，已 SIGKILL（末帧彩色地图可能丢失）' % grace
        return self.status()

    def tail(self, lines=80):
        if not self.log_path or not os.path.exists(self.log_path):
            return ''
        try:
            with open(self.log_path, 'r', encoding='utf-8', errors='replace') as f:
                return ''.join(f.readlines()[-int(lines):])
        except OSError as e:
            return '读取日志失败: %s' % e


RUNNERS = {plan: PlanRunner(plan) for plan in PLANS}
STOP_LOCK = threading.Lock()


def stop_all(grace=25):
    for runner in RUNNERS.values():
        if runner.running:
            try:
                runner.stop(grace)
            except OSError:
                pass


def cleanup_orphans():
    """serve_web.py 重启后不再持有旧节点句柄，先 SIGINT 清掉残留的 A/B 节点，
    保证 /__plan/status 与实际进程一致（SUPERLIVO_WEB_CLEAN=0 可跳过）。"""
    if os.environ.get('SUPERLIVO_WEB_CLEAN', '1') == '0':
        return
    for info in PLANS.values():
        subprocess.run(['pkill', '-INT', '-f', info['exe']],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


def _shq(text):
    return "'" + str(text).replace("'", "'\"'\"'") + "'"


def rosbridge_alive():
    try:
        with socket.create_connection(('127.0.0.1', ROSBRIDGE_PORT), timeout=0.4):
            return True
    except OSError:
        return False


def plan_payload():
    return {
        'plans': {key: runner.status() for key, runner in RUNNERS.items()},
        'rosbridge': {'port': ROSBRIDGE_PORT, 'alive': rosbridge_alive()},
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
    }


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=WEB_DIR, **kwargs)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == '/__local_pcd':
            self.serve_local_pcd(parsed)
            return
        if parsed.path == '/__plan/options':
            self.send_json(self.build_options())
            return
        if parsed.path == '/__plan/status':
            self.send_json(plan_payload())
            return
        if parsed.path == '/__plan/log':
            query = parse_qs(parsed.query)
            plan = query.get('plan', ['a'])[0]
            lines = query.get('lines', ['80'])[0]
            runner = RUNNERS.get(plan)
            if runner is None:
                self.send_json_error(400, '未知方案: ' + plan)
                return
            self.send_json({'plan': plan, 'text': runner.tail(lines)})
            return
        super().do_GET()

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path in ('/__plan/start', '/__plan/stop'):
            self.handle_plan_request(parsed.path)
            return
        self.send_json_error(404, '未知接口: ' + parsed.path)

    def handle_plan_request(self, path):
        try:
            length = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(length).decode('utf-8')) if length else {}
        except ValueError as e:
            self.send_json_error(400, '请求体不是合法 JSON: %s' % e)
            return

        plan = str(body.get('plan', '')).strip().lower()
        runner = RUNNERS.get(plan)
        if runner is None:
            self.send_json_error(400, 'plan 必须是 a 或 b，收到: %r' % plan)
            return

        try:
            with STOP_LOCK:
                if path == '/__plan/start':
                    seq = str(body.get('seq', 'move')).strip().lower()
                    if seq not in SEQUENCES:
                        self.send_json_error(400, '未知数据集: ' + seq)
                        return
                    extra = str(body.get('extra', '')).strip()
                    if extra and not extra.startswith('-p'):
                        self.send_json_error(400, 'extra 只接受 -p 参数覆盖')
                        return
                    runner.start(seq, extra)
                    self.send_json({'ok': True, 'action': 'start',
                                    'message': '%s 已启动（%s）' % (runner.status()['label'], seq),
                                    **plan_payload()})
                else:
                    status = runner.stop()
                    self.send_json({'ok': True, 'action': 'stop',
                                    'message': status.get('stop_reason') or
                                    '%s 已停止' % runner.status()['label'],
                                    **plan_payload()})
        except RuntimeError as e:
            self.send_json_error(409, str(e))
        except OSError as e:
            self.send_json_error(500, '启动失败: %s' % e)

    def build_options(self):
        options = {}
        for seq, cfg in SEQUENCES.items():
            options[seq] = {
                'label': cfg['label'],
                'bag': cfg['bag'],
                'lio_params': cfg['lio'],
                'a_params': cfg['a'],
                'b_params': cfg['b'],
                'img_offset': cfg.get('img_offset', ''),
            }
        return {
            'sequences': options,
            'default_seq': 'move',
            'plans': {key: {'label': info['label'], 'pkg': info['pkg'],
                            'exe': info['exe'], 'topic_ns': info['topic_ns']}
                      for key, info in PLANS.items()},
            'rosbridge': {'port': ROSBRIDGE_PORT, 'alive': rosbridge_alive()},
        }

    def send_json(self, payload):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def send_json_error(self, code, message):
        body = json.dumps({'error': message}, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def serve_local_pcd(self, parsed):
        path = unquote(parse_qs(parsed.query).get('path', [''])[0]).strip() or DEFAULT_PCD
        path = os.path.abspath(os.path.expanduser(path))

        if not os.path.exists(path):
            self.send_json_error(404, '文件不存在: ' + path)
            return
        if os.path.isdir(path):
            files = sorted(glob.glob(os.path.join(path, '*.pcd')), key=os.path.getmtime,
                           reverse=True)
            self.send_json({'dir': path, 'files': files})
            return
        if os.path.splitext(path)[1].lower() != '.pcd':
            self.send_json_error(400, '仅支持 .pcd 文件或包含 pcd 的目录: ' + path)
            return

        try:
            f = open(path, 'rb')
        except OSError as e:
            self.send_json_error(403, '无法读取文件: %s (%s)' % (path, e))
            return

        with f:
            size = os.fstat(f.fileno()).st_size
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Content-Length', str(size))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            shutil.copyfileobj(f, self.wfile, 1024 * 1024)


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else int(os.environ.get('PORT', '8084'))
    os.makedirs(LOG_DIR, exist_ok=True)

    def _terminate(signum, frame):
        # systemd 停服务：先让 A/B 走 SIGINT 落盘，再退出
        stop_all()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, _terminate)
    cleanup_orphans()

    server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    print('静态目录: ' + WEB_DIR)
    print('仓库根目录: ' + REPO)
    print('监听端口: %d' % port)
    print('日志目录: ' + LOG_DIR)
    print('本地 PCD 默认路径: ' + DEFAULT_PCD)
    print('rosbridge 端口: %d（当前%s）'
          % (ROSBRIDGE_PORT, '可用' if rosbridge_alive() else '不可用'))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        stop_all()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
