#!/usr/bin/env bash
# 相机丢帧被动检测（不碰 ROS/DDS）：直接轮询 /dev/shm/superlivo_cam_image 的帧计数器。
# 适用场景：验证"仅开相机+雷达、无订阅者/无录制"时相机是否丢帧。
#   - 计数器实测位于 shm 头部 offset 48（u64，随每帧 +1），脚本会先自动探测校验。
#   - 10Hz 硬件触发下，missing ≈ duration*10 - delta。
#   - 轮询间隔 2ms；到达间隔 >150ms 且计数器只 +1 属轮询抖动，>1 才是真跳帧。
# 用法（在板上执行）:
#   ./cam_framedrop_check.sh            # 默认 120s
#   ./cam_framedrop_check.sh 60         # 自定义时长
set -e
DUR="${1:-120}"
P="/dev/shm/superlivo_cam_image"
[[ -e "$P" ]] || { echo "错误: $P 不存在，相机节点未以 shm 模式运行"; exit 1; }
echo "shm_size=$(stat -c %s "$P")  duration=${DUR}s"
python3 - "$P" "$DUR" <<'PYEOF'
import mmap, struct, time, sys
P, dur = sys.argv[1], float(sys.argv[2])
f = open(P, "rb"); m = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
def snap(): return [struct.unpack_from("<Q", m, i)[0] for i in range(0, 128, 8)]
# 6s 探测：找帧率级递增计数器（期望 ~60）
a, _ = snap(), time.sleep(6); b = snap()
cands = [i*8 for i in range(16) if 40 <= b[i]-a[i] <= 80]
for i in range(16):
    if b[i] != a[i]:
        print("off=%3d  %d -> %d  delta=%d" % (i*8, a[i], b[i], b[i]-a[i]))
if not cands:
    print("NO_FRAME_RATE_COUNTER"); sys.exit(1)
off = cands[0]
print("USE_OFFSET=%d" % off, flush=True)
prev = struct.unpack_from("<Q", m, off)[0]
samples = [(time.monotonic(), prev)]
t0 = time.monotonic()
while time.monotonic()-t0 < dur:
    c = struct.unpack_from("<Q", m, off)[0]
    if c != prev:
        samples.append((time.monotonic(), c)); prev = c
    time.sleep(0.002)
t1 = time.monotonic()-t0
first, last = samples[0][1], samples[-1][1]
total, exp = last-first, t1*10.0
print("DUR=%.1fs counter %d->%d delta=%d expected@10Hz=%.0f missing=%.0f (%.2f%%)"
      % (t1, first, last, total, exp, exp-total, (exp-total)/exp*100))
gaps = []
for (ta, ca), (tb, cb) in zip(samples, samples[1:]):
    dt = (tb-ta)*1000
    if dt > 150:
        gaps.append("dt=%.0fms counter %d->%d (jump %d)" % (dt, ca, cb, cb-ca))
print("GAPS>150ms=%d" % len(gaps))
for g in gaps[:25]: print("  ", g)
jumps = sum(1 for (ta, ca), (tb, cb) in zip(samples, samples[1:]) if cb-ca > 1)
print("MULTI_JUMPS=%d (0 表示无真跳帧)" % jumps)
PYEOF
echo "=== 相机节点日志非 100ms 窗口（若节点在运行） ==="
LOG=$(ls -t /tmp/cam_d93_depth100.log /tmp/cam_restored.log 2>/dev/null | head -1) || true
[[ -n "${LOG:-}" ]] && tail -30 "$LOG" | grep -v "mean=100.0" || echo "(无日志可读)"
