#!/usr/bin/env python3
"""监听 IMU，检测到运动后再等待连续静止达到指定时长，以 0 退出，供 record_flow.sh 自动停止录制。

流程：
  1) 上电初始静止不开始计时，必须连续检测到 --motion-sec 秒的运动后才启用结束计时；
  2) 启用后，连续静止达到 --static-sec 秒（同时满足角速度/加速度阈值）才退出 0；
  3) 静止期间再次运动或超过 --msg-timeout 未收到 IMU 消息时重置静止计时。

加速度单位自动识别：首条消息模长接近 1.0 视为 g（乘 9.81 换算为 m/s^2），
接近 9.81 视为 m/s^2；阈值统一按 m/s^2 配置。
"""
import argparse
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

GRAVITY = 9.81


def main():
    parser = argparse.ArgumentParser(description="IMU 运动后静止检测，连续静止达标后退出 0")
    parser.add_argument("--topic", default="/livox/imu", help="IMU 话题")
    parser.add_argument("--static-sec", type=float, default=10.0, help="运动后连续静止判定时长（秒）")
    parser.add_argument("--gyro-thresh", type=float, default=0.05, help="静止角速度模长阈值（rad/s）")
    parser.add_argument("--accel-thresh", type=float, default=0.5, help="静止加速度模长与重力偏差阈值（m/s^2）")
    parser.add_argument("--motion-gyro-thresh", type=float, default=0.1, help="运动角速度模长阈值（rad/s）")
    parser.add_argument("--motion-accel-thresh", type=float, default=1.0, help="运动加速度模长与重力偏差阈值（m/s^2）")
    parser.add_argument("--motion-sec", type=float, default=0.2, help="连续运动确认时长（秒）")
    parser.add_argument("--msg-timeout", type=float, default=1.0, help="IMU 消息超时（秒），超时重置计时")
    parser.add_argument("--startup-timeout", type=float, default=0.0, help="等待首条 IMU 消息的超时（秒，0=一直等待）")
    args = parser.parse_args()

    rclpy.init()
    node = Node("imu_static_watch")
    state = {
        "motion_seen": False,
        "motion_since": None,
        "static_since": None,
        "last_msg": None,
        "last_log": 0.0,
        "last_wait_log": 0.0,
        "started": time.monotonic(),
        "acc_scale": None,
        "done": False,
    }

    def reset_static(reason):
        if state["static_since"] is not None:
            held = time.monotonic() - state["static_since"]
            print(f"[imu_static_watch] 静止中断（{reason}），本次已累计 {held:.1f}s", flush=True)
        state["static_since"] = None

    def on_imu(msg):
        now = time.monotonic()
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        wx = msg.angular_velocity.x
        wy = msg.angular_velocity.y
        wz = msg.angular_velocity.z
        if not all(math.isfinite(v) for v in (ax, ay, az, wx, wy, wz)):
            return
        acc_norm = math.sqrt(ax * ax + ay * ay + az * az)
        gyro_norm = math.sqrt(wx * wx + wy * wy + wz * wz)
        if state["acc_scale"] is None:
            state["acc_scale"] = GRAVITY if acc_norm < 3.0 else 1.0
            if state["acc_scale"] != 1.0:
                print(
                    f"[imu_static_watch] 加速度单位识别为 g（|a|={acc_norm:.3f}），按 x{GRAVITY} 换算为 m/s^2",
                    flush=True,
                )
            else:
                print(f"[imu_static_watch] 加速度单位识别为 m/s^2（|a|={acc_norm:.3f}）", flush=True)
        acc_ms2 = acc_norm * state["acc_scale"]
        acc_dev = abs(acc_ms2 - GRAVITY)
        state["last_msg"] = now

        if not state["motion_seen"]:
            moving = gyro_norm > args.motion_gyro_thresh or acc_dev > args.motion_accel_thresh
            if moving:
                if state["motion_since"] is None:
                    state["motion_since"] = now
                if now - state["motion_since"] >= args.motion_sec:
                    state["motion_seen"] = True
                    state["motion_since"] = None
                    print(
                        f"[imu_static_watch] 检测到运动 gyro={gyro_norm:.4f} rad/s, |a|={acc_ms2:.3f} m/s^2，"
                        "开始启用静止结束计时",
                        flush=True,
                    )
            else:
                state["motion_since"] = None
            # 尚未检测到运动前，初始静止不开始结束计时
            return

        static = gyro_norm <= args.gyro_thresh and acc_dev <= args.accel_thresh
        if static:
            if state["static_since"] is None:
                state["static_since"] = now
                print(
                    f"[imu_static_watch] 进入静止判定 gyro={gyro_norm:.4f} rad/s, |a|={acc_ms2:.3f} m/s^2",
                    flush=True,
                )
            held = now - state["static_since"]
            if held >= args.static_sec:
                print(
                    f"[imu_static_watch] 已连续静止 {held:.1f}s (>= {args.static_sec:.1f}s)，通知停止录制",
                    flush=True,
                )
                state["done"] = True
        else:
            reset_static(f"gyro={gyro_norm:.4f} rad/s, |a|={acc_ms2:.3f} m/s^2")

    node.create_subscription(Imu, args.topic, on_imu, qos_profile_sensor_data)
    print(
        f"[imu_static_watch] 监听 {args.topic}，需先检测到运动，再连续静止 {args.static_sec:.1f}s 停止 "
        f"(静止: gyro<={args.gyro_thresh}, |a-{GRAVITY}|<={args.accel_thresh}; "
        f"运动: gyro>{args.motion_gyro_thresh} 或 |a-{GRAVITY}|>{args.motion_accel_thresh} 持续 {args.motion_sec:.1f}s)",
        flush=True,
    )

    rc = 0
    try:
        while rclpy.ok() and not state["done"]:
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
            except (ExternalShutdownException, KeyboardInterrupt):
                break
            except Exception:
                if not rclpy.ok():
                    break
                raise
            if state["done"]:
                break
            now = time.monotonic()
            if state["last_msg"] is None:
                if args.startup_timeout > 0 and now - state["started"] >= args.startup_timeout:
                    print(f"[imu_static_watch] {args.startup_timeout:.0f}s 内未收到 {args.topic} 消息", flush=True)
                    rc = 2
                    break
                if now - state["last_wait_log"] >= 5.0:
                    print(f"[imu_static_watch] 等待 {args.topic} 消息 ...", flush=True)
                    state["last_wait_log"] = now
            elif now - state["last_msg"] > args.msg_timeout:
                state["motion_since"] = None
                reset_static(f"{now - state['last_msg']:.1f}s 未收到 IMU 消息")
            elif not state["motion_seen"]:
                if now - state["last_wait_log"] >= 5.0:
                    print("[imu_static_watch] 尚未检测到运动，等待运动后再开始静止计时", flush=True)
                    state["last_wait_log"] = now
            elif state["static_since"] is not None and now - state["last_log"] >= 1.0:
                held = now - state["static_since"]
                print(f"[imu_static_watch] 静止累计 {held:.1f}/{args.static_sec:.1f}s", flush=True)
                state["last_log"] = now
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
