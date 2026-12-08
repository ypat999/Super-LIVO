#!/usr/bin/env python3
"""ros2cli XMLRPC daemon 前台运行版（供 systemd 常驻）。
复用 ros2cli 的 make_xmlrpc_server/serve，端口即互斥锁：
已有 daemon 在跑时本进程会 EADDRINUSE 退出。"""
import ros2cli.daemon as daemon

server = daemon.make_xmlrpc_server()
daemon.serve(server)
