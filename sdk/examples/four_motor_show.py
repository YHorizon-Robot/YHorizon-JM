"""四轴空载展演。默认只预览，--check 只读检查，--run 才会运动。"""
import argparse
import math
from pathlib import Path
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from yfoc_motor import Axis, Bus, InnerLoop, MotorError


# 输出轴上限 16 rad/s，参考轨迹保留 1 rad/s 余量。
PEAK_SPEED = 15.0


def program(nodes, solo=None, sync=False):
    """每一拍为两个连续姿态，角度相对于本次启动位置，单位为度。"""
    if solo is not None:
        return [(f"单轴 {solo}", 0.45, (180,), (0,)),
                (f"单轴 {solo} 反向", 0.45, (-180,), (0,))]
    home = (0,) * 4
    opening = ("同步开场", 0.55, (180,) * 4, home)
    finale = ("同步整圈往返", 0.80, (360,) * 4, home)
    if sync:
        return [opening, ("同步反向", 0.45, (-180,) * 4, home), finale]
    # 相邻电机接力，一台回位的同时下一台抬起。
    poses = [tuple(90 if i == j else 0 for i in range(4)) for j in range(4)]
    return [
        opening,
        *[(f"独奏 {node}", 0.40, tuple(x * 1.5 for x in poses[i]), home)
          for i, node in enumerate(nodes)],
        ("左右镜像", 0.45, (180, 180, -180, -180), home),
        ("奇偶交错", 0.36, (-120, 120, -120, 120), home),
        ("接力去程", 0.32, poses[0], poses[1]),
        ("接力换边", 0.32, poses[2], poses[3]),
        ("接力回程", 0.32, poses[2], poses[1]),
        ("接力收尾", 0.32, poses[0], home),
        ("扇形展开", 0.60, (60, 120, 180, 240), home),
        finale,
    ]


def check(bus, nodes):
    origins = {}
    for n in nodes:
        try:
            info = bus.info(n)
            state = bus.status(n)
            fb = bus.feedback(n)
        except MotorError as exc:
            raise MotorError(f"节点 {n} 查询失败，{exc}") from exc
        print(f"节点 {n}  FW {info.fw_major}.{info.fw_minor}  {state.vbus:.2f} V  "
              f"{fb.position:+.4f} rad  {fb.velocity:+.2f} rad/s  "
              f"状态 {state.state}  故障 {state.fault}  警告 {state.warn}")
        if ((info.fw_major, info.fw_minor) < (1, 6) or state.state != 2
                or state.fault or state.warn or state.inner_loop != InnerLoop.CURRENT
                or not math.isfinite(fb.position) or not abs(fb.velocity) <= 0.10):
            raise MotorError(f"节点 {n} 未通过检查，请确认固件、电流内环、静止状态及告警。")
        origins[n] = fb.position
    return origins


def perform(bus, origins, cues, scale, loop):
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    # ctypes 调用期间通过 200 Hz 回调处理 Ctrl+C，返回 False 让 SDK 发组 STOP。
    previous = signal.signal(signal.SIGINT, stop)
    try:
        expected = origins.copy()
        lap = 0
        while not stopped:
            lap += 1
            for title, seconds, first, second in cues:
                if stopped:
                    return
                print(f"第 {lap} 轮  {title}", flush=True)
                axes = []
                distance = 0.0
                for (n, origin), a, b in zip(origins.items(), first, second, strict=True):
                    fb = bus.feedback(n)
                    # 关桥期间发生明显位移时，避免突然追赶原来的绝对坐标。
                    if not (abs(fb.position - expected[n]) <= 0.10 and abs(fb.velocity) <= 0.10):
                        raise MotorError(f"节点 {n} 偏离上一姿态或仍在转动，已取消后续动作。")
                    target = origin + math.radians(a * scale)
                    end = origin + math.radians(b * scale)
                    axes.append(Axis(n, target, end))
                    distance = max(distance, abs(target - fb.position), abs(end - target))
                if stopped:
                    return
                try:
                    # 五次轨迹峰速为 1.875 × 位移 / 时长。计入毫弧度量化后由 SDK 向上取整到 5 ms。
                    duration = max(seconds, 1.875 * (distance + 0.002) / PEAK_SPEED)
                    bus.run_group(axes, duration, on_cycle=lambda _: not stopped)
                except MotorError:
                    # SDK 已发送组 STOP。再逐轴请求关桥，单个节点失联不影响其余节点。
                    for n in origins:
                        try:
                            bus.disable(n)
                        except MotorError as exc:
                            print(f"节点 {n} 未确认关桥，{exc}", file=sys.stderr)
                    raise
                expected = {axis.node: axis.second for axis in axes}
                time.sleep(0.03)
            if not loop:
                break
    finally:
        signal.signal(signal.SIGINT, previous)
        if stopped:
            print("已中断展演。")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="查询状态，不发运动指令")
    mode.add_argument("--run", action="store_true", help="启动实物演示，Ctrl+C 停止")
    scene = p.add_mutually_exclusive_group()
    scene.add_argument("--solo", type=int, help="仅操作指定节点，例如 --solo 3")
    scene.add_argument("--sync", action="store_true", help="仅做四轴同步往返")
    p.add_argument("--nodes", type=int, nargs=4, default=[1, 2, 3, 4], help="按从左到右的顺序填写节点号")
    p.add_argument("--scale", type=float, default=1.0, help="角度倍率 0.05～1，默认 1")
    p.add_argument("--loop", action="store_true", help="循环演示")
    p.add_argument("--interface", default="pcan")
    p.add_argument("--channel", default="PCAN_USBBUS1")
    args = p.parse_args()
    if not 0.05 <= args.scale <= 1:
        p.error("--scale 应在 0.05～1 之间")
    if len(set(args.nodes)) != 4 or not all(1 <= n <= 63 for n in args.nodes):
        p.error("请指定四个互不重复的节点号，范围 1～63")
    if args.solo is not None and args.solo not in args.nodes:
        p.error("--solo 需要指定 --nodes 中的节点号")
    nodes = [args.solo] if args.solo is not None else args.nodes
    cues = program(args.nodes, args.solo, args.sync)
    if not (args.check or args.run):
        print(f"离线预览  节点 {nodes}  相对角度（度）  每段时长（秒）")
        for title, seconds, first, second in cues:
            print(f"{title}  {seconds:.2f} × 2  "
                  f"{[round(a * args.scale, 2) for a in first]} -> "
                  f"{[round(a * args.scale, 2) for a in second]}")
        print(f"每轮轨迹约 {sum(c[1] * 2 for c in cues):.1f} 秒，另计限速、到位及间歇时间。")
        return
    with Bus(args.interface, args.channel) as bus:
        origins = check(bus, nodes)
        if args.run:
            print("即将启动，按 Ctrl+C 停止。", flush=True)
            perform(bus, origins, cues, args.scale, args.loop)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (MotorError, OSError) as exc:
        sys.exit(f"展演终止，{exc}")
