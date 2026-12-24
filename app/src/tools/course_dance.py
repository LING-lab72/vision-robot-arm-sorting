"""课程「机械臂跳舞」的原始写法：Arm_Lib 的 Arm_serial_servo_write6 + time.sleep，不读回。

2026-12-23（用户要求）: 把跳舞脚本里的回读全部去掉, 用课程给的代码直接运动, 跑 10 s。
- 绕过硬件服务的 motion/run（限位 / lease / 逐段回读）: 先 `sh scripts/hardware_up.sh stop`。
- 序列来自用户提供的原「循环跳舞」程序（与 config/flows/dance.yaml 同一组姿态；J5 用课程原值 90）。
- 运行: /root/arm-app/venv-vision/bin/python src/tools/course_dance.py --seconds 10
- 10 s 到后停住, 再慢速（4 s）回观察位（--no-home 可关）; Ctrl-C 停在当前姿态。
"""
import argparse
import time

from Arm_Lib import Arm_Device

# (J1..J6, 之后等待的秒数) —— 六个舵机一次下发（Arm_serial_servo_write6）
SEQ = [
    ((90, 90, 90, 90, 90, 90), 1.0),
    ((90, 60, 120, 60, 90, 90), 0.6),
    ((90, 45, 135, 45, 90, 90), 0.6),
    ((90, 60, 120, 60, 90, 90), 0.6),
    ((90, 90, 90, 90, 90, 90), 0.6),
    ((90, 100, 80, 80, 90, 90), 0.6),
    ((90, 120, 60, 60, 90, 90), 0.6),
    ((90, 135, 45, 45, 90, 90), 0.6),
    ((90, 90, 90, 90, 90, 90), 0.6),
    ((90, 90, 90, 20, 90, 150), 0.6),
    ((90, 90, 90, 90, 90, 90), 0.6),
    ((90, 90, 90, 20, 90, 150), 0.6),
    ((90, 90, 90, 90, 90, 90), 0.6),
    ((20, 90, 90, 90, 90, 90), 0.6),
    ((20, 90, 175, 5, 90, 90), 0.6),
    ((20, 90, 175, 5, 90, 175), 0.6),
    ((20, 90, 175, 5, 90, 90), 0.6),
    ((90, 90, 175, 5, 90, 90), 0.6),
    ((90, 90, 90, 90, 90, 90), 0.6),
    ((90, 105, 5, 5, 90, 90), 0.8),
]

OBSERVE = (90, 105, 5, 5, 92, 30)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seconds", type=float, default=10.0, help="运动多久（s）")
    ap.add_argument("--no-home", dest="home", action="store_false", help="10 s 后不回观察位")
    ap.add_argument("--dry", action="store_true", help="只打印序列")
    args = ap.parse_args(argv)
    if args.dry:
        for pose, wait in SEQ:
            print(pose, wait)
        return 0
    arm = Arm_Device()
    began = time.monotonic()
    n = 0
    try:
        while time.monotonic() - began < args.seconds:
            pose, wait = SEQ[n % len(SEQ)]
            arm.Arm_serial_servo_write6(*pose, int(round(wait * 1000)))
            time.sleep(wait)
            n += 1
            print(f"{time.monotonic() - began:5.2f}s {pose}", flush=True)
    except KeyboardInterrupt:
        print("Ctrl-C: 停在当前姿态（不回位）", flush=True)
        return 130
    finally:
        print(f"stop: {n} poses, {time.monotonic() - began:.1f} s", flush=True)
    if args.home:
        arm.Arm_serial_servo_write6(*OBSERVE, 4000)
        time.sleep(4.5)
        print("home: 观察位", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
