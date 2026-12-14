#!/usr/bin/env python3
import argparse
import math
from pathlib import Path
from rosbags.highlevel import AnyReader


def count_laps_from_bag(
    bag_path: Path,
    start_x: float = 30.05,
    start_y: float = 0.57,
    radius: float = 3.0,
    min_lap_sec: float = 40.0,
):
    cars = ["opp_racecar", "car3_racecar", "car4_racecar"]
    topics = [f"/{car}/odom" for car in cars]

    state = {
        car: {
            "left_start": False,
            "laps": 0,
            "lap_times": [],
            "start_sec": None,
            "last_lap_sec": None,
        }
        for car in cars
    }

    with AnyReader([bag_path]) as reader:
        connections = [c for c in reader.connections if c.topic in topics]
        if not connections:
            available = sorted({c.topic for c in reader.connections})
            raise RuntimeError(
                f"None of {topics} found in bag.\nAvailable topics: {available}"
            )

        for conn, timestamp_ns, rawdata in reader.messages(connections=connections):
            msg = reader.deserialize(rawdata, conn.msgtype)
            car = conn.topic.split("/")[1]
            t_sec = timestamp_ns * 1e-9

            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            dist = math.hypot(x - start_x, y - start_y)

            st = state[car]
            if st["start_sec"] is None:
                st["start_sec"] = t_sec

            if dist > radius:
                st["left_start"] = True
            elif st["left_start"] and dist <= radius:
                ref_sec = st["start_sec"] if st["last_lap_sec"] is None else st["last_lap_sec"]
                dt = t_sec - ref_sec
                if dt >= min_lap_sec:
                    st["laps"] += 1
                    st["lap_times"].append(dt)
                    st["last_lap_sec"] = t_sec
                    st["left_start"] = False

    return state


def main():
    parser = argparse.ArgumentParser(
        description="Count laps for secondary cars from a ROS 2 bag."
    )
    parser.add_argument(
        "bag_path",
        type=Path,
        help="Path to ROS 2 bag directory (e.g., final_exam/bags/sepang_4cars_20261215_002448)",
    )
    parser.add_argument("--start-x", type=float, default=30.05)
    parser.add_argument("--start-y", type=float, default=0.57)
    parser.add_argument("--radius", type=float, default=3.0)
    parser.add_argument("--min-lap-sec", type=float, default=40.0)
    args = parser.parse_args()

    results = count_laps_from_bag(
        bag_path=args.bag_path,
        start_x=args.start_x,
        start_y=args.start_y,
        radius=args.radius,
        min_lap_sec=args.min_lap_sec,
    )

    print(f"\nSecondary Car Lap Summary ({args.bag_path}):")
    print("-" * 60)
    for car, st in results.items():
        times_str = ", ".join(f"{t:.2f}s" for t in st["lap_times"]) if st["lap_times"] else "none"
        fastest = f"{min(st['lap_times']):.2f}s" if st["lap_times"] else "N/A"
        print(f"{car:14s} | Laps: {st['laps']:2d} | Fastest: {fastest:8s} | Times: [{times_str}]")


if __name__ == "__main__":
    main()
