#!/usr/bin/env python3
"""Find static obstacles close to the lidar (e.g. frame posts) and print their angles.

Collects /scan for a few seconds, keeps every point within [min_range, max_range],
groups neighbouring angles into clusters and prints each cluster as
start/end angle (degrees, laser frame, CCW, 0 = forward) plus a ready-to-paste
ignore_angles string.

Usage (robot standing still, nothing else near it):
    python3 find_posts.py                     # defaults: 0.3 .. 0.8 m, 5 s
    python3 find_posts.py --max-range 1.0 --duration 10 --margin 2
Tip: start the lidar with mask_corner_posts:=false to see the raw post positions,
or with the mask on to see what still leaks through.
"""
import argparse
import math
from collections import Counter

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class PostFinder(Node):
    def __init__(self, args):
        super().__init__('find_posts')
        self.args = args
        self.hits = Counter()      # angle bin (0.5 deg) -> hit count
        self.dists = {}            # angle bin -> list of ranges
        self.scans = 0
        self.create_subscription(LaserScan, args.topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        self.scans += 1
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < self.args.min_range or r > self.args.max_range:
                continue
            a = math.degrees(msg.angle_min + i * msg.angle_increment)
            a = (a + 180.0) % 360.0 - 180.0
            b = round(a * 2) / 2.0
            self.hits[b] += 1
            self.dists.setdefault(b, []).append(r)


def cluster(bins, gap):
    bins = sorted(bins)
    if not bins:
        return []
    groups = [[bins[0]]]
    for b in bins[1:]:
        if b - groups[-1][-1] <= gap:
            groups[-1].append(b)
        else:
            groups.append([b])
    # merge across +-180
    if len(groups) > 1 and (groups[0][0] + 360.0) - groups[-1][-1] <= gap:
        groups[0] = groups.pop() + groups[0]
    return groups


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/scan')
    p.add_argument('--min-range', type=float, default=0.3, help='m')
    p.add_argument('--max-range', type=float, default=0.8, help='m')
    p.add_argument('--duration', type=float, default=5.0, help='s')
    p.add_argument('--min-ratio', type=float, default=0.2,
                   help='bin must be hit in at least this share of scans (filters noise)')
    p.add_argument('--margin', type=float, default=1.0, help='deg added to each side')
    args = p.parse_args()

    rclpy.init()
    node = PostFinder(args)
    end = node.get_clock().now().nanoseconds + int(args.duration * 1e9)
    while rclpy.ok() and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.scans == 0:
        print(f'No scans received on {args.topic}')
        return
    good = [b for b, n in node.hits.items() if n >= args.min_ratio * node.scans]
    groups = cluster(good, gap=1.5)

    print(f'\n{node.scans} scans, {len(groups)} cluster(s) within '
          f'{args.min_range}-{args.max_range} m:\n')
    flat = []
    for g in groups:
        s, e = g[0], g[-1]
        ds = [d for b in g for d in node.dists[b]]
        hits = sum(node.hits[b] for b in g) / node.scans
        print(f'  {s:7.1f} deg .. {e:7.1f} deg   width {((e - s) % 360):4.1f} deg   '
              f'dist {min(ds):.3f}-{max(ds):.3f} m   ({hits:.1f} pts/scan)')
        flat += [round(s - args.margin, 1), round(e + args.margin, 1)]
    if flat:
        print('\nignore_angles:="' + ','.join(f'{v:g}' for v in flat) + '"')


if __name__ == '__main__':
    main()
