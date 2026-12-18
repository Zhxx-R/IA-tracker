#!/usr/bin/python3
"""Run the recorded target path with a fresh tracker and private ROS master."""
import argparse
import csv
import io
import math
import os
from pathlib import Path
import socket
import subprocess
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=list('ABCDE'))
    parser.add_argument('source', type=Path, help='capture zip or target-only (x y yaw) text file at 20 Hz')
    parser.add_argument('out', type=Path, help='new directory for trace and ROS logs')
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--seed', type=int, default=2027)
    parser.add_argument('--angle', type=float, default=100.)
    parser.add_argument('--reserve', type=float, default=50.)
    parser.add_argument('--range', type=float, default=18.)
    parser.add_argument('--no-braking', action='store_true', help='ablate the mode E braking cost')
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    if args.source.suffix == '.zip':
        with zipfile.ZipFile(args.source) as z, z.open('truth.csv') as data:
            rows = [(r['qx'], r['qy'], r['qyaw_rad']) for r in csv.DictReader(io.TextIOWrapper(data))]
    else:
        rows = [line.split() for line in args.source.read_text().splitlines()]
    if args.seconds:
        rows = rows[:int(20 * args.seconds)]
    if not rows or any(len(row) != 3 or not all(math.isfinite(float(x)) for x in row) for row in rows):
        parser.error('expected nonempty finite x y yaw rows')
    path = out / 'target.txt'
    path.write_text(''.join(' '.join(r) + '\n' for r in rows))
    trace = out / 'trace.csv'
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = str(s.getsockname()[1])
    env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:' + port,
               ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1', ROS_HOME=str(out / 'ros'),
               ROS_LOG_DIR=str(out / 'log'), OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1')
    cmd = ['roslaunch', '-p', port, 'simulator', 'replay.launch', 'mode:=' + args.mode,
           'input:=' + str(path), 'trace:=' + str(trace), 'seed:=' + str(args.seed)]
    cmd.extend(['angle:=' + str(args.angle), 'reserve:=' + str(args.reserve), 'range:=' + str(args.range)])
    cmd.append('braking:=' + str(not args.no_braking).lower())
    with (out / 'launch.log').open('w') as log:
        subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, check=True)
    with trace.open() as data:
        actual = list(csv.DictReader(data))
    if len(actual) != len(rows) or not any(float(r['v']) != 0 for r in actual):
        raise RuntimeError('incomplete replay or inactive tracker, see ' + str(out))
    for sample, (x, y, yaw) in zip(actual, rows):
        err = math.hypot(float(sample['qx']) - float(x), float(sample['qy']) - float(y))
        dyaw = math.remainder(float(sample['qyaw']) - float(yaw), 2*math.pi)
        if err > 1e-6 or abs(dyaw) > 1e-6:
            raise RuntimeError('target differs from input in ' + str(out))
    print(out, len(actual), 'ticks, lost', sum(int(r['lost']) for r in actual) / 20, 's')


if __name__ == '__main__':
    main()
