#!/usr/bin/python3
"""Generate identical approaches followed by a right turn or straight on seed 2664."""
import math
from pathlib import Path
import sys


def path(turn):
    # 3 s warm-up, 2 m/s^2 acceleration, 1 m/s cruise, brake, 2 s stationary.
    # The wall ends at (9.3, -0.7). A 1 m radius arc exits at x=9.95.
    length = 11.0
    for i in range(331):
        t = min(max(i/20 - 3, 0.), length + 0.5)
        if t < 0.5:
            s = t*t
        elif t > length:
            s = length - (length + .5 - t)**2
        else:
            s = t - .25
        x = 2.5 + s
        if not turn or x <= 8.95:
            yield x, 0, 0
        else:
            arc = min(x - 8.95, math.pi/2)
            yield 8.95 + math.sin(arc), math.cos(arc) - 1 - (x - 8.95 - arc), -arc


if __name__ == '__main__':
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for case in ('straight', 'right'):
        with (out / (case + '.txt')).open('w') as file:
            for pose in path(case == 'right'):
                print(*pose, file=file)
