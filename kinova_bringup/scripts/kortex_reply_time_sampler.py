#!/usr/bin/env python3
# Copyright (c) 2026 b»robotized Group
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Sample the reply time of the Kinova real-time port with tcpdump during a long run.

Every period, captures the UDP traffic on the real-time port for a short time and writes one
CSV line: frames to the robot, replies, and the time from a frame to the next reply. The driver
sees a reply only at read(), so it cannot measure this time. Needs root: run on the host with sudo.
"""

import argparse
import csv
from datetime import datetime
import statistics
import subprocess
import time


def capture(interface, robot_ip, port, seconds):
    """Return the times of the frames to the robot and of the replies, in seconds."""
    command = ['timeout', str(seconds), 'tcpdump', '-i', interface, '-n', '-tt', '-l', '-q',
               f'udp and host {robot_ip} and port {port}']
    output = subprocess.run(command, capture_output=True, text=True).stdout
    to_robot, replies = [], []
    for line in output.splitlines():
        fields = line.split()
        if len(fields) < 5 or fields[1] != 'IP':
            continue
        stamp, destination = float(fields[0]), fields[4].rstrip(':')
        (to_robot if destination == f'{robot_ip}.{port}' else replies).append(stamp)
    return to_robot, replies


def reply_times_us(to_robot, replies):
    """Time from each frame to the first reply after it, before the next frame."""
    times, j = [], 0
    for i, sent in enumerate(to_robot):
        next_frame = to_robot[i + 1] if i + 1 < len(to_robot) else float('inf')
        while j < len(replies) and replies[j] < sent:
            j += 1
        if j < len(replies) and replies[j] < next_frame:
            times.append((replies[j] - sent) * 1e6)
    return times


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='enp226s0')
    parser.add_argument('--robot-ip', default='192.168.1.10')
    parser.add_argument('--port', type=int, default=10001)
    parser.add_argument('--period', type=float, default=600.0, help='seconds between samples')
    parser.add_argument('--capture', type=float, default=1.0, help='seconds per sample')
    parser.add_argument(
        '--output', default=f'reply_time_{datetime.now().strftime("%Y-%m-%d_%H%M")}.csv')
    args = parser.parse_args()

    with open(args.output, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['time', 'frames_to_robot', 'replies', 'without_reply',
                         'reply_median_us', 'reply_p99_us', 'reply_max_us'])
        print(f'Writing {args.output} every {args.period:.0f} s. Stop with Ctrl+C.')
        try:
            while True:
                start = time.monotonic()
                to_robot, replies = capture(
                    args.interface, args.robot_ip, args.port, args.capture)
                times = sorted(reply_times_us(to_robot, replies))
                row = [datetime.now().isoformat(timespec='seconds'), len(to_robot), len(replies),
                       len(to_robot) - len(times)]
                if times:
                    row += [round(statistics.median(times)),
                            round(times[min(len(times) - 1, int(0.99 * len(times)))]),
                            round(times[-1])]
                writer.writerow(row)
                f.flush()
                print(', '.join(str(v) for v in row))
                time.sleep(max(0.0, args.period - (time.monotonic() - start)))
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
