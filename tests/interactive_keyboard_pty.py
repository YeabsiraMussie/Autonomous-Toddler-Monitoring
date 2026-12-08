#!/usr/bin/env python3
"""Drive the terminal client through a PTY in a local, empty simulation."""
import errno
import json
import os
import pty
import select
import signal
import subprocess
import sys
import time
from pathlib import Path

import rospy
from std_msgs.msg import String


def await_event(test, timeout):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        if test():
            return
        time.sleep(.05)
    raise AssertionError('Timed out waiting for expected result')


class Terminal:
    def __init__(self, executable):
        self.master, slave = pty.openpty()
        self.process = subprocess.Popen([executable], stdin=slave, stdout=slave, stderr=slave)
        os.close(slave)
        self.log = ''

    def take(self):
        if select.select([self.master], [], [], .1)[0]:
            try:
                self.log += os.read(self.master, 65536).decode(errors='replace')
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
        return self.log

    def expect(self, text, timeout=9):
        await_event(lambda: text in self.take(), timeout)

    def send(self, value):
        os.write(self.master, value)

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        self.take()
        os.close(self.master)


def main():
    executable, path = sys.argv[1:]
    rospy.init_node('keyboard_pty_test', anonymous=True)
    state = []
    subscriber = rospy.Subscriber('/motion/status', String,
                                  lambda msg: state.append(json.loads(msg.data)), queue_size=20)
    def idle():
        return state and state[-1]['phase'] == 'idle' and not state[-1]['source'] and not state[-1]['latch']

    out = Path(path)
    await_event(idle, 20)
    for name in ('expiry', 'cancel', 'termination', 'watchdog', 'estop'):
        terminal = Terminal(executable)
        try:
            terminal.expect('Selected speed')
            time.sleep(.55)
            if name == 'expiry':
                terminal.send(b'+-')
                terminal.expect('Selected speed')
                for key in (b's', b'q', b'e', b'a', b'd'):
                    terminal.send(key)
                    time.sleep(.37)
                    terminal.expect(key.decode().upper() + ' disabled')
            terminal.send(b'W')
            terminal.expect('Pulse W')
            await_event(lambda: state[-1]['source'] == 'manual', 3)
            if name == 'expiry':
                terminal.expect('bounded input expired')
                await_event(idle, 12)
                terminal.send(b'\x1b')
            elif name == 'cancel':
                terminal.send(b' ')
                terminal.expect('keyboard cancel')
                await_event(idle, 12)
                terminal.send(b'\x1b')
            elif name == 'termination':
                terminal.process.send_signal(signal.SIGTERM)
                terminal.expect('keyboard exit')
                await_event(idle, 12)
            elif name == 'watchdog':
                terminal.process.kill()
                await_event(lambda: any(item['reason'] == 'timeout' for item in state), 6)
                await_event(idle, 12)
            elif name == 'estop':
                terminal.send(b'X')
                terminal.expect('keyboard E-stop')
                await_event(lambda: state[-1]['latch'] == 'estop', 7)
                terminal.send(b'W')
                terminal.expect('Movement refused')
                terminal.send(b'\x1b')
            terminal.process.wait(timeout=5)
        finally:
            terminal.close()
            (out / (name + '.txt')).write_text(terminal.log)
            (out / 'keyboard-status.json').write_text(json.dumps(state, indent=2))
    subscriber.unregister()


if __name__ == '__main__':
    main()
