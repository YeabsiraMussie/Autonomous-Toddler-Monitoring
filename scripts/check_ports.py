#!/usr/bin/env python3
"""Check that the local ROS and Gazebo endpoints are available before launch."""
import os
import socket
from urllib.parse import urlparse


if __name__ == '__main__':
    held = []
    try:
        for port in (11311, 11425, 11426):
            probe = socket.socket()
            held.append(probe)
            probe.bind(('127.0.0.1', port))
            print('Loopback TCP port {} is available'.format(port))
        for variable in ('ROS_MASTER_URI', 'GAZEBO_MASTER_URI'):
            uri = urlparse(os.environ.get(variable, ''))
            if uri.hostname != '127.0.0.1' or uri.port not in (11425, 11426):
                raise SystemExit('Source the project Zsh session before launching')
    except OSError as error:
        raise SystemExit('Simulation preflight could not bind loopback TCP: {}'.format(error))
    finally:
        for probe in held:
            probe.close()
