#!/usr/bin/env python3
"""Check that the local ROS and Gazebo endpoints are available before launch."""
import os
import socket
from urllib.parse import urlparse


if __name__ == '__main__':
    held = []
    try:
        ports = []
        for variable in ('ROS_MASTER_URI', 'GAZEBO_MASTER_URI'):
            uri = urlparse(os.environ.get(variable, ''))
            if uri.scheme != 'http' or uri.hostname != '127.0.0.1' or not uri.port:
                raise SystemExit('Source the project Zsh session before launching')
            ports.append(uri.port)
        if len(set(ports + [11311])) != 3:
            raise SystemExit('Choose distinct simulation ports outside the default ROS port')
        for port in [11311] + ports:
            probe = socket.socket()
            held.append(probe)
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind(('127.0.0.1', port))
            probe.listen(1)
            print('Loopback TCP port {} is available'.format(port))
    except ValueError as error:
        raise SystemExit('Invalid simulation endpoint: {}'.format(error))
    except OSError as error:
        raise SystemExit('Simulation preflight could not bind loopback TCP: {}'.format(error))
    finally:
        for probe in held:
            probe.close()
