"""Forward a robot's received MAVLink datagrams to read-only local viewers."""

import socket


class MavlinkMirror:
    def __init__(self, ports):
        self._targets = tuple(("127.0.0.1", port) for port in dict.fromkeys(ports))
        if any(not 1 <= port <= 65535 for _, port in self._targets):
            raise ValueError("MAVLink mirror ports must be between 1 and 65535")
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)

    def send(self, datagram):
        for target in self._targets:
            try:
                self._sock.sendto(datagram, target)
            except OSError:
                # A congested viewer must never delay command ACKs or other viewers.
                continue

    def close(self):
        self._sock.close()
