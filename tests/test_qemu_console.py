import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from scripts.probe_link_qemu import connect
from scripts.qemu_console import connect_uart


_GUEST = """import socket
with socket.socket(socket.AF_UNIX) as server:
    server.bind("console.sock")
    server.listen()
    for reply in (b"ready", b"reconnected"):
        peer, _ = server.accept()
        with peer:
            peer.sendall(reply)
"""


@unittest.skipUnless(sys.platform == "linux", "requires Linux Unix sockets and procfs")
class QemuConsoleTests(unittest.TestCase):
    def test_long_workspace_allows_initial_connection_and_reconnect(self):
        with TemporaryDirectory() as scratch:
            workspace = Path(scratch) / ("long-workspace-" * 8)
            workspace.mkdir()
            address = workspace / "console.sock"
            self.assertGreater(len(os.fsencode(address)), 107)
            with subprocess.Popen([sys.executable, "-c", _GUEST], cwd=workspace) as guest:
                try:
                    with connect_uart(address, guest) as wire, wire.makefile("rb") as stream:
                        self.assertEqual(stream.read(), b"ready")
                    with connect(address) as wire, wire.makefile("rb") as stream:
                        self.assertEqual(stream.read(), b"reconnected")
                    self.assertEqual(guest.wait(timeout=2), 0)
                finally:
                    if guest.poll() is None:
                        guest.kill()
