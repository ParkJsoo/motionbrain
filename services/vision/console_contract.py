"""Exercise the real TypeScript adapter against a temporary loopback server."""
from pathlib import Path
import socket
import subprocess
import tempfile
import threading

import uvicorn

from .api import create_app
from .engine import Engine
from .test_api import crowded_output, graph, image


def check(directory: Path, crowded: bool) -> None:
    graph(directory, crowded_output() if crowded else None)
    engine = Engine(directory, 'ort-cpu')
    app = create_app(lambda: engine)
    server = uvicorn.Server(uvicorn.Config(app, access_log=False, log_level='warning'))
    with socket.socket() as listener:
        listener.bind(('127.0.0.1', 0))
        listener.listen()
        worker = threading.Thread(target=server.run, kwargs={'sockets': [listener]}, daemon=True)
        worker.start()
        try:
            for width, height in [(1920, 1080), (640, 480)]:
                expected = ('invalid' if width == 1920 else '64') if crowded else '2'
                subprocess.run(
                    ['node', '--experimental-strip-types', 'tests/vision.contract.ts',
                     str(listener.getsockname()[1]), str(width), expected],
                    cwd=Path(__file__).resolve().parents[2] / 'web/ops',
                    input=image((width, height), 'JPEG'), check=True, timeout=15)
        finally:
            server.should_exit = True
            worker.join(5)
            if worker.is_alive():
                raise RuntimeError('vision test server did not stop')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as root:
        for crowded in (False, True):
            check(Path(root), crowded)
