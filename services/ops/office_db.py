"""Own the local database of a single simulated world; never use an operations DSN."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import subprocess
from uuid import UUID, uuid4

from .bootstrap import generate
from .dispatch import Ledger


class LocalDB:
    marker: str
    project: str
    overlay: str
    ledger_type: type
    exists_query: str

    def __init__(self, root):
        self.root = Path(root).resolve()
        self.new = not self.root.exists()
        if self.new:
            generate(self.root)
            (self.root / self.marker).write_text(json.dumps(dict(run=uuid4().hex, path=str(self.root))))
        if self.root.stat().st_mode & 0o077 or self.root.stat().st_uid != os.getuid():
            raise ValueError("private directory required")
        world = json.loads((self.root / self.marker).read_text())
        if world["path"] != str(self.root):
            raise ValueError("moved or copied world")
        self.run = UUID(hex=world["run"])

    def compose(self, *args):
        return subprocess.check_output(
            ["docker", "compose", "-p", self.project + self.run.hex,
             "-f", "compose.yaml", "-f", self.overlay, *args],
            cwd=Path(__file__).parent, env={**os.environ, "OPS_SECRETS": str(self.root),
                                            "COMPOSE_PROFILES": ""}, text=True, timeout=120)

    @contextmanager
    def open(self):
        with (self.root / self.marker).open() as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            try:
                self.compose("up", "-d", "--wait", "--wait-timeout", "60", "db")
                host, port = self.compose("port", "db", "5432").strip().rsplit(":", 1)
                if host != "127.0.0.1":
                    raise RuntimeError("loopback database required")
                ledger = self.ledger_type(self.root, int(port), self.run)
                if not self.new:
                    with ledger.connect() as db:
                        if not db.execute(self.exists_query, (self.run,)).fetchone():
                            raise RuntimeError("missing original ledger")
                ledger.start()
                self.new = False
                yield ledger
            finally:
                self.compose("stop", "db")


class OfficeDB(LocalDB):
    marker = "world"
    project = "mb-office-"
    overlay = "fleet-compose.yaml"
    ledger_type = Ledger
    exists_query = "SELECT 1 FROM fleet_runs WHERE run_id=%s"
