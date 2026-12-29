"""Generate local credentials once without printing or overwriting them."""
import argparse
import json
from pathlib import Path
from secrets import token_hex


def generate(directory: Path):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    # File-backed Compose secrets keep host permissions for unprivileged container users.
    def save(name, value):
        path = directory / name
        path.write_text(value)
        path.chmod(0o644)  # Protected on the host by the private parent directory.

    for name in ('db_password', 'app_password'):
        save(name, token_hex(32))
    users = {role: dict(role=role, token=token_hex(32)) for role in ('viewer', 'operator', 'admin', 'gateway')}
    save('actors.json', json.dumps(users))
    save('relay.json', json.dumps({name: users[name] for name in ('viewer', 'gateway')}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    generate(parser.parse_args().directory)
