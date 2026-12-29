"""Generate local credentials once without printing or overwriting them."""
import argparse
import json
from pathlib import Path
from secrets import token_hex


def save(directory, name, value):
    path = directory / name
    with path.open('x') as output:
        output.write(value)
    # File-backed secrets keep host permissions for unprivileged container users.
    path.chmod(0o644)


def monitoring(directory):
    if not directory.is_dir() or directory.stat().st_mode & 0o077:
        raise ValueError('private credentials directory required')
    for name in ('metrics_token', 'grafana_password'):
        if not (directory / name).exists():
            save(directory, name, token_hex(32))


def generate(directory: Path):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name in ('db_password', 'app_password'):
        save(directory, name, token_hex(32))
    users = {role: dict(role=role, token=token_hex(32)) for role in ('viewer', 'operator', 'admin', 'gateway')}
    save(directory, 'actors.json', json.dumps(users))
    monitoring(directory)
    save(directory, 'relay.json', json.dumps({name: users[name] for name in ('viewer', 'gateway')}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--monitor', action='store_true')
    args = parser.parse_args()
    (monitoring if args.monitor else generate)(args.directory)
