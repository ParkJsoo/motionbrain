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


def generate(directory: Path):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name in ('db_password', 'app_password'):
        save(directory, name, token_hex(32))
    users = {role: dict(role=role, token=token_hex(32)) for role in ('operator', 'admin')}
    save(directory, 'actors.json', json.dumps(users))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    generate(parser.parse_args().directory)
