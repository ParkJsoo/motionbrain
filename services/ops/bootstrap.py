"""Generate local credentials once without printing or overwriting them."""
import argparse
import json
from pathlib import Path
from secrets import token_hex


def generate(directory: Path):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name in ('db_password', 'app_password'):
        (directory / name).write_text(token_hex(32))
    users = {role: dict(role=role, token=token_hex(32)) for role in ('viewer', 'operator', 'admin', 'gateway')}
    (directory / 'actors.json').write_text(json.dumps(users))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    generate(parser.parse_args().directory)
