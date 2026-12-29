"""Offline transfer of trusted operations archives into a fresh Compose project."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from uuid import uuid4

from .bootstrap import generate

ROOT = Path(__file__).resolve().parent


def compose(project, *args, env, recovering=False, **streams):
    if not re.fullmatch('[a-z0-9][a-z0-9_-]*', project):
        raise ValueError('invalid project name')
    cmd = ['docker', 'compose', '-p', project, '-f', str(ROOT / 'compose.yaml')]
    if recovering:
        cmd.extend(['-f', str(ROOT / 'restore.yaml')])
    return subprocess.run([*cmd, *args], env=env, check=True, **streams)


def checksum(stream):
    stream.seek(0)
    digest = hashlib.file_digest(stream, 'sha256').hexdigest()
    stream.seek(0)
    return digest


def backup(project, output, env):
    # Never expose a partial archive under the requested name, even on interruption.
    with tempfile.NamedTemporaryFile(dir=output.parent) as temp:
        compose(project, 'exec', '-T', 'db', 'pg_dump', '-U', 'postgres', '-d', 'motionbrain',
                '-Fc', '--schema=ops', '--strict-names', env=env, stdout=temp)
        temp.flush()
        os.fsync(temp.fileno())
        digest = checksum(temp)
        compose(project, 'exec', '-T', 'db', 'pg_restore', '--file=/dev/null', env=env, stdin=temp)
        os.link(temp.name, output)
        return digest


def restore(archive, expected, env, project):
    directory = Path(env['OPS_SECRETS'])
    if not directory.is_absolute():
        raise ValueError('OPS_SECRETS must be absolute')
    with tempfile.TemporaryFile() as temp:
        with archive.open('rb') as source:
            shutil.copyfileobj(source, temp)
        if checksum(temp) != expected:
            raise ValueError('archive checksum mismatch')
        used = compose(project, 'ps', '-aq', env=env, stdout=subprocess.PIPE).stdout.strip()
        volumes = subprocess.check_output(['docker', 'volume', 'ls', '-q'], env=env).decode().splitlines()
        if used or project + '_data' in volumes:
            raise ValueError('destination must be unused')
        generate(directory)
        compose(project, 'up', '--no-recreate', '-d', '--wait', '--wait-timeout', '90', 'db',
                env=env, recovering=True)
        compose(project, 'exec', '-T', 'db', 'pg_restore', '-U', 'postgres', '-d', 'motionbrain',
                '--single-transaction', '--exit-on-error', '--no-owner', env=env, stdin=temp)
        compose(project, 'exec', '-T', 'db', 'psql', '-X', '-U', 'postgres', '-d', 'motionbrain',
                '-v', 'ON_ERROR_STOP=1', '-1', '-f', '/opt/decisions.sql', env=env,
                stdout=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True, dest='command')
    save = commands.add_parser('backup')
    save.add_argument('archive', type=Path)
    load = commands.add_parser('restore')
    load.add_argument('archive', type=Path)
    load.add_argument('sha256')
    args = parser.parse_args()
    if args.command == 'backup':
        print(backup(os.environ['COMPOSE_PROJECT_NAME'], args.archive, os.environ))
    else:
        project = 'mbops-recovery-' + uuid4().hex
        print('COMPOSE_PROJECT_NAME=' + project, flush=True)
        restore(args.archive, args.sha256, os.environ, project)
        print('복원 완료. 새 프로젝트 이름으로 준비 상태와 작업 이력을 확인하세요.')


if __name__ == '__main__':
    main()
