"""Authenticate operators for the local robot console."""
from contextlib import asynccontextmanager, contextmanager
import hmac
import json
from pathlib import Path
import re
from uuid import uuid4

from fastapi import FastAPI, HTTPException, Request, Response
import psycopg

SECRETS = Path('/run/secrets')


def credentials():
    users = json.loads((SECRETS / 'actors').read_text())
    identities = {}
    for actor, account in users.items():
        token, role = account['token'], account['role']
        if (not re.fullmatch('[A-Za-z0-9_-]{1,64}', actor) or actor == 'system'
                or role not in ('admin', 'operator', 'viewer', 'gateway') or token in identities
                or not re.fullmatch('[0-9a-f]{64}', token)):
            raise ValueError('invalid operator configuration')
        identities[token] = (actor, role)
    if not any(role == 'admin' for _, role in identities.values()):
        raise ValueError('missing administrator')
    return {key: user for key, user in identities.items() if user[1] != 'gateway'}


@contextmanager
def database():
    try:
        with psycopg.connect(host='db', dbname='motionbrain', user='ops_writer',
                             password=(SECRETS / 'app_password').read_text().strip(),
                             connect_timeout=3,
                             options='-c search_path=ops -c statement_timeout=5000 -c lock_timeout=3000') as db:
            yield db
    except (psycopg.Error, OSError):
        raise HTTPException(503, 'storage_unavailable') from None


@asynccontextmanager
async def lifespan(app):
    app.state.users = credentials()
    app.state.instance = uuid4()
    with database() as db:
        if db.execute('UPDATE runtime SET instance=%s WHERE singleton AND schema_version=1',
                      (app.state.instance,)).rowcount != 1:
            raise RuntimeError('operator database unavailable')
    yield


app = FastAPI(lifespan=lifespan, openapi_url=None, docs_url=None, redoc_url=None)


def require_current():
    with database() as db:
        if not db.execute('SELECT 1 FROM runtime WHERE singleton AND schema_version=1 AND instance=%s',
                          (app.state.instance,)).fetchone():
            raise HTTPException(503, 'inactive_server')


@app.get('/readyz')
def ready():
    require_current()
    return {'ready': True}


@app.get('/v1/me')
def identity(request: Request, response: Response):
    response.headers['Cache-Control'] = 'no-store'
    headers = request.headers.getlist('authorization')
    if len(headers) == 1 and headers[0].isascii():
        for token, (actor, role) in request.app.state.users.items():
            if hmac.compare_digest(headers[0], 'Bearer ' + token):
                require_current()
                return {'actor': actor, 'role': role}
    raise HTTPException(401, 'unauthorized', headers={'WWW-Authenticate': 'Bearer'})
