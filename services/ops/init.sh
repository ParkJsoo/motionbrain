#!/bin/sh
set -eu
export OPS_APP_PASSWORD="$(cat /run/secrets/app_password)"
set -- -f /opt/roles.sql
if [ "${OPS_RESTORE:-0}" != 1 ]; then
    set -- "$@" -f /opt/schema.sql
fi
psql -X --username "$POSTGRES_USER" --dbname "$POSTGRES_DB" -v ON_ERROR_STOP=1 --single-transaction "$@"
