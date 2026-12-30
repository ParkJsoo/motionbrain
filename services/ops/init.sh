#!/bin/sh
set -eu
export OPS_APP_PASSWORD="$(cat /run/secrets/app_password)"
psql -X --username "$POSTGRES_USER" --dbname "$POSTGRES_DB" -v ON_ERROR_STOP=1 --single-transaction -f /opt/roles.sql -f /opt/schema.sql
