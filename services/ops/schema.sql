-- Installed once by the database owner on a fresh, dedicated PostgreSQL volume.
\getenv app_password OPS_APP_PASSWORD
CREATE ROLE ops_writer LOGIN PASSWORD :'app_password';
REVOKE ALL ON DATABASE motionbrain FROM PUBLIC;
GRANT CONNECT ON DATABASE motionbrain TO ops_writer;
CREATE SCHEMA ops;
REVOKE ALL ON SCHEMA public FROM PUBLIC;
GRANT USAGE ON SCHEMA ops TO ops_writer;
SET search_path TO ops;

CREATE TABLE runtime (
    singleton boolean PRIMARY KEY CHECK (singleton),
    instance uuid,
    schema_version integer NOT NULL
);
INSERT INTO runtime VALUES (true, NULL, 1);

CREATE TABLE devices (
    id text PRIMARY KEY,
    label text NOT NULL,
    source text NOT NULL CHECK (source IN ('simulation', 'recording'))
);

CREATE TYPE job_state AS ENUM (
    'queued','assigned','checking','held','running','unresolved',
    'succeeded','failed','aborted','not_started'
);
CREATE TABLE jobs (
    id uuid PRIMARY KEY,
    title text NOT NULL,
    device_id text NOT NULL REFERENCES devices,
    state job_state NOT NULL DEFAULT 'queued',
    attempt integer NOT NULL DEFAULT 0,
    version integer NOT NULL DEFAULT 1,
    updated_at timestamptz NOT NULL DEFAULT clock_timestamp()
);
CREATE UNIQUE INDEX one_owner ON jobs(device_id)
    WHERE state IN ('assigned','checking','held','running','unresolved');
CREATE INDEX job_order ON jobs(updated_at DESC, id);

CREATE TABLE attempts (
    job_id uuid REFERENCES jobs,
    number integer CHECK (number > 0),
    assigned_by text NOT NULL,
    assigned_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    started_at timestamptz,
    ended_at timestamptz,
    outcome job_state,
    reason text,
    PRIMARY KEY (job_id, number)
);

-- This log is also the transaction receipt. Each mutation appends exactly one row.
CREATE TABLE events (
    id bigint GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    actor text NOT NULL,
    actor_role text NOT NULL,
    kind text NOT NULL,
    device_id text NOT NULL REFERENCES devices,
    job_id uuid REFERENCES jobs,
    attempt integer,
    version integer,
    state job_state,
    payload jsonb NOT NULL,
    request_key uuid UNIQUE,
    fingerprint text,
    FOREIGN KEY(job_id,attempt) REFERENCES attempts(job_id,number),
    UNIQUE(job_id,version)
);
CREATE INDEX event_stream ON events(job_id,id);
CREATE TABLE incidents (
    opened bigint PRIMARY KEY REFERENCES events,
    job_id uuid NOT NULL REFERENCES jobs,
    closed bigint REFERENCES events
);
CREATE UNIQUE INDEX one_incident ON incidents(job_id) WHERE closed IS NULL;
CREATE TABLE commands (
    command_id text PRIMARY KEY,
    job_id uuid NOT NULL REFERENCES jobs,
    evidence bigint UNIQUE NOT NULL REFERENCES events,
    output_event bigint UNIQUE REFERENCES events
);

GRANT SELECT ON ALL TABLES IN SCHEMA ops TO ops_writer;
GRANT INSERT ON devices,jobs,attempts,events,incidents,commands TO ops_writer;
GRANT UPDATE ON jobs,attempts,incidents TO ops_writer;
GRANT UPDATE (output_event) ON commands TO ops_writer;
GRANT UPDATE (instance) ON runtime TO ops_writer;

\ir decisions.sql
