SET search_path TO ops;

INSERT INTO devices VALUES ('arm_a','고정 팔 A','simulation'), ('arm_b','고정 팔 B','simulation');
CREATE TABLE cell_site (
    singleton boolean PRIMARY KEY DEFAULT true CHECK (singleton),
    run_id uuid NOT NULL UNIQUE,
    epoch uuid NOT NULL,
    cursor bigint NOT NULL DEFAULT 0
);
CREATE TABLE production_orders (
    code text PRIMARY KEY CHECK (code ~ '^[A-Z0-9][A-Z0-9-]{0,23}$'),
    recipe text NOT NULL CHECK (recipe IN ('standard','paired')),
    priority integer NOT NULL CHECK (priority IN (0,1)),
    position bigint GENERATED ALWAYS AS IDENTITY UNIQUE,
    step integer NOT NULL DEFAULT 1 CHECK (step IN (1,2)),
    version integer NOT NULL DEFAULT 0,
    status text NOT NULL DEFAULT 'queued' CHECK (status IN
        ('queued','assigned','running','cancelling','unresolved','completed','cancelled','aborted'))
);
CREATE TABLE production_steps (
    code text REFERENCES production_orders,
    step integer NOT NULL,
    required_arm text REFERENCES devices,
    job_id uuid UNIQUE REFERENCES jobs,
    arm text REFERENCES devices,
    generation bigint GENERATED ALWAYS AS IDENTITY UNIQUE,
    consumed_at timestamptz,
    released_at timestamptz,
    PRIMARY KEY(code, step),
    CHECK ((arm IS NULL) = (job_id IS NULL)),
    CHECK (required_arm IS NULL OR required_arm = arm)
);
-- A single inspection fixture, reserved together with a specific arm.
CREATE UNIQUE INDEX fixture_owner ON production_steps ((true)) WHERE job_id IS NOT NULL AND released_at IS NULL;
CREATE UNIQUE INDEX arm_owner ON production_steps (arm) WHERE job_id IS NOT NULL AND released_at IS NULL;
CREATE TABLE production_events (
    cursor bigint PRIMARY KEY,
    code text REFERENCES production_orders,
    version integer NOT NULL,
    step integer NOT NULL,
    job_id uuid REFERENCES jobs,
    actor text NOT NULL,
    status text NOT NULL,
    reason text NOT NULL,
    detail jsonb NOT NULL,
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    UNIQUE(code,version)
);
CREATE TABLE production_requests (
    key uuid PRIMARY KEY,
    actor text NOT NULL,
    body jsonb NOT NULL,
    receipt jsonb NOT NULL
);
GRANT SELECT,INSERT ON cell_site,production_orders,production_steps,production_events,production_requests TO ops_writer;
GRANT UPDATE(epoch,cursor) ON cell_site TO ops_writer;
GRANT UPDATE(status,version,step) ON production_orders TO ops_writer;
GRANT UPDATE(job_id,arm,consumed_at,released_at) ON production_steps TO ops_writer;
