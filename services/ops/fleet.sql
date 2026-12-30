-- One isolated Office world and at most one transport mission per run.
CREATE TABLE IF NOT EXISTS ops.fleet_runs (
    run_id uuid PRIMARY KEY,
    instance uuid NOT NULL,
    bridge uuid NOT NULL,
    map_hash text CHECK (map_hash ~ '^[0-9a-f]{64}$'),
    created_at timestamptz NOT NULL DEFAULT clock_timestamp()
);
CREATE TABLE IF NOT EXISTS ops.missions (
    mission_id uuid PRIMARY KEY,
    run_id uuid NOT NULL UNIQUE REFERENCES ops.fleet_runs,
    scenario_id text NOT NULL CHECK (scenario_id IN ('office_delivery','office_patrol')),
    version integer NOT NULL DEFAULT 1,
    state text NOT NULL CHECK (state IN ('queued','dispatching','accepted','executing',
        'cancel_pending','cancelled','succeeded','failed','rejected','held','unresolved','aborted')),
    request_id text UNIQUE,
    booking_id text,
    robot text CHECK (robot IN ('tinyRobot1','tinyRobot2')),
    cancel_id text UNIQUE,
    UNIQUE(run_id,booking_id)
);
CREATE TABLE IF NOT EXISTS ops.fleet_requests (
    request_key uuid PRIMARY KEY,
    actor text NOT NULL,
    action text NOT NULL,
    body jsonb NOT NULL,
    receipt jsonb NOT NULL,
    mission_id uuid NOT NULL REFERENCES ops.missions
);
CREATE TABLE IF NOT EXISTS ops.fleet_events (
    event_id bigint GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    mission_id uuid NOT NULL REFERENCES ops.missions,
    version integer NOT NULL,
    actor text NOT NULL,
    state text NOT NULL,
    reason text NOT NULL,
    evidence jsonb NOT NULL,
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    UNIQUE(mission_id,version)
);
GRANT SELECT,INSERT ON ops.fleet_runs,ops.missions,ops.fleet_requests,ops.fleet_events TO ops_writer;
GRANT UPDATE(instance,bridge,map_hash) ON ops.fleet_runs TO ops_writer;
GRANT UPDATE(state,version,request_id,booking_id,robot,cancel_id) ON ops.missions TO ops_writer;
