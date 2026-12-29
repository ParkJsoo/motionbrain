-- Additive install for both new and existing operations volumes. Run as DB owner.
DO $$
BEGIN
    IF NOT EXISTS (SELECT 1 FROM ops.runtime WHERE singleton AND schema_version=1) THEN
        RAISE EXCEPTION 'Unsupported operations schema';
    END IF;
END $$;

CREATE TABLE IF NOT EXISTS ops.simulation_decisions (
    id bigint GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    request_key uuid NOT NULL UNIQUE,
    console_id uuid NOT NULL,
    actor text NOT NULL,
    actor_role text NOT NULL CHECK (actor_role IN ('admin','operator','viewer')),
    action jsonb NOT NULL,
    allowed boolean NOT NULL CHECK (allowed = (actor_role IN ('admin','operator')))
);
GRANT SELECT, INSERT ON ops.simulation_decisions TO ops_writer;

-- Only decisions submitted by a trusted relay belong to this stream.
CREATE TABLE IF NOT EXISTS ops.simulation_commands (
    decision_id bigint PRIMARY KEY REFERENCES ops.simulation_decisions(id)
);
CREATE TABLE IF NOT EXISTS ops.simulation_events (
    decision_id bigint REFERENCES ops.simulation_commands,
    position integer NOT NULL CHECK (position BETWEEN 1 AND 8),
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    phase text NOT NULL CHECK (phase IN ('applied','rejected','pending','active','gap','completed','interrupted')),
    step integer NOT NULL CHECK (step BETWEEN 0 AND 3),
    elapsed_ms bigint NOT NULL CHECK (elapsed_ms >= 0),
    detail text NOT NULL,
    cause_key uuid,
    PRIMARY KEY(decision_id, position)
);
CREATE TABLE IF NOT EXISTS ops.simulation_reviews (
    decision_id bigint REFERENCES ops.simulation_commands,
    stage text NOT NULL CHECK (stage IN ('acknowledged','action','resolved')),
    recorded_at timestamptz NOT NULL DEFAULT clock_timestamp(),
    actor text NOT NULL,
    note text NOT NULL,
    request_key uuid NOT NULL UNIQUE,
    PRIMARY KEY(decision_id, stage)
);
GRANT SELECT, INSERT ON ops.simulation_commands, ops.simulation_events, ops.simulation_reviews TO ops_writer;
