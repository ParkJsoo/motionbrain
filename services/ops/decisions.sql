-- Additive install for both new and existing operations volumes. Run as DB owner.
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
