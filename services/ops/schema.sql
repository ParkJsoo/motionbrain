-- Installed once by the database owner on a fresh, dedicated PostgreSQL volume.
CREATE SCHEMA ops;
GRANT USAGE ON SCHEMA ops TO ops_writer;
SET search_path TO ops;

CREATE TABLE runtime (
    singleton boolean PRIMARY KEY CHECK (singleton),
    instance uuid,
    schema_version integer NOT NULL
);
INSERT INTO runtime VALUES (true, NULL, 1);

GRANT SELECT ON runtime TO ops_writer;
GRANT UPDATE (instance) ON runtime TO ops_writer;
