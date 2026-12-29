"""Read-only operational analysis. No frame bytes, clock inference or device access."""
from .store import require


# A retry requests a future assignment. The event retains the previous
# attempt number for navigation, but cannot amend its intervention evidence.
ATTEMPT_EVIDENCE = """
    bool_or((e.payload->>'intervention')::boolean) FILTER (WHERE e.kind <> 'retry') AS manual,
    bool_or(e.kind='output') AS has_output
"""


def statistics(db):
    # Collapse every attempt once before grouping. Multiple detectors are a separate
    # cohort, not repeated credits for the same outcome.
    return db.execute(f"""
        WITH samples AS (
            SELECT d.source, d.id AS device, d.label, a.job_id, a.number,
                coalesce(a.outcome, j.state) AS terminal,
                bool_or(e.kind='hold') AS held_once,
                bool_or(e.kind='interrupt') AS unresolved_once,
                {ATTEMPT_EVIDENCE},
                count(*) FILTER (WHERE e.kind='command') AS commands,
                count(*) FILTER (WHERE e.kind='observation') AS observations,
                CASE count(DISTINCT e.payload#>>'{{detection,modelSha256}}')
                  WHEN 0 THEN 'none' WHEN 1 THEN max(e.payload#>>'{{detection,modelSha256}}')
                  ELSE 'multiple' END AS model
            FROM attempts a JOIN jobs j ON j.id=a.job_id JOIN devices d ON d.id=j.device_id
            JOIN events e ON e.job_id=a.job_id AND e.attempt=a.number
            GROUP BY d.id,a.job_id,a.number,j.state)
        SELECT source,device,label,model,count(*) AS attempts,
            count(*) FILTER (WHERE terminal='succeeded') AS succeeded,
            count(*) FILTER (WHERE terminal='failed') AS failed,
            count(*) FILTER (WHERE terminal='aborted') AS aborted,
            count(*) FILTER (WHERE terminal='not_started') AS not_started,
            count(*) FILTER (WHERE terminal='held') AS held,
            count(*) FILTER (WHERE terminal='unresolved') AS unresolved,
            count(*) FILTER (WHERE terminal IN ('assigned','checking','running')) AS ongoing,
            count(*) FILTER (WHERE held_once) AS had_hold,
            count(*) FILTER (WHERE unresolved_once) AS had_unknown,
            count(*) FILTER (WHERE manual) AS interventions,
            count(*) FILTER (WHERE manual IS NULL) AS intervention_unreported,
            count(*) FILTER (WHERE terminal='succeeded' AND NOT has_output) AS success_without_output,
            sum(commands)::bigint AS commands, sum(observations)::bigint AS observations
        FROM samples GROUP BY GROUPING SETS ((source),(source,device,label),(source,model))
        ORDER BY source,device NULLS FIRST,model NULLS FIRST
        """).fetchall()


def stop_context(db, job_id):
    """First and latest stop, even if no command exists. Context is not causal evidence."""
    return db.execute("""
        WITH boundaries AS (
            SELECT min(id) AS first, max(id) AS last FROM events
            WHERE job_id=%s AND kind IN ('hold','interrupt','skip','abort','fail'))
        SELECT e.id::text AS event_id, e.attempt, e.kind, e.payload->>'reason' AS reason,
               e.recorded_at, s.id::text AS stage_id, s.payload->>'name' AS stage,
               s.payload->>'decision' AS decision,
               ARRAY(SELECT DISTINCT ON (o.payload->>'camera') jsonb_build_object(
                     'camera',o.payload->>'camera','event_id',o.id::text,
                     'frame_id',o.payload->>'frame_id','observed_at',o.payload->>'observed_at')
                     FROM events o WHERE o.job_id=e.job_id AND o.attempt=e.attempt
                     AND o.kind='observation' AND o.id<e.id AND o.payload->>'stage_id'=s.id::text
                     ORDER BY o.payload->>'camera',o.id DESC) AS observations
        FROM boundaries b JOIN events e ON e.id IN (b.first,b.last)
        LEFT JOIN LATERAL (
            SELECT id,payload FROM events WHERE job_id=e.job_id AND attempt=e.attempt
              AND id<e.id AND kind IN ('check','start','stage') ORDER BY id DESC LIMIT 1
        ) s ON s.payload->>'kind'='stage'
        ORDER BY e.id
    """, (job_id,)).fetchall()


def report(db, job_id, before):
    if job_id:
        require(db.execute('SELECT 1 FROM jobs WHERE id=%s', (job_id,)).fetchone(), 'job_missing', 404)
    page = db.execute("""
        SELECT c.command_id,j.id AS job_id,j.title,d.id AS device,d.source,e.attempt,
               s.id::text AS stage_id,s.payload->>'name' AS stage,e.id::text AS event_id,
               e.recorded_at,e.payload->>'observed_at' AS observed_at,e.payload->>'phase' AS phase,
               e.payload->'frames' AS frames,o.payload-'stage_id'-'kind'-'command_id' AS output,
               o.recorded_at AS output_recorded_at,
               CASE WHEN pg_input_is_valid(o.payload->>'observed_at', 'timestamptz')
                      AND pg_input_is_valid(e.payload->>'observed_at', 'timestamptz')
                    THEN extract(epoch FROM ((o.payload->>'observed_at')::timestamptz -
                                             (e.payload->>'observed_at')::timestamptz))*1000
               END AS output_ms
        FROM commands c JOIN jobs j ON j.id=c.job_id JOIN devices d ON d.id=j.device_id
        JOIN events e ON e.id=c.evidence JOIN events s ON s.id=(e.payload->>'stage_id')::bigint
        LEFT JOIN events o ON o.id=c.output_event
        WHERE (%s::uuid IS NULL OR j.id=%s) AND (%s::bigint IS NULL OR e.id<%s)
        ORDER BY e.id DESC LIMIT 21""", (job_id, job_id, before, before)).fetchall()
    rows = page[:20]
    if rows:
        attach_frames(db, rows)
    queued = db.execute("SELECT count(*) AS n FROM jobs WHERE state='queued'").fetchone()['n']
    return dict(as_of=db.execute('SELECT transaction_timestamp() AS t').fetchone()['t'],
                job_id=job_id, stops=stop_context(db, job_id) if job_id else [],
                statistics=statistics(db), queued=queued, rows=rows, more=len(page)>20)


def attach_frames(db, rows):
    # Older records can show context only, never an inferred model input.
    frames = db.execute("""
        SELECT c.id::text AS command_event, o.id::text AS event_id, o.recorded_at,
            o.payload->>'camera' AS camera, o.payload->>'frame_id' AS frame_id,
            o.payload->>'image_sha256' AS image_sha256,
            o.payload#>>'{detection,modelSha256}' AS model,
            o.payload->>'observed_at' AS observed_at,
            extract(epoch FROM ((o.payload->>'observed_at')::timestamptz -
                                (c.payload->>'observed_at')::timestamptz))*1000 AS offset_ms,
            count(*) OVER (PARTITION BY c.id,o.payload->>'camera') AS candidates
        FROM events c JOIN events o ON o.job_id=c.job_id AND o.attempt=c.attempt
          AND o.kind='observation' AND o.id<c.id
          AND o.payload->>'stage_id'=c.payload->>'stage_id'
          AND CASE WHEN pg_input_is_valid(o.payload->>'observed_at', 'timestamptz')
                    AND pg_input_is_valid(c.payload->>'observed_at', 'timestamptz')
                  THEN (o.payload->>'observed_at')::timestamptz <= (c.payload->>'observed_at')::timestamptz
              END
          AND (c.payload->'frames' IS NULL OR
               c.payload->'frames'->>(o.payload->>'camera')=o.id::text)
        WHERE c.id=ANY(%s)""", ([int(row['event_id']) for row in rows],)).fetchall()
    index = {row['event_id']: row for row in rows}
    for row in rows:
        row.update(side=None, near=None, ambiguous=[], explicit=bool(row.pop('frames')))
    for frame in frames:
        row = index[frame.pop('command_event')]
        camera = frame.pop('camera')
        if frame.pop('candidates') == 1:
            row[camera] = frame
        elif camera not in row['ambiguous']:
            row['ambiguous'].append(camera)
