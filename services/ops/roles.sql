\getenv app_password OPS_APP_PASSWORD
CREATE ROLE ops_writer LOGIN PASSWORD :'app_password';
REVOKE ALL ON DATABASE motionbrain FROM PUBLIC;
GRANT CONNECT ON DATABASE motionbrain TO ops_writer;
REVOKE ALL ON SCHEMA public FROM PUBLIC;
