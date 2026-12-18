# Fetch demo (throwaway, 2026-12-18)

Quick test of the whole loop from existing nodes, not the real return code:
fetch a ball (fast retrieval settings) -> turn in steps to find the nearest person
(YOLO boxes) -> drive to about 1 m -> open the arm and back off -> wait for the throw -> repeat.

Needs running: camera, `ball_detector_node`, `arm_node`, and `base_node` started with
`-p voltage_cap:=5.4 -p max_rpm:=467 -p rpm_ramp:=300` (firmware V4.2).

    bash scripts/fetch_demo/play_fetch.sh 10     # up to 10 rounds
    bash scripts/fetch_demo/fetch.sh             # one fetch + return
    python3 scripts/fetch_demo/return_to_me.py   # just the return (source env.sh first)

Logs go to ~/tennisbot_logs/fetch_demo/. Stop with Ctrl-C; base_node stops the
wheels when commands stop.

Known limits: goes to whoever is biggest in view (no high-five cue, no lock on one
person); distance from the feet row uses horizon_y_px 432, which is off since the camera
tilted; up close the low camera sees only legs and the detector drops out.
