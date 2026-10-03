# Vertical handoff capture

Start the server and Xbox with the same launches as before. Capture is enabled
by default for `use_high_level:=true`. Start the server before pressing buttons.
The server prints `Flight diagnostics: <directory>`. Each server/drone execution
creates a new timestamp + UUID directory under `~/.ros/crazyflie_sessions/`.
No existing session is overwritten. No control/estimator parameters are written
by the diagnostic module and no logged measurement feeds back into control.

Files:
- `metadata.json`: schema, host, PID, start clocks, drone ID and server ROS configuration.
- `events.jsonl`: one event per line, including telemetry, outgoing CRTP packets,
  callback entry/exit (state and service results), parameter snapshot, Xbox button
  edges (raw axes, button indices), service requests and replies reflected in state.
- `summary.json`: host queue drops, writer errors and drain status, created on shutdown.

Stop normally with Ctrl+C after landing/killing; send the **whole session directory**
for analysis. Files are flushed every second. An abrupt process/power failure may
lose the last buffered records; missing summary means shutdown was incomplete.
Non-finite telemetry is represented as Python JSON NaN/Infinity if present.

## Timing and interpretation

All server records contain `unix_ns`, `monotonic_ns` and `seq`. Xbox events retain
source clocks and `source_seq` inside `source`, plus server receive clocks outside.
The provided launches assume both processes run on the same computer; source and
server monotonic timestamps must not be compared across different computers.
ROS transport latency is visible as the source/receive difference on the same host.
A gap in source sequence numbers indicates missing Xbox events (including startup
before subscriber connection). Button names/mapping are in the configuration event.

Telemetry includes raw Crazyflie `cf_timestamp_ms` (24-bit milliseconds, wraps
about every 4.66 hours). Unwrap per stream and align to host reception clocks;
reception time includes radio/queue latency and is not exact sampling time.
Blocks are not atomic with each other or with controller execution. Host `state`
is the server's state at reception, not a firmware state acknowledgement.

`crtp_sent` means cflib handed a packet to the link, **not** that the drone executed
it. Raw port/channel/hex are preserved for exact decoding, including HLC go_to,
notify, parameter writes, arming and emergency stop. RPYT packets also expose wire
angles and uint16. `althold_vz` is an interpretation valid only with althold active;
a zero field during KILL must not be interpreted in isolation as a flight request.

Vertical blocks remain at 20 ms (50 Hz). Auxiliary context/motors run at 100 ms
(10 Hz) to reserve bandwidth for horizontal diagnostics:
- `vertical`: estimated z/vz, effective velocity target, VZ P/I and actuator thrust.
- `reference`: planner/Commander z/vz/az, **mode_z**, position I and velocity D.
- `context`: roll/pitch, accelerometer Z, battery, range and supervisor bitfield.
- `motors`: four motor outputs, final controller thrust and velocity feedforward.

`ctrltarget.mode_z`: 0 disabled, 1 position, 2 velocity. Position fields can be stale
in velocity mode. `posCtl.targetVZ` is the actual inner PID target, distinct from
`ctrltarget.vz`. Units follow firmware: m, m/s, m/s²; acc.z in g, angles in degrees,
range in mm, battery in V; thrust/motor values are raw firmware units. PID outputs
are controller terms, not direct motor PWM.

Missing variables, log start acknowledgements and errors are recorded and warnings
are printed. Confirm `telemetry` exists for every requested block before relying
on a session. Sample timestamp gaps reveal radio/log gaps; summary queue drops
count only host writer losses. A short event below 20 ms may go unobserved; absence
of a zero-thrust sample does not rule out a brief interruption.

Settings are in `config/crazyflie_config.yaml`: `diagnostics_enabled`,
`diagnostics_directory`, `diagnostics_period_ms` (multiple of 10, at least 10).
The Xbox YAML has `diagnostics_enabled` and `diagnostics_topic`. Disabling both
removes the optional capture. Smaller periods increase radio traffic; optional
legacy logs also consume bandwidth. The writer uses a bounded non-blocking queue;
it drops records rather than waiting for disk when full. No timeout, braking,
controller gain, handoff ordering or flight behavior was added.

## Per-Crazyflie thrustBase / XY experiment

`config/crazyflie_config.yaml` lists an optional thrustBase override by Crazyflie
ID. With `enabled: false`, HLC initialization does not write thrustBase; the
Crazyflie uses its current firmware/persisted value. For CF7, set `enabled: true`
for one server run to apply and persist 28000, wait for the server message
confirming persistent readback, then restore `enabled: false` for subsequent
runs. If persistence fails, takeoff remains unavailable for that run. Do not
assume a previous RAM-only 28000 test persisted the value. The diagnostic
`parameter_update` event records the firmware reply; the initial `parameters`
snapshot may precede that reply.

Additional blocks in the same session:
- `xy_state` (20 Hz): x/y/vx/vy and actual mode_x/mode_y.
- `xy_control` (20 Hz): position targets, effective body-frame velocity targets,
  and controller desired roll/pitch. Existing measured roll/pitch are at 10 Hz.
- `flow` (20 Hz): raw deltaX/deltaY, squal, shutter, motion flags and outlier count.
- `xy_imu` (20 Hz): yaw, gyro X/Y, acceleration X/Y, and Flow measurement std.
- `xy_uncertainty` (10 Hz): varPX/varPY, varX/varY, velocity integrals VXi/VYi.

Default total: 210 log packets/s (previously 200); every block has at most six
floats (24 payload bytes). Existing optional ROS logs are additional. This rate
resolves the observed ~0.8 Hz oscillation but is not a full-rate Flow capture:
raw optical deltas/flags are instantaneous samples, not 50 ms accumulated motion.
Do not derive velocity by dividing those deltas by the log period. The uint8
outlier counter wraps at 256. Use yaw to compare world-frame estimated vx/vy
against body-yaw-aligned controller targets. gyro is deg/s, acceleration is g.

Covariance alone does not establish estimator correctness. A synchronized external
position observation remains needed to distinguish true drift from estimate drift
unambiguously. No external position feedback was added. Diagnostic traffic does
not guarantee every short transient will be observed; inspect gaps and errors.
