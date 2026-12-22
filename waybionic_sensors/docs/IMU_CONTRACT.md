# IMU Message Contract

What `waybionic_sensors` publishes, in what units, and which parts are measured
versus generated for display.

## Plain English

The IMU tells us how fast it is spinning and how it is accelerating. It does
not, by itself, know which way the robot is facing.

- **Raw** (`/waybionic/imu/data_raw`) is the honest sensor stream: gyro and
  accelerometer only. Use this for anything that must not consume invented
  attitude.
- **Demo** (`/waybionic/imu/data_demo`) adds a made-up facing direction so RViz
  has something to draw. It is off unless you launch `imu_demo.launch.py`. Do
  not feed it to control or localisation.

RViz watches the demo topic. A later fusion node, when one exists, should
publish its own fused topic rather than overwrite `data_raw`.

## Topics

| Topic | Type | Default | Meaning |
|-------|------|---------|---------|
| `/waybionic/imu/data_raw` | `sensor_msgs/msg/Imu` | always on | Gyroscope and accelerometer only. Orientation marked unavailable. |
| `/waybionic/imu/data_demo` | `sensor_msgs/msg/Imu` | off | Synthetic orientation for visualisation. Not a measurement. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | always on | Sensor health including `imu.heartbeat`. |
| `/tf` | `tf2_msgs/msg/TFMessage` | off | Rotating demo transform for `imu_link`. |

## Units and axes

REP-103 throughout: right-handed, x forward, y left, z up.

| Field | Unit |
|-------|------|
| `angular_velocity` | rad/s |
| `linear_acceleration` | m/s^2, including gravity |
| `orientation` | unit quaternion, demo topic only |
| Covariance diagonals | squared units of the field above |

A level, stationary sensor reports approximately `+9.80665` m/s^2 on
`linear_acceleration.z`, matching the `sensor_msgs/msg/Imu` convention that
acceleration is not gravity compensated.

## Raw versus fused orientation

An accelerometer and a gyroscope cannot observe absolute heading. Publishing a
generated quaternion on the raw topic would let any consumer, including a future
localisation node, treat invented data as a measurement.

The raw topic therefore always sets:

```text
orientation             = (0, 0, 0, 1)   # placeholder, not a measurement
orientation_covariance[0] = -1.0         # "orientation not available"
```

`orientation_covariance[0] = -1` is the standard `sensor_msgs/msg/Imu` signal for
absent orientation, and well-behaved consumers check it before using the field.

When a real fusion source exists, either on-chip or from a filter node, it should
publish on a separate fused topic with a genuine covariance. Only then should
`imu.roll`, `imu.pitch`, and `imu.yaw` appear in `/diagnostics`.

The demo topic exists so RViz has something to show. It is off by default, named
`data_demo` rather than `data`, and documented here as generated.

## Covariance

`sensor_msgs/Imu` treats an all-zero 3x3 matrix as **unknown**, not as perfect
certainty. A field that is not present at all uses `covariance[0] = -1`.

Raw gyroscope and accelerometer covariances therefore stay all-zero until
electrical supplies a datasheet or calibration result. Set
`angular_velocity_stddev` or `linear_acceleration_stddev` to a positive value
to populate `stddev^2` on the diagonal. Off-diagonal terms are then zero
because the axes are modelled as uncorrelated.

`orientation_stddev` is a **demo-topic-only** placeholder. It is never copied
onto `/waybionic/imu/data_raw`.

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `angular_velocity_stddev` | `0.0` | Unknown gyroscope noise until a datasheet/calibration value is set, rad/s |
| `linear_acceleration_stddev` | `0.0` | Unknown accelerometer noise until a datasheet/calibration value is set, m/s^2 |
| `orientation_stddev` | `0.05` | Synthetic demo orientation noise, rad. Not applied to the raw topic. |

See `HARDWARE_INTERFACE.md` question 14.

## Timestamps

`header.stamp` is the source sample time from `ImuReading.stamp_ns`. The mock
uses the node clock at acquisition. Whether a physical device stamps packets
itself is OPEN / NEEDS ELECTRICAL CONFIRMATION (`HARDWARE_INTERFACE.md`
question 10). `imu.heartbeat` reports age as now minus that source stamp. That
is freshness of the sample, not a replay or observation clock.

Original timestamps are preserved. The publisher never rewrites an older
sample's stamp to `now` to make it look fresh. A candidate older than the last
accepted `stamp_ns` is rejected as out-of-order. A candidate that is in-order
but already old relative to `now` is accepted with its original stamp and will
show as STALE. A newest sample stamped more than `stale_timeout_sec` ahead of
`now`, as after the clock is set back, also shows as STALE.

## Reader failure policy

Temporary `read()` failures are handled at the publisher boundary. This gate is
hardware-independent: it does not parse device packets, apply calibration, remap
axes, or guess covariance. Future drivers still convert transport into an
`ImuReading` first.

Lead-approved rule: **keep the last genuinely valid reading, do not falsely
refresh it, keep the node alive, and retry on later polling cycles.**

Retaining the last valid reading is for diagnostics and reference. The node does
**not** republish that old sample as a new measurement.

| `read()` result | Publish | Last valid state | Freshness / sample count | Node |
|-----------------|---------|------------------|--------------------------|------|
| Valid in-order sample | raw; demo/TF only when enabled and the existing mock/orientation path supplies an orientation | replaced | updated from the sample's original `stamp_ns` | stays up |
| `None` (no sample) | nothing | unchanged | unchanged; the previous sample ages | stays up; retry next cycle |
| Non-finite or malformed data | nothing | unchanged | unchanged | stays up; retry |
| Timestamp older than last accepted | nothing | unchanged | unchanged | stays up; retry |
| Exception during `read()` | nothing | unchanged | unchanged | stays up; retry |

Rejected input is never coerced to zero, clamped, or normalized into healthy
telemetry. Diagnostics become STALE after `stale_timeout_sec` with no new
accepted sample. A later valid sample recovers normal publishing.

`start()` failures remain outside this temporary-read policy.

## Diagnostics

Names, `value`/`unit` keys, and level mapping follow
`waybionic_rviz_plugins/docs/DIAGNOSTICS_BACKEND_INTEGRATION.md`, so the merged
DiagnosticsPanel renders these without IMU-specific code.

| Signal | Unit | Levels | Meaning |
|--------|------|--------|---------|
| `imu.heartbeat` | `s` | OK, STALE | Age of the newest sample. STALE past `stale_timeout_sec`, or when none ever arrived. |
| `imu.rate` | `Hz` | OK, WARN, STALE | Measured publish rate. WARN below 80% of the configured rate while samples are still fresh. STALE when samples have stopped. |
| `imu.angular_velocity` | `rad/s` | OK, STALE | Gyroscope vector magnitude. STALE when the last sample is older than `stale_timeout_sec`; last value is still shown. |
| `imu.linear_acceleration` | `m/s^2` | OK, STALE | Accelerometer vector magnitude, including gravity. STALE with the last value when samples stop. |

Published at `diagnostics_rate_hz`, default 2 Hz, which satisfies the
at-least-1-Hz requirement in issue #4.

## Parameters

| Parameter | Default | Purpose |
|-----------|---------|---------|
| `use_mock` | `true` | Mock samples instead of hardware |
| `topic` | `/waybionic/imu/data_raw` | Raw output topic |
| `demo_orientation_topic` | `/waybionic/imu/data_demo` | Demo output topic |
| `diagnostics_topic` | `/diagnostics` | Health output topic |
| `frame_id` | `imu_link` | Measurement frame |
| `parent_frame_id` | `base_link` | Parent for the demo TF |
| `publish_rate_hz` | `50.0` | Sample rate |
| `diagnostics_rate_hz` | `2.0` | Health report rate |
| `stale_timeout_sec` | `1.0` | Heartbeat staleness threshold |
| `publish_demo_orientation` | `false` | Enable the demo topic |
| `publish_demo_tf` | `false` | Enable the demo TF |
| `angular_velocity_stddev` | `0.0` | Gyroscope noise; 0 means unknown covariance |
| `linear_acceleration_stddev` | `0.0` | Accelerometer noise; 0 means unknown covariance |
| `orientation_stddev` | `0.05` | Demo-topic-only orientation noise assumption |
| `mock_stall_after_sec` | `0.0` | Stop the mock to demonstrate stale, 0 disables |
| `serial_port` | `''` | Reserved for the future driver |
