# Micro-ROS client messages (`state_space_controller`)

This document describes every ROS 2 topic and message type used by the Pico firmware in this project. The node name is **`state_space_controller`**. All interfaces use **`std_msgs`** only.

---

## `ref_speed` (subscription)

| | |
|---|---|
| **Direction** | Host → device (you publish; the Pico subscribes) |
| **Message type** | [`std_msgs/msg/Float64`](https://docs.ros.org/en/humble/p/std_msgs/msg/Float64.html) |
| **Field** | `data` (`float64`) |

**Meaning:** Commanded reference linear speed for the wheel, in **meters per second (m/s)**. The value is copied into the control loop as `g_ref_speed_mps` and fed into the generated state-space controller as the reference input `r`.

**Notes:** If the micro-ROS agent is not connected, the firmware keeps running and uses the compile-time default reference (`REF_SPEED_MPS_DEFAULT`, typically `0.0`). There is no explicit rate requirement; updates apply whenever new data arrives on the subscription.

---

## `measured_speed` (publication)

| | |
|---|---|
| **Direction** | Device → host (the Pico publishes) |
| **Message type** | [`std_msgs/msg/Float64`](https://docs.ros.org/en/humble/p/std_msgs/msg/Float64.html) |
| **Field** | `data` (`float64`) |

**Meaning:** Estimated **measured wheel linear speed** in **m/s**. Each control tick (`CONTROL_PERIOD_MS`, 20 ms → 50 Hz), the firmware computes the encoder delta over that interval, converts counts to meters using wheel radius, counts per revolution, and gear ratio, then divides by the control period to get an instantaneous speed estimate. That value is published as `data`.

**Notes:** Published whenever the main loop runs while micro-ROS is connected (same loop as the other telemetry topics). The value is a **finite-difference** speed from one encoder sample interval, not a heavily filtered signal unless the controller or plant effectively filters it.

---

## `encoder_count` (publication)

| | |
|---|---|
| **Direction** | Device → host |
| **Message type** | [`std_msgs/msg/Int64`](https://docs.ros.org/en/humble/p/std_msgs/msg/Int64.html) |
| **Field** | `data` (`int64`) |

**Meaning:** Raw **quadrature encoder count** from the PIO quadrature decoder: signed integer position in **counts** (arbitrary zero at boot / last reset; monotonic with motion, direction-aware). This is the same counter used to derive `measured_speed`; it is **not** converted to radians or meters on this topic.

**Notes:** Useful for odometry, debugging slip, or reconciling speed estimates with integrated position.

---

## `control_force` (publication)

| | |
|---|---|
| **Direction** | Device → host |
| **Message type** | [`std_msgs/msg/Float64`](https://docs.ros.org/en/humble/p/std_msgs/msg/Float64.html) |
| **Field** | `data` (`float64`) |

**Meaning:** **Control effort** from the generated state-space model output `uc`, interpreted as a **force in newtons (N)** for logging and tuning. The firmware maps this scalar through `force_to_pwm_us()` to ESC pulse width in microseconds (saturation limits `CTRL_FORCE_MIN_N` / `CTRL_FORCE_MAX_N` apply before PWM mapping).

**Notes:** This is the **commanded** actuator effort used for PWM, not a separately sensed load cell reading. Sign and magnitude follow the Simulink-generated controller and the ESC calibration in `main.c`.

---

## Summary table

| Topic | `std_msgs` type | Role | Physical interpretation of `data` |
|-------|-----------------|------|-------------------------------------|
| `ref_speed` | `Float64` | Subscribe | Reference speed (m/s) |
| `measured_speed` | `Float64` | Publish | Estimated speed (m/s) |
| `encoder_count` | `Int64` | Publish | Encoder counts (unitless integer) |
| `control_force` | `Float64` | Publish | Controller output force (N) |

---

## Related constants (firmware)

Speed and count conversions use `ENCODER_COUNTS_PER_REV`, `WHEEL_RADIUS_M`, `GEAR_RATIO_SHAFT_PER_WHEEL`, and `CONTROL_PERIOD_MS` in `src/main.c`. Change those on the device if your mechanics differ; this document does not duplicate numeric tuning values.
