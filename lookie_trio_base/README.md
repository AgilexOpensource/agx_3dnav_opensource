# LookieTrio Base

ROS 2 control package for the LookieTrio mobile base. The package mirrors the
`scout_base` control flow while keeping `ugv_sdk` unchanged.

## Build

```bash
colcon build --packages-select lookie_trio_base
```

## Launch

```bash
ros2 launch lookie_trio_base lookie_trio_base.launch.py
```

The node subscribes to `/cmd_vel` and `/light_control`, and publishes odometry,
`/lookie_trio_status`, and `/rc_status`.

The implementation uses the existing `ugv_sdk` robot API and generates its own
messages: `LookieTrioActuatorState`, `LookieTrioLightCmd`, `LookieTrioLightState`,
`LookieTrioRCState`, and `LookieTrioStatus`. Their fields and constants follow
the Scout interfaces, with names following the `lookie_neo_base` convention.
The status retains the four-entry actuator array; the node fills its first
three entries for LookieTrio.

Topic names are unchanged, but clients of `/lookie_trio_status`, `/rc_status`,
and `/light_control` must use the corresponding `lookie_trio_base/msg` types.
Existing clients using Scout message types are not wire-compatible with these
renamed interfaces.
