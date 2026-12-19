# JetAuto-VLN

**Version 1.5 · Robust Runtime and Documentation Consolidation**

JetAuto-VLN is a ROS 2 Humble vision-language-navigation project for a JetAuto mobile robot. It combines a mecanum chassis, LiDAR, RGB-D camera, mapping, navigation, semantic landmarks, a local vision-language model, and a browser control console.

## What changed since v1.0

Version 1.0 delivered the geometric backbone. Version 1.5 focuses on making that backbone recoverable, inspectable, and safe to extend.

- Unified the runtime on CycloneDDS
- Enforced a single serial owner for `/dev/rrc`
- Enforced a single final velocity publisher through `controller/cmd_vel_mux`
- Added hardware quarantine for the failed motor ID 1
- Hardened serial receive, write locking, shutdown, and hardware-error isolation
- Reworked servo controller timers, action cancellation, timestamps, and invalid-goal handling
- Added a single-owner health supervisor with bounded probes, locks, and recovery cooldowns
- Added real data-flow checks for chassis, LiDAR, camera, and web health
- Removed legacy Discovery Server and concurrent watchdog assumptions from the active documentation
- Added a complete project map for people and AI agents
- Rewrote the operational documentation in English and Chinese

## Quick start

```bash
~/start_robot.sh full
~/start_robot.sh status
```

The browser console is served on port `8090`. See [`README_启动.md`](./README_启动.md) for startup and recovery commands.

## Architecture rules

- `ros_robot_controller` is the only process allowed to own `/dev/rrc`.
- `controller/cmd_vel_mux` is the only publisher of the final `/cmd_vel`.
- Mapping and navigation are mutually exclusive because both can publish `map -> odom`.
- Motor ID 1 remains forced to zero until the failed hardware is replaced and the chassis is recalibrated.
- Process existence is never sufficient for health. Checks must consume real ROS messages or the web health endpoint.
- Old FastDDS Discovery Server variables and legacy watchdog scripts are not part of the supported runtime.

## Documentation map

- [`README_启动.md`](./README_启动.md) — current startup and recovery entry point
- [`README.zh-CN.md`](./README.zh-CN.md) — Chinese project overview
- [`AGENTS.md`](./AGENTS.md) — rules for AI agents and automation
- [`PROJECT_GUIDE.md`](./PROJECT_GUIDE.md) — full project map and handoff guide
- [`DEPENDENCY_MAP.md`](./DEPENDENCY_MAP.md) — data-flow and ownership map
- [`vln_backbone/NOTES.md`](./vln_backbone/NOTES.md) — ROS environment and probes
- [`vln_semantic/WORKFLOW.md`](./vln_semantic/WORKFLOW.md) — semantic VLN workflow
- [`DOCUMENT_AUDIT.md`](./DOCUMENT_AUDIT.md) — documentation audit and retest record

## Validation status

The base runtime has been tested with the chassis, IMU, LiDAR, camera streams, web health endpoint, supervisor single-instance behavior, and motor ID 1 isolation. Wheel-on-ground navigation, replacement-motor calibration, long-duration USB stability, and full offline-model recovery still require field validation.

## License and third-party code

The repository contains project code and third-party ROS packages. Check the license files in each third-party package before redistribution.
