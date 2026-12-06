# Foxglove live Gazebo run — 2026-11-24

Gazebo Harmonic / ROS 2 Jazzy ran in the local Ubuntu ARM virtual machine. Foxglove on macOS displayed the live physics scene, map, path and mission status. The corrected mirrored rack layout retained START and END.

The first run stopped during C transport after 8 simulation seconds without path progress; D, A and B were delivered. Its summary is retained as `initial_stopped_summary.json`. The original log did not capture the planner endpoint or localized pose at the stall, so the exact cause is not proven.

Review found a reproducible endpoint mismatch: NavFn permits a 5 cm endpoint tolerance, while mission arrival requires less than 4.5 cm. The follower now connects only that bounded last segment to the requested goal when the fresh inflated costmap confirms it is free. Existing detours, collision monitoring, speed limits and the progress watchdog remain in force. Planner logs now record endpoint coordinates and goal gap.

After the change, a fresh complete live run passed:

- D → A → B → C delivered and grounded entirely in the green zone, then END scanned.
- START to completion: 87.592 simulation seconds; including prestart: 89.132 seconds.
- Total travel: 15.3638 m; minimum carried-rack floor clearance: 31.819 mm.
- 1,335,781 timestamped contacts checked; zero unexpected contacts.
- All six stationary simulated QR checks, wheel limits and drive-mode limits passed.
- 71 navigation regression tests and 5 runtime portability tests passed locally.

This is one successful rerun, not a repeated-trial reliability claim. QR decoding and precision marker alignment use explicit simulated inputs; this is not a real-camera or physical-robot validation.

The runtime was prepared from Git simulation sources at `1726ec9`, plus the four Python changes identified by `source_baseline_sha256.json`. Foxglove adds visual floor marks and display meshes only. Full raw records, compressed contact stream and screenshots remain outside Git in `Group Project/Simulation/左置舵机仿真_20261122/运行记录/现场展示_20261124/`; `recording_sha256.json` identifies the successful raw recording. No GitHub workflow was requested for this run.
