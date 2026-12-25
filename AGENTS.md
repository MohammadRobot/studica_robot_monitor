# Studica robot monitor

Keep diagnostics observational. Test stale, missing and invalid telemetry with
synthetic samples. Preserve existing consumers when changing diagnostic
schemas.

<!-- BEGIN RoboHiTec Engineering Standard v1.1 -->
## RoboHiTec Engineering Standard v1.1

Apply this baseline alongside project instructions. Preserve stricter safety,
privacy, ownership and release rules. This standard grants no additional access.

### 15 programming rules

| #  | Rule                            | Meaning                                                           |
| -- | ------------------------------- | ----------------------------------------------------------------- |
| 1  | **Standards first**             | Follow official industry standards and documentation.             |
| 2  | **KISS**                        | Keep it simple. Avoid unnecessary complexity.                     |
| 3  | **DRY**                         | Don't repeat yourself. Reuse existing components.                 |
| 4  | **YAGNI**                       | Only build features that are actually needed.                     |
| 5  | **Avoid reinventing the wheel** | Prefer established libraries and native tools.                    |
| 6  | **Single source of truth**      | Maintain one authoritative configuration for each setting.        |
| 7  | **Modular architecture**        | Give each component one clear responsibility.                     |
| 8  | **Consistency**                 | Follow the same naming, structure and user experience throughout. |
| 9  | **Security by design**          | Protect credentials, validate inputs and enforce permissions.     |
| 10 | **Fail safely**                 | Handle failures gracefully and protect existing data.             |
| 11 | **Test before release**         | Automate unit, integration and end-to-end testing.                |
| 12 | **Version control**             | Use Git, meaningful commits, branches and reviewed merges.        |
| 13 | **Backward compatibility**      | Preserve existing configurations, interfaces and user data.       |
| 14 | **Documentation**               | Keep installation, configuration and usage instructions current.  |
| 15 | **Backup and rollback**         | Make every deployment recoverable.                                |

### Choose the simplest supported solution

1. Define the user workflow, constraints, failure behavior and observable pass
   criteria before implementation. Read applicable instructions, check Git status
   and preserve existing work. Edit source and regenerate outputs with project tools.
2. Prefer an existing standard, supported platform feature or maintained upstream
   package. Check the target version, license and maintenance status. Configure
   first, then use an extension point or a thin adapter. Avoid forks, duplicate
   stacks, custom protocols and bespoke build systems.
3. If a custom implementation is necessary, record the requirement, alternatives
   tried, evidence of the gap, smallest viable change, compatibility test and
   conditions for returning upstream in the change notes. Preserve safety controls
   even when upstream lacks an equivalent.
4. Keep modules focused. Give each configuration value and contract one owner.
   Reuse shared logic and UI across online and offline modes where applicable.
   Preserve existing APIs, settings and stored data or provide a tested migration.
5. Validate inputs and permissions at the trust boundary. Use least privilege,
   bounded resource use and safe failure states. Keep secrets and personal data
   out of repositories, logs and test fixtures.

### ROS 2 projects and integrations

- Use the project's declared ROS 2 distribution and matching documentation.
  Check [REP-2000](https://www.ros.org/reps/rep-2000.html) for target platforms.
  Keep distributions and build artifacts separate. Prefer released packages,
  declared `package.xml` dependencies, `rosdep`, `ament` and `colcon`.
- Prefer native ROS 2 clients, standard typed interfaces and graph APIs. Use topics
  for streams, services for short requests and actions for long operations with
  feedback and cancellation. Use parameters, launch files, namespaces and
  remapping for configuration. Use lifecycle nodes when managed transitions help.
- Follow [REP-103](https://www.ros.org/reps/rep-0103.html) for units and axes and
  [REP-105](https://www.ros.org/reps/rep-0105.html) for mobile frames. Use
  URDF/Xacro and tf2 with one authority per transform. Preserve measurement
  timestamps and frame IDs. Check clock sources, freshness and QoS compatibility
  at both endpoints. Keep elapsed-time safety deadlines on a steady clock.
- Prefer standard messages such as `sensor_msgs/msg/LaserScan`,
  `sensor_msgs/msg/BatteryState`, `nav_msgs/msg/Odometry` and
  `diagnostic_msgs/msg/DiagnosticArray`. Reuse ros2_control, Nav2, SLAM Toolbox,
  RViz2 and rosbag2 where applicable. Isolate vendor code in drivers or adapters.
  Keep shared contracts consistent across simulation and hardware.
- Preserve E-stops, physical enables, command ownership, watchdogs and limits.
  Default to isolated, non-actuating tests. Hardware tests require explicit
  authorization and the project's commissioning procedure. Discovery and
  simulation alone cannot establish hardware readiness.

### Verify and release

- Inspect tests before running them. Use isolated fixtures and synthetic data.
  Run relevant build, lint, unit, integration and end-to-end checks. Exercise
  the user's actual entry point, error paths and recovery. Add a regression
  test for a reproduced bug. Keep acceptance thresholds intact.
- Keep changes small and reviewable. Document setup and behavior changes,
  exact checks, results, unverified cases and remaining risks. Distinguish
  source revision, built artifact and running version.
- Respect project approvals for commits, pushes, merges and deployments.
  Before a release, identify the version and rollback target, back up affected
  data and verify recovery. After rollout, check user workflows and monitor
  errors. Protect unrelated services and active sessions.

The canonical text is in `RoboHiTec/robohitec-os` under
`docs/RoboHiTec_Engineering_Standard.md`. Keep this block usable offline.
<!-- END RoboHiTec Engineering Standard v1.1 -->
