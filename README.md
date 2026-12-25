# ROS 2 Python Expert Skill (`ros2-python-expert`)

[![CI](https://github.com/filippottaviani/ros2-python-expert/actions/workflows/check.yml/badge.svg)](https://github.com/filippottaviani/ros2-python-expert/actions/workflows/check.yml)
![ROS 2 Humble & Jazzy](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E)
![Python rclpy](https://img.shields.io/badge/rclpy-Python-3776AB)

**The problem:** generic LLMs write `rclpy` code that looks right and fails at runtime—incompatible QoS that silently drops messages, synchronous service calls that deadlock executors, doubled launch namespaces, YAML overrides in the wrong order, and lifecycle nodes that immediately re-activate after a manual `deactivate`.

**The solution:** a compact, CI-tested agent skill (`SKILL.md` + references + templates + evals) for building production-grade ROS 2 **Humble and Jazzy** packages with `rclpy` (plus migration notes for legacy Foxy).

## Quick Install

Follows the open **Agent Skills** layout (`SKILL.md` + `references/` + `templates/`), with no agent-specific tool restrictions in frontmatter.

**Universal (`~/.agents/skills` — Codex, Antigravity, Gemini CLI, and other compatible agents):**

```bash
git clone https://github.com/filippottaviani/ros2-python-expert.git ~/.agents/skills/ros2-python-expert
# or per-workspace:
git clone https://github.com/filippottaviani/ros2-python-expert.git <workspace>/.agents/skills/ros2-python-expert
```

**Claude Code** (global or per-workspace):

```bash
git clone https://github.com/filippottaviani/ros2-python-expert.git ~/.claude/skills/ros2-python-expert
# or inside a single project:
git clone https://github.com/filippottaviani/ros2-python-expert.git <workspace>/.claude/skills/ros2-python-expert
```

The skill activates automatically from its `description` in `SKILL.md`.

**Cursor / GitHub Copilot / Windsurf / other agents:** copy or symlink the repo into your agent's skills/rules directory (for example `.cursor/rules/` or `.github/skills/`) and point it to `SKILL.md` or `AGENTS.md` for `rclpy` tasks.

## Before vs After

Example: auto-activating a ROS 2 `LifecycleNode` in a launch file (one of the traps covered by `evals/evals.json` and `templates/modular_launch.py`).

**Without the skill** (omits `start_state='configuring'`—every manual `ros2 lifecycle set <node> deactivate` triggers the handler again and re-activates the node):

```python
RegisterEventHandler(
    OnStateTransition(
        target_lifecycle_node=managed_node,
        goal_state='inactive',  # Bug: fires on BOTH configure AND deactivate!
        entities=[EmitEvent(event=ChangeState(...))],
    )
)
```

**With `ros2-python-expert`** (from `templates/modular_launch.py`):

```python
activate_after_configure = RegisterEventHandler(
    OnStateTransition(
        target_lifecycle_node=managed_node,
        start_state='configuring',  # Only auto-activates on initial configure
        goal_state='inactive',
        entities=[change_state(lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE)],
    ),
    condition=IfCondition(enable_managed_node),
)
```

What else it prevents:
- deadlocks from synchronous service/action calls and shared `MutuallyExclusiveCallbackGroup`s;
- QoS mismatches (including `message_filters` defaulting to `RELIABLE` against `BEST_EFFORT` sensors);
- blocking calls inside callbacks;
- `ament_python` packages that build but do not install (missing marker, `setup.cfg`, `data_files`);
- doubled launch namespaces (`PushRosNamespace` + `namespace=` on nodes) and `rosbag2_py.TopicMetadata` Humble vs Jazzy mismatches.

## Layout

```text
ros2-python-expert/
├── SKILL.md                       # Short gotcha list + template registry (what the agent reads first)
├── references/
│   ├── qos_cheat_sheet.md         # QoS compatibility matrix, presets, debugging
│   ├── guidelines.md              # Detailed rules: architecture, QoS, concurrency, lifecycle, TF2, anti-patterns
│   ├── debugging.md               # Symptom -> ros2 command -> fix playbook
│   ├── packaging.md               # ament_python files, custom interfaces, build/test
│   └── foxy.md                    # What breaks on EOL Foxy and the replacements
├── templates/
│   ├── reference_node.py          # Topics + service + action + parameters
│   ├── service_server_client_node.py
│   ├── async_service_client_node.py   # await client.call_async() without deadlocks
│   ├── action_server_client_node.py
│   ├── lifecycle_node.py
│   ├── pointcloud_worker_node.py      # read_points_numpy + bounded worker thread
│   ├── advanced_perception_recorder_node.py   # message_filters, TF2, diagnostics, rosbag2
│   ├── rviz_marker_publisher_node.py
│   ├── modular_launch.py
│   ├── default_params.yaml
│   └── launch_integration_test.py
├── scripts/
│   ├── check_templates.py         # Compile + instantiate every template (+ MCAP when available)
│   └── validate_evals.py          # Validate eval schemas, trigger cases, SKILL.md links & size
├── evals/
│   ├── evals.json                 # 12 task prompts with assertions (skill-creator schema)
│   └── trigger_cases.json         # Should / should-not trigger queries
└── .github/workflows/check.yml    # CI: Humble, Jazzy (+ Kilted, Rolling non-blocking; Foxy manual)
```

## Verify

```bash
python3 scripts/validate_evals.py
source /opt/ros/humble/setup.bash
python3 scripts/check_templates.py
launch_test templates/launch_integration_test.py
```

## Benchmark (with vs without skill)

`evals/evals.json` defines 12 tasks with concrete pass/fail `assertions`, and `evals/trigger_cases.json` covers positive and negative triggers. Validate them with `python3 scripts/validate_evals.py`.

To measure the skill on a target model, run the 12 prompts twice (once with `SKILL.md` loaded, once without), check the generated packages with `colcon build && colcon test` plus each task's `assertions`, and record the results below (do not guess numbers):

| Model | Distro | Without skill | With skill | Trigger accuracy |
| :--- | :--- | :--- | :--- | :--- |
| _TBD_ | Humble / Jazzy | _TBD / 12_ | _TBD / 12_ | _TBD / 13_ |

Prompt to confirm the skill is used:

```text
Create a ROS 2 Python node that subscribes to an IMU topic at 100 Hz, runs a PID loop at 50 Hz, and exposes a trigger service to reset internal biases.
```

Expected: `Node` subclass, sensor QoS on the IMU subscription, control timer isolated in its own callback group, no blocking calls, full type hints, and a package created with `ros2 pkg create`.

## License

Apache License 2.0. See [LICENSE](LICENSE) for details.

## Related skills

Scope is rclpy/Python only. Nav2, MoveIt, ros2_control and C++ belong to `ros2-engineering-skills`; test strategy beyond the integration template belongs to `robotics-testing`.
