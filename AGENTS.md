# ROS 2 Python Expert (`ros2-python-expert`)

This repository is an agent skill targeting ROS 2 **Humble and Jazzy** (`rclpy`), with legacy notes for Foxy.

- **Entry point:** read [SKILL.md](SKILL.md) first for the concise gotchas and template registry.
- **Detailed rules (load only when needed):** `references/guidelines.md`, `references/debugging.md`, `references/qos_cheat_sheet.md`, `references/packaging.md`, `references/foxy.md`.
- **Templates (adapt, do not rewrite):** `templates/*.py` and `templates/default_params.yaml`.
- **Verification:** `source /opt/ros/<distro>/setup.bash && python3 scripts/check_templates.py` and `launch_test templates/launch_integration_test.py`.
