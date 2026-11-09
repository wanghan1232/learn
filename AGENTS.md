# Repository Guidelines

## Project Structure

This repository is a ROS 2 Humble workspace. Packages live under `src/`, grouped by function: `rm_nav_bringup` contains launch files, maps, robot descriptions, and configuration; `rm_navigation`, `rm_localization`, and `rm_perception` contain navigation, localization, and sensor processing; `rm_simulation` contains Gazebo assets and simulation nodes. Keep package-specific code, launch files, parameters, and tests within their package. Do not edit generated `build/`, `install/`, or `log/` output as source.

## Build, Test, and Run

- `rosdep install -r --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y` installs package dependencies.
- `colcon build --symlink-install` builds the workspace; source the result with `source install/setup.bash` in each new shell.
- `colcon test` runs registered package tests; inspect results with `colcon test-result --verbose`.
- For simulation mapping, run `ros2 launch rm_nav_bringup bringup_sim.launch.py world:=RMUL mode:=mapping lio:=fastlio lio_rviz:=False nav_rviz:=True`.
- For real-robot launches, use `bringup_real.launch.py` and a world name matching the map and PCD files.

## Code and Configuration Style

Follow the style already used in the affected package. Use four spaces in Python launch files and conventional C++ formatting consistent with adjacent code. Keep ROS package and executable names lowercase with underscores. Use descriptive snake_case for launch arguments and configuration keys. Keep simulation and real-robot parameters in their respective `config/simulation/` and `config/reality/` directories. Avoid committing generated files or machine-specific paths.

## Testing

Add or update tests in the package's existing `test/` directory, using its declared ROS test framework. Name tests after the behavior or node they cover. At minimum, build the affected package with `colcon build --packages-select <package>`; run its tests with `colcon test --packages-select <package>` and review test results. For launch or parameter changes, verify the relevant simulation launch when the ROS/Gazebo environment is available.

## Commits and Pull Requests

Recent history uses short, imperative Chinese commit summaries (for example, `增加车身点云过滤`). Keep commits focused and describe the change rather than the implementation detail. Pull requests should summarize behavior changes, list affected packages and validation commands, link related issues when available, and include screenshots or logs for visible simulation or RViz changes. Call out required map, PCD, or hardware configuration updates.

## Configuration and Assets

Do not commit secrets, local machine paths, generated build products, or large runtime recordings. Map files under `src/rm_nav_bringup/map/` and point-cloud maps under `src/rm_nav_bringup/PCD/` should use matching world-name prefixes when used together.
