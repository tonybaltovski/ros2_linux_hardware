# Build the workspace

Install and source a ROS 2 distribution compatible with your operating system,
along with `rosdep` and `colcon`. The commands below assume the repository is
under `~/ros2_ws/src`; see [cloning the repository](setup.md#clone-the-repository).

If `rosdep` has not been initialized on this system, run `sudo rosdep init`
once before updating its sources.

```bash
cd ~/ros2_ws/src
rosdep update
rosdep install --from-paths . --ignore-src -y
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```
