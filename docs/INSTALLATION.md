# Beginner installation guide

## 1. Run the preview first (optional but recommended)

Extract the ZIP, open the extracted `warehouse_amr_ros2` folder in Windows File Explorer, click the address bar, type `powershell`, press Enter. Install Python from https://www.python.org/downloads/ if needed. Execute:

```powershell
py --version
py -m pip install -r requirements.txt
py -m warehouse_amr.preview
```

Click **Go to B**. The robot should travel around shelving and arrive at station B. This verifies the standalone core, not ROS communication. If Matplotlib has no GUI backend, use the official Python installer with Tcl/Tk enabled. The headless snapshot option is `py -m warehouse_amr.preview --snapshot demo.png` (set `$env:MPLBACKEND='Agg'` first if needed).

## 2. Install Ubuntu and ROS 2 on Windows

For Windows 10/11 with WSL 2 support, open PowerShell as Administrator:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart if requested, launch Ubuntu, create your Linux username and password. Password input is invisible. If Ubuntu already exists, run `wsl -l -v` in PowerShell to check that Ubuntu is version 2. On Windows with WSLg support, Linux GUI applications can appear on your desktop. If the display is not available, update WSL (`wsl --update` in PowerShell), or run ROS headless.

From now on execute commands in the **Ubuntu terminal** unless stated otherwise. Verify OS:

```bash
lsb_release -a
```

Follow the official Jazzy Ubuntu binary installation guide (Ubuntu 24.04 Noble):

https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

Complete the locale setup, Ubuntu Universe repository and ROS apt-source installation steps in that guide. Then install ROS and the additional project tools:

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-nav-msgs ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-launch-ros python3-colcon-common-extensions python3-numpy python3-matplotlib python3-tk unzip
source /opt/ros/jazzy/setup.bash
ros2 --help
```

`ros-base` is sufficient; full ROS desktop/Gazebo is not required. If package resolution fails, revisit the official apt-source configuration rather than using an unrelated ROS version. Optionally add `source /opt/ros/jazzy/setup.bash` to `~/.bashrc` for new terminals.

## 3. Extract the repository into a ROS workspace

If the downloaded ZIP is in your Windows Downloads folder, identify your Windows user folder using `ls /mnt/c/Users`. Replace `YOUR_WINDOWS_USERNAME` below (do not type it literally). The ZIP filename is `warehouse_amr_ros2.zip`.

```bash
mkdir -p ~/ros2_ws/src
unzip '/mnt/c/Users/YOUR_WINDOWS_USERNAME/Downloads/warehouse_amr_ros2.zip' -d ~/ros2_ws/src
cd ~/ros2_ws/src/warehouse_amr_ros2
ls
python3 -m unittest discover -s tests -v
```

If you already extracted the project, copy its entire folder into `~/ros2_ws/src/` instead. Confirm `~/ros2_ws/src/warehouse_amr_ros2/package.xml` exists. Build from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select warehouse_amr
source install/setup.bash
ros2 pkg executables warehouse_amr
```

The last command should list planner, controller, simulator, gui and preview. Do not install `rclpy` from pip. ROS installs it through apt, and the ROS environment must be sourced. Avoid mixing Conda/Windows Python into the Ubuntu ROS environment.

## 4. Launch the project

```bash
ros2 launch warehouse_amr warehouse.launch.py
```

Four ROS nodes are started. Click station B, wait for ARRIVED, then select another station. If no window appears, try running `MPLBACKEND=TkAgg ros2 launch warehouse_amr warehouse.launch.py`, or use headless mode:

```bash
ros2 launch warehouse_amr warehouse.launch.py gui:=false
```

Open a second Ubuntu terminal and source both environments again:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic pub --once /goal_station std_msgs/msg/String "{data: 'B'}"
ros2 topic echo /odom --once
ros2 topic echo /controller_status --qos-durability transient_local
```

Press Ctrl+C in the echo terminal when finished. The launch terminal should stay running. Do not run two launches at once because they publish on the same topics.

## 5. Verify the full ROS project

Before listing the project as completed, perform these checks on your machine:

- [ ] All eight Python tests pass.
- [ ] `colcon build` succeeds and all four nodes launch.
- [ ] `ros2 node list` shows `/warehouse_planner`, `/warehouse_controller`, `/warehouse_simulator`, `/warehouse_gui` (GUI mode).
- [ ] Click B from HOME; planner reports a 21 m grid route around shelves.
- [ ] Robot moves, and controller eventually reports ARRIVED.
- [ ] `ros2 topic echo /odom --once` shows position near B at (18.5, 4.5) m.
- [ ] Select A, then C; robot starts new paths from its actual position.
- [ ] Change goal while moving; observe a new route.
- [ ] Take a screenshot or short video of the actual ROS demonstration.

The 21 m length is the grid-route length, not measured physical distance. The arrival tolerance is 0.045 m under the model. Actual ROS behavior should be observed rather than assumed from the unit tests.

## 6. Upload to GitHub

1. Sign into https://github.com and create a new repository, e.g. `autonomous-warehouse-amr-ros2`.
2. Leave initialization with a README/license unchecked, because those files are already included.
3. On the new repository page choose the option to upload an existing file (or Add file → Upload files). Open the extracted folder and upload its **contents**, not the ZIP itself. Keep the `warehouse_amr`, `launch`, `resource`, `tests`, and `docs` folders intact. GitHub's upload page accepts dragged folders; use the Git CLI if an empty resource marker or hidden `.gitignore` is skipped by your browser.
4. Commit the files and check the README renders and the demo image appears. Replace the placeholder maintainer in `setup.py` and `package.xml` with your chosen public name/email. Do not include secrets or private information.
5. Add your own screenshot/video and validation notes after you run ROS.

Optional Git CLI from the extracted project folder (if Git installed):

```bash
git init
git add .
git commit -m "Initial warehouse AMR simulation"
git branch -M main
git remote add origin https://github.com/YOUR_USERNAME/YOUR_REPOSITORY.git
git push -u origin main
```

If Git asks for identity, configure your own name and preferred public or GitHub noreply email. Authentication may require signing in through the Git credential manager or a token. Never commit the token.

## Troubleshooting

| Symptom | Check |
|---|---|
| `ros2: command not found` | Source `/opt/ros/jazzy/setup.bash`; confirm apt installation. |
| Package `warehouse_amr` not found | Build in `~/ros2_ws`, source `install/setup.bash`. |
| `ModuleNotFoundError: rclpy` | Use Ubuntu system Python with ROS sourced, not Windows Python. |
| No display | Check WSLg; try TkAgg or launch headless. |
| Robot does not move | Check `/goal_station`, `/planned_path`, `/cmd_vel` and `/odom` with topic echo. Ensure all nodes are running. |
| ROS path echo waits | `/planned_path` is retained but only published after a station request; use transient_local QoS. |
| No topics in new terminal | Source ROS and workspace; verify same ROS_DOMAIN_ID and environment. |
