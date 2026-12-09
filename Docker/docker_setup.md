## ROS 2 & Unity Docker Workflow

### 1. One-Time Setup (Build Image & Persistent Container)

Reference video: https://www.youtube.com/watch?v=pdMxLxolQuo

Make sure `sim_files/` (`sim_odom.launch.py`, `sim_slam.launch.py`, `sim_explore.launch.py`, `imu_bias_calibrator.py`, `explore_goal_bridge.py`, `explore_params.yaml`, `sim_view.rviz`, and `config/ekf.yaml`) is inside the `Docker/` directory alongside `Dockerfile`, then run these commands once from inside `Docker/`:

1. **Build the Docker image:**
   ```bash
   docker build -t ros2-unity-jazzy .
   ```

2. **Create and start the persistent container:**
   ```bash
   docker run -it --name ros2-jazzy -p 10000:10000 -p 5005:5005 ros2-unity-jazzy
   ```

---

### 2. Starting the ROS–Unity Bridge

1. Open **Docker Desktop → Containers** and click **Start (▶)** next to `ros2-jazzy`.
2. Click `ros2-unity` and open the **Exec** tab.
3. Switch from `/bin/sh` to `bash`, source ROS 2 Jazzy and the workspace, and launch the endpoint server:
4. When in exec there already should be visible `root@347d95b4684b:/home/dev_ws#` in the terminal

---

### 3. Launch the unified stack (ROS–TCP endpoint, static base_link -> imu_link TF, IMU gyro bias calibrator, and EKF localization):

```bash
ros2 launch /home/dev_ws/sim_odom.launch.py
```

---

### 4. Press Play in Unity (Unity connects on 127.0.0.1:10000) and leave the car parked for ~2 seconds until the terminal prints the calibrated gyro bias.

Between Unity runs: Stop Play mode, press Ctrl + C in the launch terminal, run ros2 launch /home/dev_ws/sim_odom.launch.py again, and then press Play. Restarting the launch file prevents /clock time-jump stalls in ekf_node. 

---

### 5. Inspecting & Streaming Live ROS 2 Topics

#### 1. Attach a second shell to the running container (ROS 2 Jazzy and /home/dev_ws are auto-sourced):

```bash
docker exec -it ros2-jazzy bash
```

#### 2. Inspect topics and transforms:

List active topics:

```bash
ros2 topic list
```

Check live EKF transform (odom -> base_link):
```bash
ros2 run tf2_ros tf2_echo odom base_link
```
Print a single filtered odometry snapshot:
```bash
ros2 topic echo /odometry/filtered --once
```

Verify calibrated IMU publisher and subscriber counts:
```bash
ros2 topic info /imu/data_calibrated
```
Check publishing rate (Hz):
```bash
ros2 topic hz /wheelENC/data
```

---

### 6. Automated Full-Stack Launch (SLAM + RViz2 + Frontier Exploration)

Instead of launching RViz2, RTAB-Map, the goal bridge, and `explore_lite` in separate terminals, run the stack across **two terminals**:

1. **Prerequisites (Windows 10):**
   * Make sure **XLaunch (VcXsrv)** is running so RViz2 can open its GUI window (see Section 7.2 for first-time XLaunch settings).
   * Confirm the container was created with `-e DISPLAY=host.docker.internal:0.0 -e LIBGL_ALWAYS_SOFTWARE=1` (see Section 7.1).

2. **Terminal 1 — Odometry, IMU Calibration, and Unity Bridge:**
   ```bash
   docker exec -it ros2-jazzy bash
   ros2 launch /home/dev_ws/sim_odom.launch.py
   ```
   Press **Play** in Unity and leave the car parked for ~2 seconds until the terminal prints the calibrated gyro bias.

3. **Terminal 2 — RTAB-Map, RViz2, Goal Bridge, and `explore_lite`:**
   ```bash
   docker exec -it ros2-jazzy bash
   ros2 launch /home/dev_ws/sim_full.launch.py
   ```
   This starts RTAB-Map (with `-d` to clear the previous map), opens RViz2 with `/home/dev_ws/sim_view.rviz`, starts `explore_goal_bridge.py`, and launches `explore_lite` after a 3-second delay.

4. **Resetting between runs:**
   * **To reset only mapping/exploration** without disconnecting Unity: press `Ctrl + C` in **Terminal 2** and re-run `ros2 launch /home/dev_ws/sim_explore.launch.py`.
   * **To restart Unity Play mode completely**: stop Play mode in Unity, press `Ctrl + C` in both terminals, start `sim_odom.launch.py` in Terminal 1, press **Play** in Unity, wait ~2 seconds, and then launch `sim_full.launch.py` in Terminal 2.

---

### 7. Visualizing Feeds & Transforms in RViz2 (Standalone / Manual Mode)

#### 1. Container requirement (one-time when creating `ros2-jazzy`)

To forward GUI windows from Docker to Windows 10, create the container from **Windows PowerShell** as a single line with `DISPLAY` and software OpenGL enabled:

```powershell
docker run -dit --name ros2-jazzy -p 10000:10000 -p 5005:5005 -e DISPLAY=host.docker.internal:0.0 -e LIBGL_ALWAYS_SOFTWARE=1 ros2-unity-jazzy
```

*(Whenever you edit files in `sim_files/`, rebuild the image first from inside `Docker/` with `docker build -t ros2-unity-jazzy .` before recreating the container.)*

#### 2. Start the X server on Windows 10 (each reboot)

1. Launch **XLaunch** (from **VcXsrv**).
2. Select **Multiple windows** (Display number `-1`) → **Next**.
3. Select **Start no client** → **Next**.
4. Under **Extra settings**, **uncheck** `Native opengl` and **check** `Disable access control` → **Next** → **Finish**.
5. On first launch, allow VcXsrv through Windows Defender Firewall on both **Private** and **Public** networks. Confirm the black **X** icon is running in the system tray.

#### 3. Launch RViz2 inside the container

Attach a new terminal to `ros2-jazzy`:

```powershell
docker exec -it ros2-jazzy bash
```

Start RViz2 synchronized to Unity's `/clock`:

```bash
rviz2 --ros-args -p use_sim_time:=true
```

*(Once you have saved a layout config, launch directly with `rviz2 -d /home/dev_ws/sim_view.rviz --ros-args -p use_sim_time:=true`.)*

#### 4. Configure displays (first run)

1. Under **Displays → Global Options**, change **Fixed Frame** from `map` to `odom` (until SLAM publishes `map`).
2. Add coordinate frames: click **Add → By display type → TF → OK** to visualize `odom` → `base_link`.
3. Add stereo camera feeds: click **Add → By topic**, expand `/zed/zed_node/left/image_rect_color`, select **Image**, and click **OK**. Repeat for `/zed/zed_node/right/image_rect_color`.
4. Save the layout via **File → Save Config As...** → `/home/dev_ws/sim_view.rviz`.
   * *(Optional)* To keep the saved config across future container recreations, copy it back into your host `sim_files/` folder from PowerShell:
     ```powershell
     docker cp ros2-jazzy:/home/dev_ws/sim_view.rviz ./sim_files/
     ```

#### 5. Resetting RViz2 between Unity runs

Stopping and restarting Play mode in Unity resets `/clock` to `0`. After restarting `sim_odom.launch.py` and pressing **Play** in Unity, click **Reset** (bottom-left of RViz2, below the **Time** panel) to clear stale TF timestamps so `odom` → `base_link` resumes moving.

---

### 8. Launching SLAM (Standalone)

Make sure that Xlaunch and Rviz2 are on. THEN:
  ```bash
   ros2 launch /home/dev_ws/sim_slam.launch.py
   ```

---

### 9. Launching explore lite (Standalone)

In one terminal:

```bash
python3 /home/dev_ws/explore_goal_bridge.py
```

In another terminal:

```bash
ros2 launch explore_lite explore.launch.py params_file:=/home/dev_ws/explore_params.yaml use_sim_time:=true
```