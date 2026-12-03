# RM5 RoboMaster camera with env-v1.1.1: findings (2026-12-03)

Setup: RM5 = Pi 5, Ubuntu 24.04, body SN 159CKCH0070F8S, firmware 00.06.0517, linked over USB RNDIS
(body 192.168.42.2, Pi 192.168.42.3). Image `hostage03/robomaster_swarm_v2:env-v1.1.1`
(digest b79d2e3c1df1…), SDK = jeguzzi/RoboMaster-SDK @ 3dc9755. Container `robot5-drivers` runs
`chassis,gnss,aruco_camera_2in1,health`; no Marvelmind and no USB camera on RM5.

## Result

The RoboMaster camera **works** on RM5 through env-v1.1.1, after the switch
`ros2 param set /RM5/aruco_camera_2in1 camera_source robomaster`:

| Measure | Value |
|---|---|
| `camera/image_raw` | 640x360 bgr8, 30.1 Hz, frame `RM5/robomaster_camera_optical` |
| `camera/robomaster/h264` | 117 msg/s, 325 KB/s (~2.6 Mbit/s) |
| `aruco/markers` | 10.3 Hz |
| Calibration | fallback `dji_default/rm_camera_calibration_360.yaml` (no per-robot file yet) |
| CPU (Pi 5) | aruco_camera_2in1 43 % of one core, chassis 10 %, load 0.99 |
| Power / thermal | no under-voltage (in0_lcrit_alarm = 0), 47 °C |
| Chassis | still while streaming (odom twist 0, no cmd_vel publishers) |

There was one `H.264 decode: Invalid data … avcodec_send_packet()` right after the switch. This is expected:
the stream was joined before a keyframe. After that, health went from `waiting for RoboMaster video` to OK
within 2 s.

## Earlier failure (not reproduced)

Earlier the same day (16:46 and 16:47 UTC, two container runs), the switch failed:

```
[RM5.chassis]: RoboMaster video start failed: robot refused video stream
[RM5.chassis]: robot did not acknowledge stopping video      <- then once per second until shutdown
```

It no longer reproduces. A standalone probe in the same image with the same SDK (drivers stopped, a fresh
RNDIS session) got an ack for every `_stream_sdk(1)` / `_video_stream(1)` / stop command at 360p, 540p and 720p.
Each ack took about 20 ms, and the video port 40921 streamed. The SDK `LiveView` decoder also got 162 frames
in 6 s. The cause of the earlier refusal is unknown. It happened in the same period in which the chassis
wheels were turning by themselves with no cmd_vel publisher, so the body was probably in an abnormal state.
The logs cannot say whether the body answered with a nonzero retcode or did not answer at all (see point 3).

## Issues found in env-v1.1.1

### 1. A failed video start never retries (`swarm_chassis/camera_stream.py`)

- `update()` sets `self.camera` before trying to start (line 23). On failure it calls `stop()` (line 35).
- `stop()` clears `self.camera` only if the robot acks the stop, or if `disconnect=True` (line 60).
- If the robot does not ack (the likely case right after it refused the start), `self.camera` stays set and
  `self.thread` is `None`. After `retry_at` (1 s), line 20 calls `stop()` again, and line 22 returns because
  `self.camera` is still set.
- So it loops on `robot did not acknowledge stopping video` forever, and no new start is ever sent. Only
  restarting the chassis node gets out of it. The same loop is reached if the robot drops an established
  stream and then ignores the stop.

Suggested fix: always release the camera in `stop()`. `retry_at` already rate-limits the next start.

```python
        if not stopped: self.warn('robot did not acknowledge stopping video')   # keep the warning
        ...
        self.camera, self.resolution, self.retry_at = None, 0, time.monotonic() + 1.
```

### 2. The resolution request seems to be ignored by the firmware (00.06.0517)

- The bitrate is the same at every request: 360p 2.54–2.60, 540p 2.58, 720p 2.60 Mbit/s.
- A high-level `start_video_stream(resolution='360p')` decoded to 1280x720 frames.

So the body probably always sends 720p, and with `robomaster_resolution: 360` the node decodes 720p and
resizes it to 640x360 (`aruco_camera_2in1_node.py:131`). The calibration stays consistent because it is chosen
by the actual image size, but the full 720p decode is paid on every frame (part of the 43 % CPU). This is
worth checking on another body or firmware before relying on 540/720.

### 3. The SDK's reason for a refusal is hidden

- `_send_sync_proto` logs the real cause at WARNING through the `robomaster` logger, which the node does not
  surface: `retcode:N` (the robot said no) or `resp_msg is None` (no reply within the timeout).
- The node only sees `False` and prints "refused".
- Forwarding `robomaster.logger` warnings to the ROS logger, or catching the retcode, would have told us
  which of the two happened in the failure above.

### 4. Minor

- A probe's first 360p start was acked, but an immediate TCP connect to 40921 got `Connection refused`. It
  did not reproduce in the next 6 starts, with or without a 0.5 s delay. The driver would report it as
  `[Errno 111]`, not "refused", so it is a different path from the one above.
- `camera/camera_info` is published only while `image_raw` has a subscriber, so
  `ros2 topic echo --once camera/camera_info` hangs when nothing else is subscribed.

## Next step: per-robot calibration

There is no `159CKCH0070F8S_robomaster_cam_cal_*.yaml` yet, so the DJI default intrinsics are in use. With
`camera_source robomaster` active, run (a 9x6 chessboard with 23 mm squares, 20 distinct still views):

```
docker exec -it robot5-drivers bash -c "source /root/ws/install/setup.bash; ros2 launch swarm_bringup robot.launch.py robot:=RM5 nodes:=calibrate"
```

The node writes `159CKCH0070F8S_robomaster_cam_cal_640x360.yaml` into the host-mounted
`/opt/robomaster/drivers_config/calibration/159CKCH0070F8S/`, and aruco_camera_2in1 reloads it by itself.
`mount.robomaster_camera_xyz/rpy` in `robot_state_publisher.yaml` is still `[0, 0, 0]` and needs measuring
with the gimbal centred.
