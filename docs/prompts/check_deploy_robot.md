# Prompt: check a robot and provision / deploy it if needed

Paste everything below the line into a new Claude Code session opened at the repo root.
Replace `RM4 RM5` on the first line with the robots to check.

---

Robots to check: **RM4 RM5**. For each one, find out what is on it, decide whether it needs
provisioning and/or deploying, and do it. Work robot by robot; report a table at the end.

## Naming (RMx, x = 1..6)
- Pi: `192.168.50.10x`, SSH user `robomasterx`, key `~/.ssh/ansible` (plain `ssh robomasterx@IP` also works).
- Ansible host: `robotx` in `swarm_ansible_deploy/inventory.ini`, `robot_idx=x`.
- Robot entry (beacon, `serial`): `ros2_swarm/src/swarm_bringup/config/swarm_config.yaml`, `robots[x-1]`.
- Containers: `robotx` (ours, `swarm_image`) and `robotx-drivers` (`drivers_image`). Both tags are in
  `swarm_ansible_deploy/vars.yml`, which is the single source of truth for what "deployed" means.
- The RoboMaster body is a separate host. Under `conn_type: rndis` it's at `192.168.42.2` over USB, and the Pi side is `usb0` = `192.168.42.3`.

## 0. Preconditions (dev PC)
- `git rev-parse --abbrev-ref HEAD` must be `split-containers` and `git status --short` must be clean, because
  Ansible copies config from the working tree. If either fails, stop and ask.
- If `robotx` is commented out (`;robotx ...`) in `inventory.ini`, uncomment that one line and say so in the
  report. Don't comment out other robots and don't commit. RM5 needs `camera_source=robomaster` on its line,
  and the others default to the USB camera.

## 1. Reachability
- `ping -c3 -W2 192.168.50.10x`, then `ssh -o BatchMode=yes -o ConnectTimeout=8 robomasterx@192.168.50.10x 'hostname; uptime'`.
- If you get "No route to host" and `ip neigh` shows the IP as INCOMPLETE/FAILED, the Pi is not on the WiFi. Don't retry
  in a loop: ping-sweep 192.168.50.0/24 once to see if it moved, then report and skip that robot.

## 2. Inventory the Pi (read-only, no sudo)
Run in one SSH call (prefix `export LC_ALL=C;`):
- Board/OS: `cat /proc/device-tree/model; . /etc/os-release; echo $PRETTY_NAME; uname -m`.
- Power: `cat /sys/devices/platform/soc/soc:firmware/get_throttled` (works on Pi 4 and Pi 5 without
  `/dev/vcio`). Anything but `0` means under-voltage or throttling. Report it, and make no CPU or latency
  conclusions on that robot.
- Provisioning markers (`provision.yml` / `usb_link.yml` create these):
  `command -v docker`, `id` (groups docker, gpio, dialout), `dpkg -s python3-docker | grep Status`,
  `ls /etc/udev/rules.d/99-gpio.rules`, `systemctl is-enabled robomaster-usb0.service`,
  `ls /etc/systemd/network/10-robomaster-usb0.link`, `ip -br addr show usb0`, `ping -c2 -W1 192.168.42.2`.
- Deploy state: `docker ps -a --format '{{.Names}}\t{{.Image}}\t{{.Status}}'`,
  `docker images --digests`, `ls -R /opt/robomaster/config /opt/robomaster/drivers_config`.
- Calibration: `/opt/robomaster/drivers_config/calibration/<serial>/` must contain a `*_cal_*.yaml`. The repo
  copy is `swarm_ansible_deploy/drivers_config/calibration/<serial>/`. **RM4 (`159CG9V0050HED`) has no
  calibration in the repo**: flag it, and don't invent one.

Then from the dev PC, run the read-only validator:
`ansible-playbook -i swarm_ansible_deploy/inventory.ini swarm_ansible_deploy/deploy-validate.yml -l robotx`

## 3. Decide and act
| Finding | Action |
|---|---|
| docker / python3-docker / groups / udev rule missing | `ansible-playbook -i swarm_ansible_deploy/inventory.ini swarm_ansible_deploy/provision.yml -l robotx`. This **reboots the Pi** and also runs `usb_link`. Wait for SSH to come back. |
| Only the usb0 unit/link file is missing | `.../usb_link.yml -l robotx` (no reboot) |
| Container missing, wrong image tag, or image digest differs from `vars.yml` | `.../deploy.yml -l robotx` |
| Images right but config/env drift (validator fails on env, or `/opt/robomaster/*` differs from the repo) | `.../deploy-config.yml -l robotx` |
| Validator passes, and the `/opt/robomaster` files match the repo | Nothing to do |

- Run `deploy.yml` with `run_in_background` and log to the scratchpad. A first pull is about 1.2 GB (ours)
  plus about 3 GB (drivers) over WiFi, so expect many minutes.
- Ansible's `ansible_become_password` in the inventory handles sudo. Never type a sudo password yourself,
  and never get root through `docker run -v /:/host`. If something needs root outside Ansible, ask the user.
- Never rebuild or push images, never edit `vars.yml` tags, and never commit. `robot-arm64-v10.0.1-split` on Docker Hub
  was verified on 2026-12-08 to match the repo's ROS source file for file. If `vars.yml` or `ros2_swarm/src` changed since, say so.
- To compare a Pi's image with Docker Hub, run an anonymous token plus `HEAD /v2/<repo>/manifests/<tag>` and
  compare `docker-content-digest` with the Pi's `docker images --digests`. The local docker login on the dev PC
  returns 401.

## 4. Verify after any deploy
- Re-run `deploy-validate.yml -l robotx`. It must pass.
- `docker logs --tail 80 robotx-drivers`: look for chassis connected, calibration loaded, camera opened.
- `docker logs --tail 80 robotx`: no tracebacks.
- Topic rates: `docker exec robotx bash -c "source /ros2_ws/install/setup.bash && timeout -s INT 12 ros2 topic hz /RMx/odom"`.
  Expect `/RMx/odom` at about 50 Hz, `/RMx/mm_pos_unf` at about 6 Hz, `/RMx/pose` at about 20 Hz. Afterwards run `ros2 daemon stop` inside the
  container. A missing topic tells you more than a missing process. Note that `docker logs` replays earlier
  container lifetimes, so read timestamps.
- Leave any robot left un-run (body off, no calibration) deployed but report why it's not live.

## 5. Report
One row per robot: reachable, board/OS, throttled, provisioned (y/n + what was missing),
swarm image before→after, drivers image before→after, calibration present, validator result, topic rates,
and anything you changed (including inventory lines). Keep it short; don't speculate about causes you didn't
measure.

Robot-specific notes:
- RM5: Pi 5, Ubuntu 24.04. Its RNDIS NIC would otherwise be renamed `enx…`, which is why the `.link` file exists. A health
  logger runs at `~/rm5_watch/pi_watch.log` (on the Pi) and `~/rm5_watch/host_watch.log` (on the dev PC); check it for drops.
- RM6: deployed 2026-12-08 (v10.0.1-split + `env-v1.1.1`), validator passes; use it as the software reference.
  Hardware was not live: throttled `0x50005` (under-voltage now), no `usb0` (body off or unplugged), and the Marvelmind
  hedgehog was enumerated but sending no data.
