# HIL run with on-board recording (RM5 + RM6)

No RViz / launch_dev_viz.py / dev-PC recorder during the run: they pull every robot's topics over WiFi.
Ansible commands run from `swarm_ansible_deploy/`; ROS commands from a sourced terminal.

```bash
cd ~/projects/ros2_humble_swarm/swarm_ansible_deploy
```

## 1. Deploy (also copies launch_rosbag.py, which the recorder needs)
```bash
ansible-playbook -i inventory.ini deploy-config.yml -K --limit robot5,robot6
```

## 2. Start recording (robots up, before arming)
```bash
ansible-playbook -i inventory.ini record.yml -e cmd=start --limit robot5,robot6
```
Prints `Recording swarm_test_campaign_HIL_2agents_<stamp>`.

Check the bags grow (size increases on each call):
```bash
ssh -i ~/.ssh/ansible robomaster5@192.168.50.105 'docker ps --format "{{.Names}} {{.Status}}"; du -sh /opt/robomaster/bags/*/RM5'
```
```bash
ssh -i ~/.ssh/ansible robomaster6@192.168.50.106 'docker ps --format "{{.Names}} {{.Status}}"; du -sh /opt/robomaster/bags/*/RM6'
```

## 3. Arm
```bash
ros2 run swarm_spacecraft arm_all 5 6
```

If a robot does not switch to capture by itself:
```bash
ros2 topic pub -t 3 /RM5/mode_cmd std_msgs/msg/String "{data: capture}" --qos-reliability reliable --qos-durability transient_local
```
```bash
ros2 topic pub -t 3 /RM6/mode_cmd std_msgs/msg/String "{data: capture}" --qos-reliability reliable --qos-durability transient_local
```

## 4. Stop recording (before stopping the containers)
```bash
ansible-playbook -i inventory.ini record.yml -e cmd=stop --limit robot5,robot6
```

## 5. Stop the containers (stops the drivers too)
```bash
ansible-playbook -i inventory.ini container_ctl.yml -e cmd=stop --limit robot5,robot6
```

Next run: mission reset, then repeat 2 → 4 (each start makes a new run folder):
```bash
ansible-playbook -i inventory.ini container_ctl.yml -e cmd=restart -e only=swarm --limit robot5,robot6
```
If the containers were stopped in step 5, that stopped the drivers too, so start both again (no recreate):
```bash
ansible-playbook -i inventory.ini container_ctl.yml -e cmd=start --limit robot5,robot6
```
If only the swarm container was stopped (`-e only=swarm`), start just that one:
```bash
ansible-playbook -i inventory.ini container_ctl.yml -e cmd=start -e only=swarm --limit robot5,robot6
```

## 6. Collect (any time, e.g. after the campaign)
Moves every run from the Pis into `~/rosbags/hil/<run>/RM5`, `RM6`:
```bash
ansible-playbook -i inventory.ini record.yml -e cmd=collect --limit robot5,robot6
```

After a Pi boot, wait ~1 min (clock sync) and do the mission reset above before the first run.
