############################################################
# SWARM DEPLOYMENT – BASIC SSH + ANSIBLE COMMANDS
# Minimal essentials only
############################################################


############################################################
# 1) INSTALL ANSIBLE (ON YOUR DESKTOP)
############################################################

sudo apt update
# Update package list

sudo apt install ansible -y
# Install Ansible

ansible --version
# Confirm Ansible is installed



############################################################
# 2) GENERATE SSH KEY (ON YOUR DESKTOP)
############################################################

ssh-keygen
# Create SSH key pair (press Enter 3 times for defaults)

ls ~/.ssh
# Verify key files exist (id_rsa or id_ed25519)



############################################################
# 3) COPY SSH KEY TO ROBOT (FIRST TIME ONLY)
############################################################

ssh-copy-id robomaster1@192.168.50.104
# Replace IP if needed
# This installs your public key on the robot



############################################################
# 4) TEST SSH LOGIN (SHOULD NOT ASK PASSWORD AFTER THIS)
############################################################

ssh robomaster1@192.168.50.104
# If login works without password, SSH key is working

exit
# Exit robot



############################################################
# 5) TEST ANSIBLE CONNECTION
############################################################

ansible -i inventory.ini robots -m ping
# Test connection to all robots in inventory
# Expected output: "pong"



############################################################
# 6) INSTALL DOCKER COLLECTION (ON DESKTOP)
############################################################

ansible-galaxy collection install community.docker
# Required for docker_container module



############################################################
# 7) RUN DEPLOYMENT PLAYBOOK
############################################################

ansible-playbook -i inventory.ini deploy.yml -K
# -K asks for sudo password on robot
# This deploys everything



############################################################
# 8) CHECK RUNNING CONTAINER (MANUAL CHECK)
############################################################

ssh robomaster1@192.168.50.104
# Connect to robot

docker ps
# See running containers

exit



############################################################
# 9) IF SSH HOST KEY WARNING APPEARS
############################################################

ssh-keygen -R 192.168.50.104
# Remove old fingerprint if IP changed



############################################################
# 10) IF YOU REFLASH ROBOT (SSH BROKEN)
############################################################

ssh-copy-id robomaster1@192.168.50.104
# Reinstall SSH key


############################################################
# 11) CLEANING PI IMAGES INSTRUCTIONS
############################################################

cd swarm_ansible_deploy

# Normal deploy — prunes old images automatically (default)
ansible-playbook -i inventory.ini deploy.yml

# Deploy WITHOUT pruning (e.g. during rapid iterate/rollback cycles)
ansible-playbook -i inventory.ini deploy.yml --skip-tags prune

# Just run the cleanup on its own, nothing else, across all robots
ansible-playbook -i inventory.ini deploy.yml --tags prune



############################################################
# 12) STOP / START / RESTART THE SWARM CONTAINER
############################################################

ansible-playbook -i inventory.ini container_ctl.yml -K -e cmd=stop
ansible-playbook -i inventory.ini container_ctl.yml -K -e cmd=start
ansible-playbook -i inventory.ini container_ctl.yml -K -e cmd=restart
ansible-playbook -i inventory.ini container_ctl.yml -e cmd=restart -e only=swarm   # mission reset: ours only, drivers stay connected
# Acts on every uncommented robot in inventory.ini; add --limit robot6 for one
# cmd defaults to restart

# Quick: reuses the existing container and the config already on the Pi.
# After editing swarm_config.yaml / vars.yml use deploy-config.yml instead.
# A stopped container comes back on Pi reboot (restart_policy: always)



############################################################
# 13) ON-BOARD ROSBAG RECORDING (no recorder / viz on the dev PC)
############################################################

ansible-playbook -i inventory.ini record.yml -e cmd=start     # every robot in the play, one run name
ansible-playbook -i inventory.ini record.yml -e cmd=stop      # after each run
ansible-playbook -i inventory.ini record.yml -e cmd=collect   # whenever: moves all runs into ~/rosbags/hil/<run>/RMx
# N in the run name = robots in inventory.ini (+ --limit), not what DDS sees.
# The recorder container "<host>-rec" never restarts by itself (no autostart after reboot).
# After changing launch_rosbag.py run deploy-config.yml once so the Pi has the new copy.



############################################################
# THAT’S IT.
# These are the only commands you need for:
# - SSH setup
# - Ansible testing
# - Swarm deployment
############################################################
