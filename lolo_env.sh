# LOLO AMR forklift terminal setup. Use in every LOLO terminal (launch and ros2 commands):
#   source ~/lolo_env.sh
# Does not change ROS_DOMAIN_ID or the discovery range: those stay as ~/.bashrc sets them.

# The LOLO bringup starts more processes than Cyclone DDS allows by default in one domain
# ("Failed to find a free participant index"). This only raises that limit.
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'

source "$HOME/work_ros2/lolo_amr_forklift/install/setup.bash"
echo "LOLO env: ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, participant limit 120"
