source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
ros2 run tennisbot_mission retrieve_node --ros-args --params-file src/tennisbot_mission/config/retrieve.yaml \
  -p search_turn_rad_s:=0.8 -p turn_max_rad_s:=2.5 \
  -p approach_speed_m_s:=0.80 -p approach_gain:=1.5 \
  -p blind_speed_m_s:=0.30 -p back_speed_m_s:=0.50 > $S/ret.log 2>&1
