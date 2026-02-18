１つ目のターミナル
cd simulation_env/
cd autonomous_exploration_development_environment/
. install/setup.bash
ros2 launch vehicle_simulator livox_system_indoor.launch 

2つ目のターミナル
cd fastlio_version14_ws
colcon build --symlink-install
. install/setup.bash
ros2 launch moovo_controller sim_global.launch.py
