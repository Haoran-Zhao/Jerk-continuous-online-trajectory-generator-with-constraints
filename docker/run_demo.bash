#!/bin/bash
# Headless demo. Stage 1: standalone OTG validation (no ROS). Stage 2: UR3 Gazebo/MoveIt/servo pipeline
# with upstream robot_controller driven via its keyboard interface.
# Usage: run_demo.bash [all|otg|sim]
MODE=${1:-all}
LOG=/tmp/demo_logs; mkdir -p $LOG
OTG_OK=1; SIM_OK=1

if [[ $MODE == all || $MODE == otg ]]; then
  echo "[demo] ===== Stage 1: standalone sinusoidal-jerk OTG validation ====="
  /ws/docker_demo/otg_demo ${OTG_N:-300} 1 $LOG/otg_profile.csv; OTG_OK=$((1 - $?))
fi

if [[ $MODE == all || $MODE == sim ]]; then
  echo "[demo] ===== Stage 2: UR3 Gazebo + MoveIt + moveit_servo + robot_controller (OTG) ====="
  source /ws/devel/setup.bash
  export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11353}
  PORT=$(echo $ROS_MASTER_URI | sed 's/.*://')
  roscore -p $PORT > $LOG/roscore.log 2>&1 &
  sleep 4
  roslaunch /ws/docker_demo/launch/ur3_gazebo_headless.launch > $LOG/gazebo.log 2>&1 &
  # wait for controllers
  for i in $(seq 60); do rosservice list 2>/dev/null | grep -q /controller_manager/switch_controller && break; sleep 2; done
  sleep 8
  roslaunch ur3_moveit_config custom.launch > $LOG/moveit.log 2>&1 &
  for i in $(seq 60); do grep -q "You can start planning now" $LOG/moveit.log && break; sleep 2; done
  echo "[demo] gazebo + move_group up"
  FIFO=/tmp/rc_keys; rm -f $FIFO; mkfifo $FIFO
  # keep the FIFO open so robot_controller's getchar() blocks instead of hitting EOF
  sleep infinity > $FIFO &
  rosrun robot_controller robot_controller < $FIFO > $LOG/robot_controller.log 2>&1 &
  for i in $(seq 60); do grep -q "Manual Run Selected" $LOG/robot_controller.log && break; sleep 2; done
  echo "[demo] robot_controller moved UR3 to the 'arc' pose and is waiting for keys"
  # upstream start_servo.sh: switch to the position group controller and start the (modified) servo server
  rosservice call /controller_manager/switch_controller "start_controllers: ['joint_group_position_controller']
stop_controllers: ['arm_controller']
strictness: 2" 
  sleep 2
  roslaunch moveit_servo start_servo_server.launch > $LOG/servo.log 2>&1 &
  sleep 10
  timeout 180 python /ws/docker_demo/sim_check.py $FIFO; SIM_OK=$((1 - $?))
  echo "[demo] (logs in $LOG)"
  grep -i "error\|exception" $LOG/robot_controller.log | head -5
  kill %1 %2 %3 %4 %5 %6 2>/dev/null; killall -q gzserver roslaunch rosmaster 2>/dev/null
fi

if [[ $OTG_OK == 1 && $SIM_OK == 1 ]]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL (otg=$OTG_OK sim=$SIM_OK)"; exit 1; fi
