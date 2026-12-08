#!/usr/bin/env bash
# Executed through an authenticated SSH session, under the vehicle's ordinary account.
set -eo pipefail
action=$1
id=$2
car=$3
digest=$4
root="$HOME/Code"
releases="$root/.k7-releases"
release="$releases/$id"
active="$root/K7_ros2"
previous="$releases/$id.previous"
archive="/tmp/k7-$id.tar"
mkdir -p "$releases"
exec 9>"$releases/.deployment.lock"
flock -n 9 || { echo "已有部署作业"; exit 1; }
idle_board() {
  exec 8>/tmp/k7-panel-board.lock
  flock -n 8 || { echo "车辆正在运行面板任务"; exit 1; }
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=$((70+${car#car}))
  nodes=$(timeout 8 ros2 node list --no-daemon --spin-time 4 | sed -E '/^\/?(_ros2cli|k7_inspector)(_|$)/d')
  if [[ -n "$nodes" ]] || pgrep -u "$(id -u)" -f '/(serial_bridge|task_manager|command_guard)( |$)' >/dev/null; then
    echo "板端仍有 ROS 节点，请先停止：$nodes"; exit 1
  fi
}
case "$action" in
preflight)
  idle_board
  command -v colcon >/dev/null
  [[ $(df -Pk "$root" | awk 'END{print $4}') -ge 1048576 ]] || { echo "至少需要 1 GiB 可用空间";exit 1; };;
build)
  idle_board
  echo "$digest  $archive" | sha256sum -c -
  mkdir "$release"
  tar xf "$archive" -C "$release"
  rm "$archive"
  # Preserve each board's effective package-local calibration before building.
  for side in left right; do
    rel="src/k7_camera/config/$side.yaml"
    installed="$active/install/k7_camera/share/k7_camera/config/$side.yaml"
    if [[ -f "$installed" ]]; then cp -L "$installed" "$release/$rel"
    elif [[ -f "$active/$rel" ]]; then cp -L "$active/$rel" "$release/$rel"; fi
  done
  cd "$release"
  CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --parallel-workers 2 --packages-skip k7_sim
  source install/setup.bash
  for pkg in k7_msgs k7_control k7_tasks k7_camera k7_bringup k7_description k7_experiment; do ros2 pkg prefix "$pkg"; done
  python3 -c 'from k7_msgs.msg import AcceptedTrajectory; from k7_control.plugins import catalog; assert "stanley" in catalog()'
  echo "$digest" >.k7-source;;
activate)
  idle_board
  [[ $(cat "$release/.k7-source") == "$digest" ]]
  if [[ -L "$active" ]]; then readlink -f "$active" >"$previous"
  elif [[ -d "$active" ]]; then echo "$releases/legacy-$id" >"$previous"; mv -T "$active" "$releases/legacy-$id"
  else echo ABSENT >"$previous"; fi
  ln -s "$release" "$releases/$id.next"
  mv -Tf "$releases/$id.next" "$active"
  [[ $(cat "$active/.k7-source") == "$digest" ]];;
rollback)
  if [[ -f "$previous" ]]; then
    old=$(cat "$previous")
    if [[ "$(readlink -f "$active")" == "$release" || ! -e "$active" ]]; then
      if [[ "$old" == ABSENT ]]; then [[ ! -L "$active" ]] || unlink "$active"
      else test -d "$old"; ln -s "$old" "$releases/$id.back"; mv -Tf "$releases/$id.back" "$active"; fi
    fi
    if [[ "$old" == ABSENT ]]; then test ! -e "$active"; else [[ "$(readlink -f "$active")" == "$old" ]]; fi
  else [[ "$(readlink -f "$active")" != "$release" ]]; fi;;
esac
