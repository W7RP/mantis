# Source this file (do not run it) to get ROS 2, Gazebo and the event plugin on the path.
# Set MANTIS_GPU=0 to render with llvmpipe instead of the GPU through WSL's D3D12 driver.

_mantis_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_mantis_plugin="$_mantis_root/build/event_plugin/install"

# ROS setup scripts read unset variables, so lift nounset while sourcing them.
_mantis_nounset=0
[[ $- == *u* ]] && _mantis_nounset=1
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "$_mantis_plugin/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$_mantis_plugin/setup.bash"
else
  echo "event plugin not built; run scripts/build_event_plugin.sh" >&2
fi
if [[ -f "$_mantis_root/build/bridge/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$_mantis_root/build/bridge/install/setup.bash"
else
  echo "bridge not built; run scripts/build_bridge.sh (closed-loop runs only)" >&2
fi
[[ $_mantis_nounset == 1 ]] && set -u

export GZ_SIM_SYSTEM_PLUGIN_PATH="$_mantis_plugin/event_camera_plugin/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
if [[ "${MANTIS_GPU:-1}" == "1" ]]; then
  export GALLIUM_DRIVER=d3d12
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
else
  unset GALLIUM_DRIVER MESA_D3D12_DEFAULT_ADAPTER_NAME
fi
unset _mantis_root _mantis_plugin _mantis_nounset
