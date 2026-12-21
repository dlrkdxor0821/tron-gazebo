# source this before running anything: ROS, workspace, venv packages, NVIDIA GPU
TRON_GZ="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
[ -f "$TRON_GZ/ws/install/setup.bash" ] && source "$TRON_GZ/ws/install/setup.bash"
export PYTHONPATH="$TRON_GZ/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export GZ_IP=127.0.0.1
# Render on the NVIDIA dGPU (PRIME offload).
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
# Workaround: driver upgraded without reboot (kernel module older than user libs).
# Use user libs matching the loaded module. No-op after a reboot.
_kmod=$(cat /sys/module/nvidia/version 2>/dev/null)
_local="$TRON_GZ/.nvidia-$_kmod/root/usr/lib/x86_64-linux-gnu"
[ -d "$_local" ] && export LD_LIBRARY_PATH="$_local:$LD_LIBRARY_PATH"
unset _kmod _local
