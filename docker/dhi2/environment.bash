# Colcon skips an existing path even if a release package now appears before it.
# Drop just this workspace's entries before replaying its environment hooks.
_ai_worker_reset_overlay_paths() {
    local variable item
    local -a entries retained
    local IFS=:
    for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PATH PYTHONPATH PKG_CONFIG_PATH; do
        [[ -v $variable ]] || continue
        read -r -a entries <<< "${!variable}"
        retained=()
        for item in "${entries[@]}"; do
            case "$item" in
                "$COLCON_WS/install"|"$COLCON_WS/install/"*|"$COLCON_WS/build/"*) ;;
                *) retained+=("$item") ;;
            esac
        done
        export "$variable=${retained[*]}"
    done
}
_ai_worker_reset_overlay_paths
unset -f _ai_worker_reset_overlay_paths
source /root/ros2_ws/install/setup.bash
if [[ -f "$COLCON_WS/install/local_setup.bash" ]]; then
    source "$COLCON_WS/install/local_setup.bash"
fi
