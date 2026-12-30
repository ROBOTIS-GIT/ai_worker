#!/bin/bash
set -eo pipefail
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
colcon build
source "$COLCON_WS/install/local_setup.bash"
for package in dynamixel_sdk dynamixel_hardware_interface ffw_description ffw_bringup ffw_robot_manager; do
    prefix=$(ros2 pkg prefix "$package")
    if [[ "$prefix" != "$COLCON_WS/install" ]]; then
        echo "Unexpected prefix for $package: $prefix" >&2
        exit 1
    fi
done
# Hand auto-detection uses the Python half of the same SDK.
python3 -c 'import dynamixel_sdk, os, sys
if not dynamixel_sdk.__file__.startswith(os.environ["COLCON_WS"] + "/install/"):
    sys.exit("Unexpected Python SDK: " + dynamixel_sdk.__file__)'
# A valid ament prefix alone does not guarantee which SDK the plugin resolves.
dhi_lib="$COLCON_WS/install/lib/libdynamixel_hardware_interface.so"
sdk_lib="$COLCON_WS/install/lib/libdynamixel_sdk.so"
# ldd is a shell script. Do not let BASH_ENV reorder the search path during inspection.
loaded_sdk=$(env -u BASH_ENV ldd "$dhi_lib" | awk '$1 ~ /^libdynamixel_sdk[.]so/ {print $3}')
if [[ ! "$loaded_sdk" -ef "$sdk_lib" ]]; then
    echo "Unexpected SDK for $dhi_lib: ${loaded_sdk:-unresolved} (expected $sdk_lib)" >&2
    exit 1
fi
echo "DHI 2 plugin $dhi_lib loads SDK $loaded_sdk"
exec "$@"
