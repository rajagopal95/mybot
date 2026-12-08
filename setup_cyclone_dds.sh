#!/usr/bin/env bash
# Choose the ROS 2 middleware for this shell and everything launched from it.
# Run with "source" so the exported setting remains in the current terminal.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "Source this script: source ./setup_cyclone_dds.sh [--revert]" >&2
    exit 1
fi

case "${1:-}" in
    ""|--cyclone)
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        echo "ROS 2 middleware set to Cyclone DDS."
        ;;
    --revert)
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        echo "ROS 2 middleware set to Fast DDS."
        ;;
    -h|--help)
        echo "Usage: source ./setup_cyclone_dds.sh [--cyclone|--revert]"
        echo "  --cyclone  Use Cyclone DDS (default)."
        echo "  --revert   Switch this shell back to Fast DDS."
        ;;
    *)
        echo "Unknown option: $1" >&2
        echo "Usage: source ./setup_cyclone_dds.sh [--cyclone|--revert]" >&2
        return 2
        ;;
esac
