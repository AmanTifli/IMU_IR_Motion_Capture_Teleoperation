#!/bin/bash

interval=${1:-5}

if ! command -v vcgencmd &> /dev/null; then
    echo "Error: vcgencmd not found. Install libraspberrypi-bin."
    exit 1
fi

decode_throttled() {
    local val=$1
    if [ -z "$val" ]; then
        echo "Error: empty throttled value"
        return
    fi

    echo "Raw: $val"

    # Drop "throttled=" if present
    val=${val#throttled=}

    # Convert hex to decimal safely
    local num=$((val))

    # Current flags
    ((num & 0x1))  && echo "⚠ Under-voltage detected (NOW)"
    ((num & 0x2))  && echo "⚠ Arm frequency capped (NOW)"
    ((num & 0x4))  && echo "⚠ Throttled (NOW)"
    ((num & 0x8))  && echo "⚠ Soft temperature limit active (NOW)"

    # Historical flags
    ((num & 0x10000)) && echo "⚠ Under-voltage has occurred since boot"
    ((num & 0x20000)) && echo "⚠ Arm frequency capping has occurred since boot"
    ((num & 0x40000)) && echo "⚠ Throttling has occurred since boot"
    ((num & 0x80000)) && echo "⚠ Soft temperature limit has occurred since boot"
}

while true; do
    echo "==== $(date) ===="
    throttled=$(vcgencmd get_throttled 2>/dev/null)
    decode_throttled "$throttled"
    echo ""
    sleep "$interval"
done

