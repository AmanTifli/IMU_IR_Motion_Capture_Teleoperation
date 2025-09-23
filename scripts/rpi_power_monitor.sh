#!/bin/bash

# Default interval = 5s unless user provides argument
interval=${1:-5}

# Check if vcgencmd is available
if ! command -v vcgencmd &> /dev/null; then
    echo "Error: vcgencmd not found. Install libraspberrypi-bin."
    exit 1
fi

decode_throttled() {
    local val=$1
    echo "Raw: $val"

    # Strip "throttled=" if present
    val=$(echo "$val" | sed 's/^throttled=//')
    local num=$((16#$val))

    # Interpret flags (see RPi docs)
    ((num & 0x1))  && echo "⚠ Under-voltage detected"
    ((num & 0x2))  && echo "⚠ Arm frequency capped"
    ((num & 0x4))  && echo "⚠ Currently throttled"
    ((num & 0x8))  && echo "⚠ Soft temperature limit active"

    ((num & 0x10000)) && echo "⚠ Under-voltage has occurred"
    ((num & 0x20000)) && echo "⚠ Arm frequency capping has occurred"
    ((num & 0x40000)) && echo "⚠ Throttling has occurred"
    ((num & 0x80000)) && echo "⚠ Soft temperature limit has occurred"
}

while true; do
    echo "==== $(date) ===="
    throttled=$(vcgencmd get_throttled | awk '{print $2}')
    decode_throttled "$throttled"
    echo ""
    sleep "$interval"
done
