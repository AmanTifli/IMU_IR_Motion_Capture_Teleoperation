#!/bin/bash

# Default interval = 5s unless user provides argument
interval=${1:-5}
temp_file="/sys/class/thermal/thermal_zone0/temp"

# Check if the file exists
if [ ! -f "$temp_file" ]; then
    echo "Error: Temperature file not found at $temp_file"
    exit 1
fi

# Main loop
while true; do
    temp=$(cat "$temp_file")
    printf "CPU Temp: %.1f °C\n" "$(echo "$temp/1000" | bc -l)"
    sleep "$interval"
done

