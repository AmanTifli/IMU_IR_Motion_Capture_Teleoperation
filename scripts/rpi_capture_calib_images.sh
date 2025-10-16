#!/bin/bash

# Total number of captures
COUNT=25

# Loop from 1 to COUNT
for ((i=1; i<=COUNT; i++)); do
    echo "Preparing to take image $i in:"

    # Countdown from 5 to 1
    for ((j=5; j>=1; j--)); do
        echo "$j..."
        sleep 1
    done

    # Run the camera command
    FILENAME="image${i}.jpg"
    echo "Capturing $FILENAME"
    rpicam-still --immediate --timeout 1 --nopreview -o "$FILENAME"

    echo "Saved $FILENAME"
    echo "----------------------"
done

echo "All $COUNT images captured."
