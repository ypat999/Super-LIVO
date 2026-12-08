#!/bin/bash
LED="/sys/class/leds/$1"
case "$2" in
  flash)
    COUNT=${3:-3}
    echo none > "$LED/trigger"
    for i in $(seq 1 $COUNT); do
      echo 255 > "$LED/brightness"
      sleep 0.4
      echo 0 > "$LED/brightness"
      sleep 0.3
    done
    echo heartbeat > "$LED/trigger"
    ;;
  on)
    echo none > "$LED/trigger"
    echo 255 > "$LED/brightness"
    ;;
  off)
    echo none > "$LED/trigger"
    echo 0 > "$LED/brightness"
    ;;
  trigger)
    echo "${3:-heartbeat}" > "$LED/trigger"
    ;;
  heartbeat)
    echo heartbeat > "$LED/trigger"
    ;;
  *)
    echo "Usage: led-ctl <work|mmc0> <flash N|on|off|trigger|heartbeat>"
    exit 1
    ;;
esac
