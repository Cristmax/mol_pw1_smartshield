#!/usr/bin/env bash

set -eo pipefail

cd ~/smartshield_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash

REPEATS="${1:-3}"

for scenario in ideal moderate high
do
    case "$scenario" in

        ideal)
            noise=0.0
            dropout=0.0
            ;;

        moderate)
            noise=0.05
            dropout=0.05
            ;;

        high)
            noise=0.1
            dropout=0.25
            ;;
    esac

    for mode in baseline risk_aware
    do

        if [ "$mode" = "baseline" ]; then
            aware=false
        else
            aware=true
        fi

        for ((i=1; i<=REPEATS; i++))
        do

            echo "================================"
            echo "Környezet: $scenario"
            echo "Üzemmód: $mode"
            echo "Ismétlés: $i/$REPEATS"
            echo "================================"

            ros2 launch smartshield_sim smartshield.launch.py \
                risk_aware:="$aware" \
                mode:="$mode" \
                scenario:="$scenario" \
                noise_std:="$noise" \
                dropout_probability:="$dropout" \
                gui:=false \
                timeout:=240.0

            sleep 2

        done
    done
done

echo "A teljes tesztsorozat befejeződött."
