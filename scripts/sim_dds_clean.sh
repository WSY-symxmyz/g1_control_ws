#!/usr/bin/env bash
# Remove Fast DDS shared-memory locks left by killed programs in one simulation domain.
# A leftover lock makes every later node in that domain hang while starting.
# Only unused files of this user in the given domain are removed. Default domain 97.
domain=${1:-${ROS_DOMAIN_ID:-97}}
[[ $domain =~ ^9[0-9]$ ]] || { echo "Use a simulation domain from 90 to 99" >&2; exit 2; }
first=$((7400 + 250 * domain))
for file in /dev/shm/fastrtps_port* /dev/shm/sem.fastrtps_port*; do
    [[ -O $file && $file =~ fastrtps_port([0-9]+) ]] || continue
    port=${BASH_REMATCH[1]}
    ((port >= first && port < first + 250)) || continue
    # Keep every file of a port that any process still has open.
    fuser -s "/dev/shm/fastrtps_port$port" "/dev/shm/fastrtps_port${port}_el" \
        "/dev/shm/sem.fastrtps_port${port}_mutex" 2>/dev/null && continue
    rm -f -- "$file"
done
