#!/usr/bin/env bash
# Keep existing desktop shortcuts and unattended launches on the default station.
exec bash "$(dirname "${BASH_SOURCE[0]}")/start_ground_station.sh" "$@"
