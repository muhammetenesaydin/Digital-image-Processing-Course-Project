#!/bin/bash
# MTC UGV — GPS / CSV Waypoint Seyrüsefer Başlatıcı
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$DIR/baslat.sh" waypoint "$@"

