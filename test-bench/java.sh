#!/bin/bash
# runs one test program: ./java.sh lab.ShooterRace. The bench comes first, so its pretend clock and Pinpoint win.
cd "$(dirname "$0")"; . ./env.sh; unset JAVA_TOOL_OPTIONS _JAVA_OPTIONS
exec java -Xshare:auto -cp "build/bench:build/team:$CP_FTC" "$@"
