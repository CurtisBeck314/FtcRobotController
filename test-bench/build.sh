#!/bin/bash
# compiles the robot code (as Java 8, like the robot) and the pretend robot
cd "$(dirname "$0")"; . ./env.sh; unset JAVA_TOOL_OPTIONS _JAVA_OPTIONS
T=../TeamCode/src/main/java
rm -rf build; mkdir -p build/team build/bench

javac --release 8 -nowarn -Xlint:none -d build/team -cp "$CP_FTC" $(find $T -name '*.java') 2>&1 | grep -v "Cannot find annotation\|reason: class file\|^[0-9]* warning\|bootstrap\|source value 8\|target value 8\|suppress warnings about obsolete\|^Note:" 
[ ${PIPESTATUS[0]} = 0 ] || exit 1
javac -nowarn -Xlint:none -d build/bench -cp "build/team:$CP_FTC" $(find src shadow -name '*.java') 2>&1 | grep -v "Cannot find annotation\|reason: class file\|^[0-9]* warning\|^Note:"
[ ${PIPESTATUS[0]} = 0 ] || exit 1
