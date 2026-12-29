# where the FTC 12.0.0 library classes live on the machine running the tests
LIBS=${FTC_LIBS:-/home/user/libs}
export CP_FTC="$LIBS/cls/RobotCore.jar:$LIBS/cls/Hardware.jar:$LIBS/cls/FtcCommon.jar:$LIBS/cls/Vision.jar:$LIBS/android-all.jar"
