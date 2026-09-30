"""VP-6242E defaults. Physical motion also requires explicit UI permission."""
USE_MOCK_ROBOT = False
CONTROLLER_IP = "192.168.1.101"
CONTROLLER_PORT = 5007
ROBOT_NAME = "Robot0"
# RC7 b-CAP has no fixed response-time guarantee.  A controller may need a
# moment to release a prior diagnostic client such as RobMaster.
TIMEOUT_SECONDS = 10.0
ROBSLAVE_START_TIMEOUT_SECONDS = 5.0
POLL_HZ = 5
DEFAULT_SPEED_PERCENT = 1.0
MAX_MOTION_SPEED_PERCENT = 100.0

# Manufacturer VP-6242 limits; user confirmed VP-6242E on the nameplate.
# https://www.denso-wave.com/en/robot/product/five-six/vp.html
# Narrow these if the installed controller has reduced limits. Never widen
# past the manufacturer's envelope. Controller limits remain authoritative.
ROBOT_MODEL = "VP-6242E"
JOINT_LIMITS_VERIFIED = True
JOINT_LIMITS = {
    "J1": (-160.0, 160.0), "J2": (-120.0, 120.0),
    "J3": (19.0, 160.0), "J4": (-160.0, 160.0),
    "J5": (-120.0, 120.0), "J6": (-360.0, 360.0),
}

# The RC7 English guide p.46 duplicates Ry. Labels below are provisional;
# units/order must be reconciled with the controller's P/J-type definition.
POSE_LABELS = ("X", "Y", "Z", "Rx*", "Ry*", "Rz*")
POSE_UNITS = ("", "", "", "", "", "")
JOINT_UNIT = "°"  # VP-6242 rotary axes; RC7 J(j1,...,j8) order, Guide p.49.
