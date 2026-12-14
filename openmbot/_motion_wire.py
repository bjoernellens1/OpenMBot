"""Wire constants shared with the emulated native motion fixture."""

CAPABILITY = 0x08
ARM = 6
DRIVE = 7
STOP = 8
DRIVE_FORMAT = "<hhH"
ACK = b"\x01"
REFUSED = b"\x00"
MAX_LINEAR_MM_S = 600
MAX_ANGULAR_MRAD_S = 4000
MAX_LIFETIME_MS = 500
