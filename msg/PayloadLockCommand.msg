# Payload lock command for the IR camera lock mechanism.
# Published by the parameter library on every set of DF_PAYLOAD_LOCK, also when
# the value did not change (a plain parameter_update would not fire then).
# The ir_cam driver transmits the matching opcode to the camera for each one.

uint64 timestamp        # time since system start (microseconds)

bool lock               # true = lock, false = open

uint8 ORB_QUEUE_LENGTH = 4
