# Physical drive feedback for one SocketCAN interface.
uint8 DISABLED=0
uint8 UNCONFIRMED=1
uint8 ENABLING=2
uint8 ENABLED=3
uint8 REJECTED=4
uint8 state
# DDS writer of the last /openarm/enable sample processed by this side.
uint8[16] request_writer
bool requested_enable
string[] unconfirmed_joints
