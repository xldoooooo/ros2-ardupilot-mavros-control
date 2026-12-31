# One absolute two-stick sample. The first nonzero sample starts a gesture.
# A zero sample ends it. Subsequent samples cannot restart an interrupted gesture.
uint32 TIMEOUT_MS=250
std_msgs/Header header
string source_id
uint64 sequence
uint64 lease_generation
bool start
# Unit stick deflections in the level body frame. Each stick stays inside its unit disk.
float64 forward
float64 left
float64 up
float64 yaw_left
