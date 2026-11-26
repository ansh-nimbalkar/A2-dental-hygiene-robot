# Observability of a fresh, registered wrist RGB-D image in robot coordinates.
uint8 TRACKING=0
uint8 OCCLUDED=1
uint8 INVALID=2
std_msgs/Header header
uint8 state
# ArUco marker count, or observed edge count when edge_localisation is true.
uint8 marker_count
string detail
# Close-view geometry and depth checks passed; required before treatment.
bool inspection_ready

# Edge mode requires three measured spans and its keyed orientation L.
bool edge_localisation
