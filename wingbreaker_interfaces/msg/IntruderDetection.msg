# Detected intruder (drone) from the onboard camera.
std_msgs/Header header
float64 latitude              # estimated target latitude
float64 longitude             # estimated target longitude
float32 altitude              # estimated target altitude (m, fused with laser when locked)
float32 confidence            # YOLO detection confidence 0..1
string threat_level           # LOW | MEDIUM | HIGH
sensor_msgs/RegionOfInterest roi   # pixel bounding box in the camera image
float32 range_m               # laser-measured slant range to intruder (m); -1 when no lock
float32 bearing_deg           # bearing from ownship nose to intruder (deg, 0=N); -1 when unknown
bool laser_locked             # true when range_m is a fresh laser measurement
bool night_mode               # true when the detector enhanced this frame for night
