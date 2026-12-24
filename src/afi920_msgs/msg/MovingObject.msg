# One potentially moving object (track) of a PMOI message (ISO 23150 PMOI object, 116 bytes on the wire)
# Position, orientation and size are in the vehicle coordinate system described in MovingObjectArray.
# Fields marked "always 0" are sent as 0 by the AFI920 sensor.

# Status
float32 existence_probability          # % (always 100)
uint8 object_id                        # tracker slot number, kept while the track exists; a slot freed by a
                                       # lost track can be reused by a new track (its age starts again)
uint8 object_grouping_id               # always 0
float32 age                            # s, track lifetime in scans x 0.1; saturates at 25.5 s
uint8 measurement_status               # 0=measured (a measurement was associated in this update),
                                       # 2=predicted (prediction only); 1, 3, 4 and 5 are not sent

# Classification (num_classifications is always 0 and every slot is 0)
uint8 num_classifications
afi920_msgs/ObjectClassification[5] classifications

# Position
uint8 reference_point                  # always 0
float32 position_x                     # m (X forward)
float32 position_y                     # m (Y left)
float32 position_z                     # m (Z up)
float32 position_error_x               # always 0
float32 position_error_y               # always 0
float32 position_error_z               # always 0

# Orientation
float32 orientation_yaw                # rad, track heading

# Bounding box extent
float32 bounding_box_length            # m
float32 bounding_box_width             # m
float32 bounding_box_height            # m

# Dynamics
float32 velocity_x                     # m/s, track velocity (motion_type 0: relative to the ego vehicle)
float32 velocity_y                     # m/s
float32 velocity_z                     # always 0
float32 velocity_error_x               # always 0
float32 velocity_error_y               # always 0
float32 velocity_error_z               # always 0
float32 acceleration_x                 # always 0
float32 acceleration_y                 # always 0
float32 acceleration_z                 # always 0
float32 acceleration_error_x           # always 0
float32 acceleration_error_y           # always 0
float32 acceleration_error_z           # always 0
uint8 movement_status                  # 0=moving, 1=stopped (stopped moving), 2=stationary

# Radar-specific
float32 radar_cross_section            # dB, uncorrected track signal strength; not dBsm and not comparable
                                       # with the RDI radar_cross_section
