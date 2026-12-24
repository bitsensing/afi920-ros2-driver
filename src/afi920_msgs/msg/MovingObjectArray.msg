# Potentially moving objects of one PMOI message (ISO 23150 PMOI, Event 0x8005, TCP 30512)
# Object position, orientation and size are in the vehicle coordinate system (ISO 8855:
# X forward, Y left, Z up). The sensor mounting offset sets the origin (rear axle with the
# default offset); RDI detections are relative to the sensor and use another origin.
# header.frame_id is parent_frame_id. header.stamp is the node time at reception, as on
# the other topics.
std_msgs/Header header

# Sensor metadata
uint8 sensor_id
uint32 message_counter                 # scan number of the frame; equals the RDI message_counter of the same frame
uint64 timestamp_measurement_ns        # time of the object states (nanoseconds, PTP)
                                       #   data_qualifier 0: measurement time of the scan the tracks reflect,
                                       #     about two scans (200 ms) before the message_counter scan
                                       #   data_qualifier 1: measurement start of the message_counter scan
                                       #   data_qualifier 6: kept from the previous tracker output
uint8 data_qualifier                   # 0=normal (new tracker output)
                                       # 1=not_available (no tracker output: after start-up or a tracker reset,
                                       #   until the next output; no objects)
                                       # 6=invalid (no new tracker output: objects and timestamp_measurement_ns
                                       #   repeat the previous message. message_counter is the scan number of this
                                       #   message and equals the previous one only when the sensor sends the same
                                       #   message again. Not a new measurement)
                                       # 2-5 are not sent

# Object list metadata
uint8 motion_type                      # 0=relative (always)
uint16 max_objects                     # RecognisedPMOCapability (30)
uint8 recognised_pmo_status            # always 0

# E2E verification of this message (same meaning as the E2eStatus fields)
uint8 e2e_result                       # E2eStatus RESULT_*: 0=ok 1=crc_mismatch 2=crc_zero 3=not_checked
bool e2e_length_ok                     # E2E Length equals the payload size
bool e2e_data_id_ok                    # E2E Data ID is 0x60008005
uint32 e2e_counter                     # E2E Counter (send cycle; equals the RDI/SHI/SPI E2E Counter of that cycle)
uint32 missing_before                  # E2E Counter values skipped since the previous PMOI message; includes
                                       # cycles the sensor did not send PMOI, not only lost messages
bool sensor_restarted                  # E2E Counter decreased (sensor restart)

afi920_msgs/MovingObject[] objects
