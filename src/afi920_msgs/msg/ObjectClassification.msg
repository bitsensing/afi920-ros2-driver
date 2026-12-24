# One PMOI classification hypothesis (ISO 23150 A.2.12/A.2.13)
# The AFI920 sensor sends no classification: MovingObject.num_classifications is 0
# and every slot is 0.
uint8 CT_CAR=0
uint8 CT_TRUCK=1
uint8 CT_HEAVY_TRUCK=2
uint8 CT_VAN=3
uint8 CT_BUS=4
uint8 CT_TRAILER=5
uint8 CT_TRAIN=6
uint8 CT_OTHER_VEHICLE=7
uint8 CT_MOTORBIKE=8
uint8 CT_ANIMAL=9
uint8 CT_BICYCLE=10
uint8 CT_TRICYCLE=11
uint8 CT_PEDESTRIAN=12
uint8 CT_WHEELCHAIR=13

uint8 classification_type              # CT_*
uint8 confidence                       # 0-100 %
