"""Sensor constants shared by the dry-run manifest and AirSim configuration."""

NAME = "ego_lidar"
HEIGHT = .08
MAX_POINTS = 16384


def settings():
    # AirSim normalizes 360 to 0. Keep the end strictly below the wrap point.
    return dict(SensorType=6, Enabled=True, ExternalController=False, DataFrame="SensorLocalFrame",
                # 150 azimuth bins per revolution. At 75k rays/s on the
                # three-slot host UE's physics clock fell to ~0.72x real
                # time while EGO kept running in ROS wall time.
                NumberOfChannels=25, RotationsPerSecond=10, PointsPerSecond=37500,
                Range=100, HorizontalFOVStart=0., HorizontalFOVEnd=359.999,
                VerticalFOVUpper=24., VerticalFOVLower=-24., DrawDebugPoints=False,
                X=0., Y=0., Z=-HEIGHT, Roll=0., Pitch=0., Yaw=0.)
