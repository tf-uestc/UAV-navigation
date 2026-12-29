"""Magnetic declination for the AirSim dipole *simulator*, never a real vehicle.

Model and pole constants: microsoft/AirSim, AirLib/include/common/EarthUtils.hpp
(getMagField). The geographic origin is the setting used by the simulator.
This is intentionally different from the WMM lookup for a physical sensor.
"""
import math


DEFAULT_GEO = dict(Latitude=47.641468, Longitude=-122.140165, Altitude=122.)


def dipole_declination(latitude, longitude):
    """AirSim's dipole convention in degrees east, at the scene origin."""
    if not (-90. <= latitude <= 90. and -180. <= longitude <= 180.):
        raise ValueError("invalid AirSim geographic origin")
    phi = math.radians(latitude)
    pole = math.radians(80.31)
    delta = math.radians(longitude - (-72.62))
    ref = math.sin(phi)*math.sin(pole)
    cos_angle = math.cos(phi)*math.cos(pole) + ref*math.cos(delta)
    normalizer = 1. - cos_angle*cos_angle
    if normalizer < 1.e-12:
        raise ValueError("undefined simulated magnetic field direction")
    # Match the simulator's branch for magnetic longitude, including signs.
    projection = math.sin(delta) if cos_angle > ref else math.cos(delta)
    ratio = projection*math.cos(pole)/math.sqrt(normalizer)
    if not -1. <= ratio <= 1.:
        raise ValueError("invalid simulated magnetic declination")
    return math.degrees(math.asin(ratio))


def scene_declination(cfg):
    v = cfg["Vehicles"]["Drone_1"]
    if (v["VehicleType"] != "PX4Multirotor" or v.get("UseSerial") is not False
            or v.get("ControlIp") != "127.0.0.1" or not v.get("UseTcp")
            or v["Sensors"]["Magnetometer"] != dict(SensorType=4, Enabled=True)):
        raise ValueError("expected an isolated AirSim dipole sensor")
    geo = cfg["OriginGeopoint"]
    return dipole_declination(geo["Latitude"], geo["Longitude"])
