"""Keep the pinned ARGoS drift odometry's orientation a unit quaternion.

The sensor composes its orientation with the ground-truth rotation of every
tick and never normalised it. The physics engine's quaternions are float32,
normalised to 1 + 2.8e-8 in the squared norm on average, and ARGoS inverts by
conjugation, so the sensor's squared norm grew with every tick; a vector
rotated by it is scaled by that squared norm, so the odometry over-read every
distance by a factor growing 1.1e-5 per simulated second at 100 ticks a second
(2 % after 30 minutes, with no drift configured).

Measured on 12 robots of three SubT runs (2026-11-19): a scale error linear in
time, 0.7e-5 to 1.3e-5 per second, explains the odometry error at every
standstill to 0.03-0.2 m RMS; it put the robots 0.8-2.4 m from their slots
after Return Home.
"""

import argparse
from pathlib import Path

from apply_parked_lidar import patch_source

SENSOR = "src/plugins/robots/generic/simulator/odometry_default_sensor.cpp"
PATCH = [
    (
        "      m_sReading.Orientation = m_sReading.Orientation * cRelOrientation;\n",
        "      m_sReading.Orientation = m_sReading.Orientation * cRelOrientation;\n"
        "      m_sReading.Orientation.Normalize(); /* SwarmDeck: unit odometry */\n",
    ),
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("argos_source", type=Path)
    args = parser.parse_args()
    sensor = args.argos_source / SENSOR
    sensor.write_text(patch_source(sensor.read_text(), PATCH))


if __name__ == "__main__":
    main()
