# Sense & Shield v1.0

Low-cost screening insole for early diabetic peripheral neuropathy. A screening aid, not a diagnostic device.

An ESP32 reads 7 force sensors (FSRs) on a 3D-printed base insole, 2 skin-temperature sensors (flagging a left-right difference above 2.2 C), and an MPU6050 for gait instability. Results show on an SSD1306 OLED and trigger a vibration motor alert.

## Contents
- `firmware/Sense_Shield/Sense_Shield.ino` - Arduino sketch (ESP32 DevKit V1). Pin map is in the header comment.
- `docs/Sense_Shield_Research_Paper.pdf` - research paper. NOTE: it describes an earlier prototype (6 FSRs, MLX90614 sensors, acrylic/spring stack). v1.0 uses 7 FSRs, DHT11 sensors and a 3D-printed base insole.
- `hardware/` - TODO: add STL/CAD of the base insole, wiring diagram, parts list, photos.

## Licenses
- Hardware: CERN-OHL-S-2.0
- Software: MIT
- Documentation: CC-BY-SA-4.0

Add the matching LICENSE files before applying for OSHWA certification.

## Known limitations
DHT11 accuracy is about +/-2 C, which is too coarse to reliably detect a 2.2 C asymmetry. Thresholds need clinical calibration.
