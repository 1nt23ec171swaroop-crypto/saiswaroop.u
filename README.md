# Firmware

Place the ESP32 firmware for the three nodes here (one folder per node):

- `d1_tilt_vibration/`  - MPU6050 + vibration sensor
- `d2_temp_distance_load/` - DS18B20 + ultrasonic + HX711
- `d3_flex_environment/` - flex/strain sensor + wind + DHT11

Each node should expose `GET /api/data` (JSON), and D1/D2 also `POST /api/reset_count` and `POST /api/tare`, with CORS enabled.
