# Ultra IMU telemetry

The firmware initializes the BMI088 and the TDK ICM-42688-P at startup. The
BMI088 keeps its existing accelerometer, gyroscope and temperature callbacks.
Applications can independently override `RmcsBoardUltra::Callback::icm42688_receive_callback`
to receive the second sensor over the same USB or EtherCAT connection.

The ICM-42688-P reports raw sensor-frame acceleration (±16 g, 2048 counts/g),
angular velocity (±2000 °/s, approximately 16.4 counts/(°/s)) and temperature
(`raw / 132.48 + 25` °C). The nominal sample rate is 1 kHz. Timestamps use the
same board clock as BMI088 at 0.25 µs per tick and wrap at 32 bits. Applications
choose how to align, calibrate or combine the streams.

Use the firmware and Host SDK from the same revision. The ICM-42688-P uses SPI2
and its INT1 data-ready signal is connected to PD11. Connect pin 7 of the
ICM-42688-P to ground as required by TDK. If ICM detection or configuration fails,
the firmware continues serving BMI088 and other peripherals without ICM samples.
