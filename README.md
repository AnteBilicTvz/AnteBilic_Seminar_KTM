# Head Tracking Helmet Firmware

Two STM32F446RE firmware projects for the head tracking helmet prototype.

- `master/KTM_seminar_proba`: IMU board. Reads MPU9250, computes relative yaw/pitch, and sends rounded angles over I2C.
- `motorboard/MotorboradKTM`: motor board. Receives yaw/pitch over I2C and drives yaw/pitch stepper drivers.

Generated `Debug` build directories are intentionally ignored.
