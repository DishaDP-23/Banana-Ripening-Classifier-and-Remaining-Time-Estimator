# Banana Ripening Classifier and Remaining-Time Estimator Using LPC1768

An embedded system that detects banana ripeness and estimates the approximate time required for unripe bananas to ripen using an LPC1768 microcontroller.

The system integrates a **TCS34725 RGB colour sensor** to measure the banana peel's colour and a **DHT22 temperature and humidity sensor** to monitor surrounding environmental conditions. The LPC1768 processes these readings using predefined threshold-based rules to classify bananas into three categories: **Unripe, Ripe, and Overripe**.

For unripe bananas, the system provides a preliminary estimate of the remaining ripening time using a four-day baseline with temperature-dependent adjustments. A **16×2 LCD** displays the ripeness classification, sensor readings, and estimated remaining time.

### Hardware Components
- LPC1768 ARM Cortex-M3 Microcontroller
- TCS34725 RGB Colour Sensor
- DHT22 Temperature and Humidity Sensor
- 16×2 LCD
- Breadboard and Jumper Wires

### Key Features
- Three-stage banana ripeness classification.
- Real-time RGB colour measurement.
- Ambient temperature and humidity monitoring.
- Rule-based estimation of remaining ripening time.
- Local sensor processing and LCD-based output.

**Note:** The remaining-time estimate is a preliminary heuristic based on predefined rules, not a validated prediction of the exact biological ripening time.
