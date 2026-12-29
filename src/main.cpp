#include <Arduino.h>
#include <Matter.h>
#include <SensirionI2cSen66.h>
#include <Wire.h>

using namespace esp_matter;
using namespace esp_matter::endpoint;
using namespace esp_matter::cluster;
using namespace esp_matter::cluster::concentration_measurement::feature;
using namespace chip::app::Clusters;
using namespace chip::app::Clusters::detail;

namespace {

constexpr uint8_t kSdaPin = 6;
constexpr uint8_t kSclPin = 7;
constexpr uint8_t kCalibrationButtonPin = 10;
constexpr uint32_t kSensorPollIntervalMs = 1000;
constexpr uint32_t kSensorRetryIntervalMs = 5000;
constexpr uint32_t kSensorWarmupMs = 60000;
constexpr uint32_t kSensorStartupTimeoutMs = 15000;
constexpr uint32_t kCalibrationButtonDebounceMs = 50;
constexpr uint32_t kCalibrationButtonHoldMs = 3000;
constexpr uint16_t kCo2CalibrationTargetPpm = 420;
constexpr uint8_t kCustomSensorClusterAttributeFlags = esp_matter::ATTRIBUTE_FLAG_READABLE;

// 0xFFF1 is the Matter Test Vendor ID. Replace it with the product owner's
// assigned Vendor ID before production; controllers need a matching extension.
constexpr uint32_t kSen66VendorClusterId = 0xFFF1FC00;
// Vendor cluster attributes: PM4 in ug/m3, VOC index, and NOx index (all float).
constexpr uint32_t kPm4AttributeId = 0x0000;
constexpr uint32_t kVocIndexAttributeId = 0x0001;
constexpr uint32_t kNoxIndexAttributeId = 0x0002;

struct SensorReadings {
  float pm1 = 0.0f;
  float pm25 = 0.0f;
  float pm4 = 0.0f;
  float pm10 = 0.0f;
  float humidity = 0.0f;
  float temperature = 0.0f;
  float vocIndex = 0.0f;
  float noxIndex = 0.0f;
  uint16_t co2 = 0;
};

SensirionI2cSen66 sen66;
MatterTemperatureSensor temperatureEndpoint;
MatterHumiditySensor humidityEndpoint;
bool sensorStarted = false;
uint32_t lastSensorPollMs = 0;
uint32_t lastSensorRetryMs = 0;
bool calibrationButtonRawPressed = false;
bool calibrationButtonStablePressed = false;
bool calibrationButtonTriggered = false;
uint32_t calibrationButtonRawChangedMs = 0;
uint32_t calibrationButtonPressedMs = 0;

void halt(const char *reason) {
  Serial.println(reason);
  while (true) {
    delay(1000);
  }
}

void reportSensorError(const char *operation, int16_t error) {
  char errorMessage[64];
  errorToString(error, errorMessage, sizeof(errorMessage));
  Serial.printf("SEN66 %s failed: %s (%d)\r\n", operation, errorMessage, error);
}

bool readSensorValues(SensorReadings &readings) {
  const int16_t error = sen66.readMeasuredValues(
      readings.pm1, readings.pm25, readings.pm4, readings.pm10, readings.humidity,
      readings.temperature, readings.vocIndex, readings.noxIndex, readings.co2);
  if (error != 0) {
    reportSensorError("readMeasuredValues", error);
    return false;
  }
  return true;
}

bool startSensorMeasurement() {
  int16_t error = sen66.stopMeasurement();
  if (error != 0) {
    reportSensorError("stopMeasurement", error);
  }

  delay(50);
  error = sen66.startContinuousMeasurement();
  if (error != 0) {
    reportSensorError("startContinuousMeasurement", error);
    return false;
  }
  return true;
}

class MatterSen66AirQualityEndpoint : public MatterEndPoint {
public:
  bool attributeChangeCB(uint16_t endpoint_id, uint32_t cluster_id, uint32_t attribute_id,
                         esp_matter_attr_val_t *val) override {
    (void)endpoint_id;
    (void)cluster_id;
    (void)attribute_id;
    (void)val;
    return true;
  }

  bool begin(const SensorReadings &initialReadings) {
    if (!ensureMatterNode()) {
      log_e("Failed to create Matter node for SEN66 air-quality endpoint.");
      return false;
    }
    if (getEndPointId() != 0) {
      log_e("SEN66 air-quality endpoint already exists (id %u).", getEndPointId());
      return false;
    }

    air_quality_sensor::config_t endpointConfig;
    endpoint_t *endpoint = air_quality_sensor::create(node::get(), &endpointConfig, ENDPOINT_FLAG_NONE, this);
    if (endpoint == nullptr) {
      log_e("Failed to create SEN66 Air Quality Sensor endpoint.");
      return false;
    }

    if (!addParticulateCluster(endpoint, initialReadings.pm1, pm1_concentration_measurement::create,
                               pm1_concentration_measurement::feature::numeric_measurement::get_id) ||
        !addParticulateCluster(endpoint, initialReadings.pm25, pm25_concentration_measurement::create,
                               pm25_concentration_measurement::feature::numeric_measurement::get_id) ||
        !addParticulateCluster(endpoint, initialReadings.pm10, pm10_concentration_measurement::create,
                               pm10_concentration_measurement::feature::numeric_measurement::get_id)) {
      return false;
    }

    carbon_dioxide_concentration_measurement::config_t co2Config;
    co2Config.feature_flags = carbon_dioxide_concentration_measurement::feature::numeric_measurement::get_id();
    if (carbon_dioxide_concentration_measurement::create(endpoint, &co2Config, CLUSTER_FLAG_SERVER) == nullptr) {
      log_e("Failed to add SEN66 CO2 concentration cluster.");
      return false;
    }

    cluster_t *vendorCluster = cluster::create(endpoint, kSen66VendorClusterId, CLUSTER_FLAG_SERVER);
    if (vendorCluster == nullptr ||
        attribute::create(vendorCluster, kPm4AttributeId, kCustomSensorClusterAttributeFlags,
                          esp_matter_float(initialReadings.pm4)) == nullptr ||
        attribute::create(vendorCluster, kVocIndexAttributeId, kCustomSensorClusterAttributeFlags,
                          esp_matter_float(initialReadings.vocIndex)) == nullptr ||
        attribute::create(vendorCluster, kNoxIndexAttributeId, kCustomSensorClusterAttributeFlags,
                          esp_matter_float(initialReadings.noxIndex)) == nullptr) {
      log_e("Failed to add SEN66 vendor-specific measurement cluster/attributes.");
      return false;
    }

    if (!registerCreatedEndpoint(endpoint)) {
      log_e("Failed to register SEN66 Air Quality Sensor endpoint.");
      return false;
    }

    readings = initialReadings;
    started = true;
    log_i("SEN66 Air Quality Sensor endpoint created (id %u).", getEndPointId());
    return true;
  }

  bool setReadings(const SensorReadings &newReadings) {
    if (!started) {
      log_e("SEN66 air-quality endpoint has not begun.");
      return false;
    }

    readings = newReadings;
    if (!Matter.isStackStarted()) {
      return true;
    }

    lock::ScopedChipStackLock stackLock(portMAX_DELAY);
    const bool success = applyReadings();
    if (!success) {
      log_e("Failed to update one or more SEN66 Matter air-quality attributes.");
    }
    return success;
  }

protected:
  void onStackStarted() override {
    lock::ScopedChipStackLock stackLock(portMAX_DELAY);
    if (!applyReadings()) {
      log_e("Failed to apply initial SEN66 air-quality values after Matter.begin().");
    }
  }

private:
  static bool addParticulateCluster(
      endpoint_t *endpoint, float initialValue,
      cluster_t *(*createCluster)(endpoint_t *, concentration_measurement::config_t *, uint8_t),
      uint32_t (*getNumericFeatureId)()) {
    concentration_measurement::config_t config;
    config.measurement_medium = chip::to_underlying(MeasurementMediumEnum::kAir);
    config.feature_flags = getNumericFeatureId();
    config.features.numeric_measurement.measured_value = nullable<float>(initialValue);
    config.features.numeric_measurement.min_measured_value = nullable<float>();
    config.features.numeric_measurement.max_measured_value = nullable<float>();
    config.features.numeric_measurement.measurement_unit = chip::to_underlying(MeasurementUnitEnum::kUgm3);
    if (createCluster(endpoint, &config, CLUSTER_FLAG_SERVER) == nullptr) {
      log_e("Failed to add SEN66 particulate concentration cluster.");
      return false;
    }
    return true;
  }

  bool updateStandardMeasurement(uint32_t clusterId, uint32_t attributeId, float value) {
    esp_matter_attr_val_t attributeValue = esp_matter_nullable_float(nullable<float>(value));
    if (!updateAttributeVal(clusterId, attributeId, &attributeValue)) {
      log_e("Failed to update SEN66 Matter measurement cluster 0x%08" PRIX32 ".", clusterId);
      return false;
    }
    return true;
  }

  bool updateStandardMeasurement(uint32_t clusterId, uint32_t attributeId, uint16_t value) {
    return updateStandardMeasurement(clusterId, attributeId, static_cast<float>(value));
  }

  bool applyReadings() {
    bool success = true;
    success = updateStandardMeasurement(Pm1ConcentrationMeasurement::Id,
                                        Pm1ConcentrationMeasurement::Attributes::MeasuredValue::Id,
                                        readings.pm1) && success;
    success = updateStandardMeasurement(Pm25ConcentrationMeasurement::Id,
                                        Pm25ConcentrationMeasurement::Attributes::MeasuredValue::Id,
                                        readings.pm25) && success;
    success = updateStandardMeasurement(Pm10ConcentrationMeasurement::Id,
                                        Pm10ConcentrationMeasurement::Attributes::MeasuredValue::Id,
                                        readings.pm10) && success;
    success = updateStandardMeasurement(CarbonDioxideConcentrationMeasurement::Id,
                                        CarbonDioxideConcentrationMeasurement::Attributes::MeasuredValue::Id,
                                        readings.co2) && success;

    esp_matter_attr_val_t pm4Value = esp_matter_float(readings.pm4);
    esp_matter_attr_val_t vocIndexValue = esp_matter_float(readings.vocIndex);
    esp_matter_attr_val_t noxIndexValue = esp_matter_float(readings.noxIndex);
    success = updateAttributeVal(kSen66VendorClusterId, kPm4AttributeId, &pm4Value) && success;
    success = updateAttributeVal(kSen66VendorClusterId, kVocIndexAttributeId, &vocIndexValue) && success;
    success = updateAttributeVal(kSen66VendorClusterId, kNoxIndexAttributeId, &noxIndexValue) && success;
    return success;
  }

  bool started = false;
  SensorReadings readings;
};

MatterSen66AirQualityEndpoint airQualityEndpoint;

bool waitForInitialReading(SensorReadings &readings) {
  Serial.println("Ignoring SEN66 readings during the 60-second startup warm-up.");
  const uint32_t warmupStartedAt = millis();
  while (millis() - warmupStartedAt < kSensorWarmupMs) {
    delay(100);
  }

  const uint32_t startedAt = millis();
  while (millis() - startedAt < kSensorStartupTimeoutMs) {
    uint8_t padding = 0;
    bool dataReady = false;
    const int16_t error = sen66.getDataReady(padding, dataReady);
    if (error != 0) {
      reportSensorError("getDataReady during startup", error);
      return false;
    }
    if (dataReady) {
      return readSensorValues(readings);
    }
    delay(100);
  }
  Serial.println("Timed out waiting for the SEN66 first measurement.");
  return false;
}

void printReadings(const SensorReadings &readings) {
  Serial.printf("PM1.0 %.1f, PM2.5 %.1f, PM4.0 %.1f, PM10 %.1f ug/m3 | "
                "RH %.2f%%, Temp %.2f C | VOC index %.1f, NOx index %.1f, CO2 %u ppm\r\n",
                readings.pm1, readings.pm25, readings.pm4, readings.pm10, readings.humidity,
                readings.temperature, readings.vocIndex, readings.noxIndex, readings.co2);
}

void publishReadings(const SensorReadings &readings) {
  const bool temperatureOk = temperatureEndpoint.setTemperature(readings.temperature);
  const bool humidityOk = humidityEndpoint.setHumidity(readings.humidity);
  const bool airQualityOk = airQualityEndpoint.setReadings(readings);
  if (!temperatureOk || !humidityOk || !airQualityOk) {
    log_e("Failed to publish one or more SEN66 values to Matter.");
  }
  printReadings(readings);
}

void tryRecoverSensor() {
  lastSensorRetryMs = millis();
  if (startSensorMeasurement()) {
    sensorStarted = true;
    Serial.println("SEN66 measurement restarted.");
  }
}

void performCo2ForcedRecalibration() {
  if (!sensorStarted) {
    Serial.println("CO2 recalibration skipped because SEN66 measurement is not running.");
    return;
  }

  Serial.printf("Stopping SEN66 measurement for CO2 recalibration to %u ppm.\r\n",
                kCo2CalibrationTargetPpm);
  sensorStarted = false;
  const int16_t stopError = sen66.stopMeasurement();
  if (stopError != 0) {
    reportSensorError("stopMeasurement before CO2 recalibration", stopError);
    tryRecoverSensor();
    return;
  }

  uint16_t correction = 0;
  const int16_t calibrationError =
      sen66.performForcedCo2Recalibration(kCo2CalibrationTargetPpm, correction);
  if (calibrationError != 0) {
    reportSensorError("performForcedCo2Recalibration", calibrationError);
  } else if (correction == 0xFFFF) {
    Serial.println("SEN66 CO2 forced recalibration failed (sensor returned 0xFFFF).");
  } else {
    const int32_t correctionOffsetPpm = static_cast<int32_t>(correction) - 0x8000;
    Serial.printf("SEN66 CO2 recalibration succeeded; applied correction offset: %ld ppm.\r\n",
                  static_cast<long>(correctionOffsetPpm));
  }

  const int16_t startError = sen66.startContinuousMeasurement();
  if (startError != 0) {
    reportSensorError("startContinuousMeasurement after CO2 recalibration", startError);
    lastSensorRetryMs = millis();
    return;
  }

  sensorStarted = true;
  lastSensorPollMs = millis();
  Serial.println("SEN66 continuous measurement resumed.");
}

void initializeCalibrationButton() {
  pinMode(kCalibrationButtonPin, INPUT_PULLUP);
  const bool pressed = digitalRead(kCalibrationButtonPin) == LOW;
  calibrationButtonRawPressed = pressed;
  calibrationButtonStablePressed = pressed;
  calibrationButtonTriggered = pressed;
  calibrationButtonRawChangedMs = millis();
  calibrationButtonPressedMs = calibrationButtonRawChangedMs;
}

void updateCalibrationButton() {
  const uint32_t now = millis();
  const bool rawPressed = digitalRead(kCalibrationButtonPin) == LOW;
  if (rawPressed != calibrationButtonRawPressed) {
    calibrationButtonRawPressed = rawPressed;
    calibrationButtonRawChangedMs = now;
  }

  if (rawPressed != calibrationButtonStablePressed &&
      now - calibrationButtonRawChangedMs >= kCalibrationButtonDebounceMs) {
    calibrationButtonStablePressed = rawPressed;
    if (calibrationButtonStablePressed) {
      calibrationButtonPressedMs = now;
      calibrationButtonTriggered = false;
      Serial.println("CO2 recalibration button pressed; hold for 3 seconds to run.");
    } else {
      calibrationButtonTriggered = false;
    }
  }

  if (calibrationButtonStablePressed && !calibrationButtonTriggered &&
      now - calibrationButtonPressedMs >= kCalibrationButtonHoldMs) {
    calibrationButtonTriggered = true;
    Serial.println("CO2 recalibration requested. Ensure the sensor is in stable, known 420 ppm air.");
    performCo2ForcedRecalibration();
  }
}

void waitForMatterReady() {
  constexpr uint32_t kMatterReadyTimeoutMs = 5 * 60 * 1000;
  if (!Matter.isStackStarted()) {
    halt("Matter stack is not running; commissioning codes are unavailable.");
  }

  if (!Matter.isDeviceCommissioned()) {
    const String manualPairingCode = Matter.getManualPairingCode();
    const String onboardingQRCodeUrl = Matter.getOnboardingQRCodeUrl();
    if (manualPairingCode.isEmpty() || onboardingQRCodeUrl.isEmpty()) {
      halt("Failed to generate Matter commissioning codes.");
    }

    Serial.println("Matter device is ready for commissioning over Thread.");
    Serial.printf("Manual pairing code: %s\r\n", manualPairingCode.c_str());
    Serial.printf("QR code URL: %s\r\n", onboardingQRCodeUrl.c_str());
    Serial.println("Use a Matter controller app to scan the QR code or enter the manual code.");
  } else {
    Serial.println("Matter device is commissioned; waiting for its controller.");
  }

  const uint32_t startedAt = millis();
  uint32_t lastStatusAt = 0;
  while (true) {
    const bool commissioned = Matter.isDeviceCommissioned();
    const bool connected = Matter.isDeviceConnected();
    const bool online = Matter.isOnline();
    const uint32_t now = millis();

    if (lastStatusAt == 0 || now - lastStatusAt >= 10000) {
      Serial.printf("[Matter] commissioned=%s connected=%s controller=%s\r\n",
                    commissioned ? "yes" : "no", connected ? "yes" : "no",
                    online ? "connected" : "waiting");
      lastStatusAt = now;
    }
    if (online) {
      Serial.println("Matter controller connection is ready.");
      return;
    }
    if (now - startedAt >= kMatterReadyTimeoutMs) {
      break;
    }
    delay(200);
  }

  if (!Matter.isDeviceCommissioned()) {
    Serial.println("Matter commissioning timed out; restarting for another attempt.");
    delay(500);
    ESP.restart();
    halt("Matter restart failed after commissioning timeout.");
  }
  Serial.println("Matter device is commissioned but its controller is not connected yet; continuing.");
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(100);

  Serial.println("Starting SEN66 Air Quality Sensor with Matter-over-Thread support.");
  initializeCalibrationButton();

  Wire.begin(kSdaPin, kSclPin);
  Wire.setClock(100000);
  sen66.begin(Wire, SEN66_I2C_ADDR_6B);

  if (!startSensorMeasurement()) {
    halt("Unable to start SEN66 continuous measurement.");
  }
  sensorStarted = true;

  SensorReadings initialReadings;
  if (!waitForInitialReading(initialReadings)) {
    halt("SEN66 did not provide an initial valid measurement.");
  }

  if (!Matter.isNetworkSupported(MATTER_NETWORK_THREAD)) {
    halt("Matter-over-Thread is not enabled for this ESP32-C6 build.");
  }
  if (!Matter.isBLECommissioningEnabled()) {
    halt("Thread commissioning over BLE is unavailable in this build.");
  }
  if (!Matter.selectNetwork(MATTER_NETWORK_THREAD)) {
    halt("Failed to select Matter over Thread.");
  }

  if (!temperatureEndpoint.begin(initialReadings.temperature) ||
      !humidityEndpoint.begin(initialReadings.humidity) ||
      !airQualityEndpoint.begin(initialReadings)) {
    halt("Failed to create all SEN66 Matter sensor endpoints.");
  }

  // Set device identification BEFORE Matter.begin()
  Matter.setVendorName("RJG2");
  Matter.setProductName("Air Quality Sensor");
  Matter.setSerialNumber("RJG2-MT-0002");

  Matter.begin();
  if (!Matter.isStackStarted()) {
    halt("Matter stack failed to start.");
  }
  waitForMatterReady();

  publishReadings(initialReadings);
  lastSensorPollMs = millis();
}

void loop() {
  matterRestartIfNoFabric();
  updateCalibrationButton();

  const uint32_t now = millis();
  if (now - lastSensorPollMs >= kSensorPollIntervalMs) {
    lastSensorPollMs = now;

    if (!sensorStarted) {
      if (now - lastSensorRetryMs >= kSensorRetryIntervalMs) {
        tryRecoverSensor();
      }
    } else {
      uint8_t padding = 0;
      bool dataReady = false;
      const int16_t error = sen66.getDataReady(padding, dataReady);
      if (error != 0) {
        reportSensorError("getDataReady", error);
        sensorStarted = false;
        lastSensorRetryMs = now;
      } else if (dataReady) {
        SensorReadings readings;
        if (readSensorValues(readings)) {
          publishReadings(readings);
        } else {
          sensorStarted = false;
          lastSensorRetryMs = now;
        }
      }
    }
  }
  delay(10);
}
