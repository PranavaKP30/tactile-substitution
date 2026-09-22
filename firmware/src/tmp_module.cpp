#include "Arduino.h"
#include <Wire.h>

#include "tmp_module.hpp"

TMPModule::TMPModule(void) {}

TMPModule::~TMPModule(void) {
  if (i2c_dev)
    delete i2c_dev;
  if (config_reg)
    delete config_reg;
  if (temp_reg)
    delete temp_reg;
}

bool TMPModule::begin(uint8_t i2c_address, TwoWire *wire,
                            int32_t sensor_id) {
  i2c_dev = 
    new Adafruit_I2CDevice(i2c_address, wire);

  if (!i2c_dev->begin()) {
    return false;
  }

  return _init(sensor_id);
}

bool TMPModule::_init(int32_t sensor_id) {

  Adafruit_BusIO_Register chip_id = 
    Adafruit_BusIO_Register(i2c_dev, TMP117_WHOAMI, 2, MSBFIRST);
  uint8_t buffer[2];
  if (!chip_id.read(buffer, 2)) {
    return false;
  }
  if ((buffer[0] << 8 | buffer[1]) != WHOAMI_ANSWER) {
    return false;
  }
  _sensorid_temp = sensor_id;
  config_reg = 
    new Adafruit_BusIO_Register(i2c_dev, TMP117_CONFIGURATION, 2, MSBFIRST);

  temp_reg = 
    new Adafruit_BusIO_Register(i2c_dev, TMP117_TEMP_DATA, 2, MSBFIRST);

  reset();

  return true;
}

void TMPModule::reset(void) {
  Adafruit_BusIO_RegisterBits sw_reset =
      Adafruit_BusIO_RegisterBits(config_reg, 1, 1);

  sw_reset.write(1);
  delay(2); // datasheet specifies 2ms for reset
  waitForData();
}

bool TMPModule::getEvent(sensors_event_t *temp) {
  uint32_t t = millis();

  readAlertsDRDY();

  unscaled_temp = (int16_t)temp_reg->read();

  memset(temp, 0, sizeof(sensors_event_t));
  temp->version = sizeof(sensors_event_t);
  temp->sensor_id = _sensorid_temp;
  temp->type = SENSOR_TYPE_AMBIENT_TEMPERATURE;
  temp->timestamp = t;
  temp->temperature = (unscaled_temp * TMP117_RESOLUTION);
  return true;
}

void TMPModule::getSensor(sensor_t *sensor) {
  memset(sensor, 0, sizeof(sensor_t));

  strncpy(sensor->name, "TMP117", sizeof(sensor->name) - 1);
  sensor->name[sizeof(sensor->name) - 1] = 0;
  sensor->version = 1;
  sensor->sensor_id = _sensorid_temp;
  sensor->type = SENSOR_TYPE_AMBIENT_TEMPERATURE;
  sensor->min_delay = 0;
  sensor->min_value = -55.0;
  sensor->max_value = 150.0;
  sensor->resolution = TMP117_RESOLUTION;
}

bool TMPModule::getAlerts(tmp117_alerts_t *alerts) {
  readAlertsDRDY();
  memset(alerts, 0, sizeof(tmp117_alerts_t));
  alerts->high = alert_drdy_flags.high;
  alerts->low = alert_drdy_flags.low;
  alerts->data_ready = alert_drdy_flags.data_ready;

  return true;
}

float TMPModule::getLowThreshold(void) {
  Adafruit_BusIO_Register low_threshold_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_T_LOW_LIMIT, 2, MSBFIRST);

  return (int16_t)low_threshold_reg.read() * TMP117_RESOLUTION;
}

bool TMPModule::setLowThreshold(float low_threshold) {
  Adafruit_BusIO_Register low_threshold_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_T_LOW_LIMIT, 2, MSBFIRST);

  return low_threshold_reg.write(low_threshold / TMP117_RESOLUTION);
}

float TMPModule::getHighThreshold(void) {
  Adafruit_BusIO_Register high_threshold_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_T_HIGH_LIMIT, 2, MSBFIRST);

  return (int16_t)high_threshold_reg.read() * TMP117_RESOLUTION;
}

bool TMPModule::setHighThreshold(float high_threshold) {
  Adafruit_BusIO_Register high_threshold_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_T_HIGH_LIMIT, 2, MSBFIRST);

  return high_threshold_reg.write(high_threshold / TMP117_RESOLUTION);
}

void TMPModule::interruptsActiveLow(bool active_low) {

  Adafruit_BusIO_RegisterBits active_low_bit =
      Adafruit_BusIO_RegisterBits(config_reg, 1, 3);
  active_low_bit.write(active_low);
}

bool TMPModule::interruptsActiveLow(void) {

  Adafruit_BusIO_RegisterBits active_low_bit =
      Adafruit_BusIO_RegisterBits(config_reg, 1, 3);
  return active_low_bit.read();
}

float TMPModule::getOffset(void) {
  Adafruit_BusIO_Register temp_offset_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_TEMP_OFFSET, 2, MSBFIRST);
  return temp_offset_reg.read() * TMP117_RESOLUTION;
}

bool TMPModule::setOffset(float offset) {
  if ((offset > 256.0) || (offset < -256.0)) {
    return false;
  }
  Adafruit_BusIO_Register temp_offset_reg =
      Adafruit_BusIO_Register(i2c_dev, TMP117_TEMP_OFFSET, 2, MSBFIRST);
  int16_t offset_lsb = (int16_t)round(offset / TMP117_RESOLUTION);

  bool success = temp_offset_reg.write(offset_lsb);
  if (success)
    waitForData();
  return success;
}

bool TMPModule::thermAlertModeEnabled(bool therm_enabled) {
  Adafruit_BusIO_RegisterBits therm_enable_bit =
      Adafruit_BusIO_RegisterBits(config_reg, 1, 4);
  return therm_enable_bit.write(therm_enabled);
}

bool TMPModule::thermAlertModeEnabled(void) {
  Adafruit_BusIO_RegisterBits therm_enable_bit =
      Adafruit_BusIO_RegisterBits(config_reg, 1, 4);
  return therm_enable_bit.read();
}

tmp117_average_count_t TMPModule::getAveragedSampleCount(void) {
  Adafruit_BusIO_RegisterBits average_count_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 2, 5);
  return (tmp117_average_count_t)average_count_bits.read();
}

bool TMPModule::setAveragedSampleCount(tmp117_average_count_t count) {
  Adafruit_BusIO_RegisterBits average_count_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 2, 5);
  return average_count_bits.write(count);
}

tmp117_delay_t TMPModule::getReadDelay(void) {
  Adafruit_BusIO_RegisterBits read_delay_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 3, 7);
  return (tmp117_delay_t)read_delay_bits.read();
}

bool TMPModule::setReadDelay(tmp117_delay_t delay) {
  Adafruit_BusIO_RegisterBits read_delay_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 3, 7);
  return read_delay_bits.write(delay);
}

tmp117_mode_t TMPModule::getMeasurementMode(void) {
  Adafruit_BusIO_RegisterBits mode_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 2, 10);
  return (tmp117_mode_t)mode_bits.read();
}

bool TMPModule::setMeasurementMode(tmp117_mode_t mode) {
  Adafruit_BusIO_RegisterBits mode_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 2, 10);
  return mode_bits.write(mode);
}

void TMPModule::waitForData(void) {
  while (!dataReady()) {
    delay(1);
  }
}

bool TMPModule::dataReady(void) {
  readAlertsDRDY();
  return alert_drdy_flags.data_ready;
}

void TMPModule::readAlertsDRDY(void) {
  Adafruit_BusIO_RegisterBits alert_drdy_bits =
      Adafruit_BusIO_RegisterBits(config_reg, 3, 13);
  uint8_t alert_bits = alert_drdy_bits.read();

  alert_drdy_flags.data_ready = (alert_bits & DRDY_ALRT_FLAG) > 0;


  if (alert_drdy_flags.data_ready) {
    alert_drdy_flags.high = (alert_bits & HIGH_ALRT_FLAG) > 0;
    alert_drdy_flags.low = (alert_bits & LOW_ALRT_FLAG) > 0;
  }
}