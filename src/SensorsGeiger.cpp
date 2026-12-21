// CanAirIO sensorlib — CAJOE Geiger public facade.
#include "Sensors.hpp"

/**
 * @brief Enable Geiger sensor on specific pin
 * @param gpio number or pin.
 */
void Sensors::enableGeigerSensor(int gpio) {
#if SLIB_HAS_CAJOE
  _geiger.enable(gpio);
#else
  (void)gpio;
#endif
}

/**
 * @brief get Geiger count. Tics in the last 60secs
 * @return CPM
 */
uint32_t Sensors::getGeigerCPM(void) const {
#if SLIB_HAS_CAJOE
  return _geiger.cpm();
#else
  return 0;
#endif
}

/**
 * @brief get Geiger count in uSv/h units
 * @return CPM * J305 conversion factor
 */
float Sensors::getGeigerMicroSievertHour(void) const {
#if SLIB_HAS_CAJOE
  return _geiger.microSievertHour();
#else
  return 0.0;
#endif
}
