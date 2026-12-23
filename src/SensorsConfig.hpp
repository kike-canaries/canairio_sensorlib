#ifndef SensorsConfig_hpp
#define SensorsConfig_hpp

/**
 * Compile-time sensor selection.
 *
 * By default every supported sensor is built in. Drivers that are left out
 * are not linked, which saves flash on boards that only use a few sensors.
 *
 * Two ways to choose, with build flags:
 *
 *  - Leave some sensors out:
 *      -D SLIB_DISABLE_SPS30 -D SLIB_DISABLE_SEN5X
 *
 *  - Build only the sensors you list:
 *      -D SLIB_SELECT_SENSORS -D SLIB_ENABLE_SCD4X -D SLIB_ENABLE_BME280
 *
 * SLIB_DISABLE_<NAME> also applies together with SLIB_SELECT_SENSORS.
 * Names: see the list below. A sensor that is left out is never detected,
 * its public object (for example sensors.scd30) does not exist, and its
 * getters return the default values.
 *
 * GCJA5 and SPS30 cover both their I2C and UART versions. PMS is the generic
 * UART particle meter (Plantower, Honeywell). The DHT sensors keep their own
 * DHT11_ENABLED flag.
 */

#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SCD30)) && !defined(SLIB_DISABLE_SCD30)
#define SLIB_HAS_SCD30 1
#else
#define SLIB_HAS_SCD30 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SCD4X)) && !defined(SLIB_DISABLE_SCD4X)
#define SLIB_HAS_SCD4X 1
#else
#define SLIB_HAS_SCD4X 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SEN5X)) && !defined(SLIB_DISABLE_SEN5X)
#define SLIB_HAS_SEN5X 1
#else
#define SLIB_HAS_SEN5X 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SGP41)) && !defined(SLIB_DISABLE_SGP41)
#define SLIB_HAS_SGP41 1
#else
#define SLIB_HAS_SGP41 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SPS30)) && !defined(SLIB_DISABLE_SPS30)
#define SLIB_HAS_SPS30 1
#else
#define SLIB_HAS_SPS30 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_GCJA5)) && !defined(SLIB_DISABLE_GCJA5)
#define SLIB_HAS_GCJA5 1
#else
#define SLIB_HAS_GCJA5 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_AM232X)) && !defined(SLIB_DISABLE_AM232X)
#define SLIB_HAS_AM232X 1
#else
#define SLIB_HAS_AM232X 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SHT31)) && !defined(SLIB_DISABLE_SHT31)
#define SLIB_HAS_SHT31 1
#else
#define SLIB_HAS_SHT31 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_BME280)) && !defined(SLIB_DISABLE_BME280)
#define SLIB_HAS_BME280 1
#else
#define SLIB_HAS_BME280 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_BMP280)) && !defined(SLIB_DISABLE_BMP280)
#define SLIB_HAS_BMP280 1
#else
#define SLIB_HAS_BMP280 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_BME680)) && !defined(SLIB_DISABLE_BME680)
#define SLIB_HAS_BME680 1
#else
#define SLIB_HAS_BME680 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_AHTXX)) && !defined(SLIB_DISABLE_AHTXX)
#define SLIB_HAS_AHTXX 1
#else
#define SLIB_HAS_AHTXX 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_DFRCO)) && !defined(SLIB_DISABLE_DFRCO)
#define SLIB_HAS_DFRCO 1
#else
#define SLIB_HAS_DFRCO 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_DFRNH3)) && !defined(SLIB_DISABLE_DFRNH3)
#define SLIB_HAS_DFRNH3 1
#else
#define SLIB_HAS_DFRNH3 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_DFRNO2)) && !defined(SLIB_DISABLE_DFRNO2)
#define SLIB_HAS_DFRNO2 1
#else
#define SLIB_HAS_DFRNO2 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_DFRO3)) && !defined(SLIB_DISABLE_DFRO3)
#define SLIB_HAS_DFRO3 1
#else
#define SLIB_HAS_DFRO3 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_NOISE)) && !defined(SLIB_DISABLE_NOISE)
#define SLIB_HAS_NOISE 1
#else
#define SLIB_HAS_NOISE 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_CAJOE)) && !defined(SLIB_DISABLE_CAJOE)
#define SLIB_HAS_CAJOE 1
#else
#define SLIB_HAS_CAJOE 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_MHZ19)) && !defined(SLIB_DISABLE_MHZ19)
#define SLIB_HAS_MHZ19 1
#else
#define SLIB_HAS_MHZ19 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_CM1106)) && !defined(SLIB_DISABLE_CM1106)
#define SLIB_HAS_CM1106 1
#else
#define SLIB_HAS_CM1106 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SAIRS8)) && !defined(SLIB_DISABLE_SAIRS8)
#define SLIB_HAS_SAIRS8 1
#else
#define SLIB_HAS_SAIRS8 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_PMS)) && !defined(SLIB_DISABLE_PMS)
#define SLIB_HAS_PMS 1
#else
#define SLIB_HAS_PMS 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_SDS011)) && !defined(SLIB_DISABLE_SDS011)
#define SLIB_HAS_SDS011 1
#else
#define SLIB_HAS_SDS011 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_IKEAVK)) && !defined(SLIB_DISABLE_IKEAVK)
#define SLIB_HAS_IKEAVK 1
#else
#define SLIB_HAS_IKEAVK 0
#endif
#if (!defined(SLIB_SELECT_SENSORS) || defined(SLIB_ENABLE_PM5003T)) && \
    !defined(SLIB_DISABLE_PM5003T)
#define SLIB_HAS_PM5003T 1
#else
#define SLIB_HAS_PM5003T 0
#endif

/// Any DFRobot gravity gas sensor
#define SLIB_HAS_DFRGAS (SLIB_HAS_DFRCO || SLIB_HAS_DFRNH3 || SLIB_HAS_DFRNO2 || SLIB_HAS_DFRO3)

#endif  // SensorsConfig_hpp
