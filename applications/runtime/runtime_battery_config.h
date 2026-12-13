#ifndef FLIGHT_RUNTIME_BATTERY_CONFIG_H
#define FLIGHT_RUNTIME_BATTERY_CONFIG_H

/* A bench image may use zero thresholds. Hardware qualification explicitly
 * requires a native INA228 transport and a verified, complete voltage policy. */
#if defined(FLIGHT_REQUIRE_BATTERY_POLICY) && \
    (!defined(FLIGHT_INA228) || !defined(BSP_USING_HARD_I2C2) || \
     defined(FLIGHT_SIM_LINK) || !FLIGHT_BATTERY_ARM_MV)
#error "Battery qualification requires native INA228 on I2C2 and verified nonzero pack thresholds"
#endif

#if FLIGHT_BATTERY_ARM_MV || FLIGHT_BATTERY_LOW_MV || FLIGHT_BATTERY_CRITICAL_MV
#if !(FLIGHT_BATTERY_ARM_MV > FLIGHT_BATTERY_LOW_MV && \
      FLIGHT_BATTERY_LOW_MV > FLIGHT_BATTERY_CRITICAL_MV && \
      FLIGHT_BATTERY_CRITICAL_MV > 0 && FLIGHT_BATTERY_ARM_MV <= 85000)
#error "Voltage policy requires 0 < critical < low < arm <= 85000 mV"
#endif
#endif

#endif
