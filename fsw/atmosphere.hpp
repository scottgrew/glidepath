// International Standard Atmosphere (troposphere).
#pragma once
#include <cmath>

namespace glidepath::fsw {

inline constexpr double kSeaLevelDensityKgM3 = 1.225;
inline constexpr double kSeaLevelPressurePa = 101325.0;
inline constexpr double kSeaLevelTemperatureK = 288.15;
inline constexpr double kLapseRateKPerM = 0.0065;
inline constexpr double kPressureExponent = 5.255876;

inline double IsaTemperatureK(double altitude_m) noexcept {
  return kSeaLevelTemperatureK - kLapseRateKPerM * altitude_m;
}

inline double IsaPressurePa(double altitude_m) noexcept {
  return kSeaLevelPressurePa *
         std::pow(IsaTemperatureK(altitude_m) / kSeaLevelTemperatureK,
                  kPressureExponent);
}

inline double IsaAltitudeM(double pressure_pa) noexcept {
  return kSeaLevelTemperatureK / kLapseRateKPerM *
         (1.0 -
          std::pow(pressure_pa / kSeaLevelPressurePa, 1.0 / kPressureExponent));
}

// Density where the pressure is pressure_pa at the standard temperature of
// altitude_m.
inline double IsaDensityKgM3(double pressure_pa, double altitude_m) noexcept {
  constexpr double kGasConstant = 287.05287;
  return pressure_pa / (kGasConstant * IsaTemperatureK(altitude_m));
}

}  // namespace glidepath::fsw
