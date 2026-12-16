// The JSBSim Cessna 172P plant. Only sim/plant.cpp includes JSBSim; feet,
// knots and degrees stay there.
#pragma once
#include "fsw/geodesy.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <memory>
#include <vector>

namespace JSBSim {
class FGFDMExec;
}
class SGPropertyNode;

namespace glidepath::sim {

inline constexpr double kRateHz = 120.0;  // JSBSim steps per second.

// A steady wind: speed over the ground and the true direction it blows from.
struct Wind {
  double speed_m_s = 0.0;
  double from_rad = 0.0;
};

struct InitialCondition {
  fsw::GeoPoint position{};
  double altitude_m{};  // Above mean sea level.
  double calibrated_airspeed_m_s{};
  double heading_rad{};  // True heading, 0 north, pi/2 east.
  double terrain_elevation_m = 0.0;
  // Start on the runway at rest; JSBSim cannot trim at 0 kt (it throws at
  // 10 kt), so the plant skips trim and the caller settles the gear first.
  bool on_ground = false;
  Wind wind{};
};

class Plant {
 public:
  // stream_to_flightgear sends the state to FlightGear over UDP on
  // localhost:5550 at 60 Hz of simulation time.
  Plant(const std::filesystem::path& jsbsim_root, const InitialCondition& ic,
        bool stream_to_flightgear = false);
  ~Plant();
  Plant(const Plant&) = delete;
  Plant& operator=(const Plant&) = delete;
  Plant(Plant&&) = delete;
  Plant& operator=(Plant&&) = delete;

  // Returns the normalised control positions JSBSim found at trim.
  fsw::ActuatorCommands trim_commands() const;
  // Applies controls for one simulation step at kRateHz.
  void step(const fsw::ActuatorCommands& controls);
  // Returns the current truth state in SI units.
  fsw::VehicleState truth() const;
  // Body specific force without gravity, m/s^2.
  Eigen::Vector3d specific_force() const;

 private:
  void Start(const InitialCondition& ic);

  std::unique_ptr<JSBSim::FGFDMExec> fdm_;
  // JSBSim's properties, looked up once, in the order of the tables in
  // plant.cpp.
  std::vector<SGPropertyNode*> commands_;
  std::vector<SGPropertyNode*> state_;
  std::array<SGPropertyNode*, 3> wheels_{};  // Nose, left main, right main.
  std::array<SGPropertyNode*, 3> specific_force_{};
  SGPropertyNode* steer_ = nullptr;
};

}  // namespace glidepath::sim
