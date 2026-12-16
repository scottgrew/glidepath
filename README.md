# glidepath

Flight software in C++ that takes off, flies and lands a simulated Cessna 172. It lands on runway 31 at Palo Alto airport in crosswinds up to 10 knots. The aircraft is simulated in [JSBSim](https://github.com/JSBSim-Team/jsbsim).

## Method

```mermaid
flowchart LR
  aircraft[Simulated aircraft] -- noisy sensors --> estimator[Position and attitude tracking]
  estimator --> guidance[Guidance, landing, takeoff]
  estimator --> autopilot[Autopilot]
  guidance -- targets --> autopilot
  autopilot -- elevator, aileron, rudder, throttle --> aircraft
```

- Attitude comes from a Mahony filter on the gyro, accelerometer and magnetometer.
- Position and velocity come from a Kalman filter on GPS, barometer, radar altimeter and accelerometer.
- L1 guidance steers along the flight plan and the runway centerline.
- The landing follows a 3° glideslope, flares at 6 m, then steers and brakes to a stop.
- In a crosswind the aircraft flies pointed into the wind and turns to line up with the runway before touchdown.
- The autopilot uses PI loops with rate damping. They run 40 times a second.

The takeoff and cruise flights use the simulator's true state. The landings use the sensors.

## Results

20 landings per wind, each with different sensor noise. All 100 stopped on the runway. The table shows the worst of each 20.

| crosswind | off center at touchdown | heading error | sink rate |
|---|---|---|---|
| none | 0.5 m | 0.1° | 0.6 m/s |
| 5 kt left | 0.4 m | 0.1° | 0.7 m/s |
| 5 kt right | 1.0 m | 0.1° | 0.7 m/s |
| 10 kt left | 0.7 m | 0.2° | 0.8 m/s |
| 10 kt right | 1.3 m | 0.3° | 0.9 m/s |

- Touchdown is 200 to 240 m past the start of the 744 m runway.
- After the first 5 seconds, the position estimate stays within 0.9 m horizontally and 0.2 m in altitude.
- The wind is steady, with no gusts.

## Build and run

Ubuntu on x86-64.

```
sudo apt install clang clang-format clang-tidy cmake git ninja-build libzstd-dev liblz4-dev
make build
make test
build/release/glidepath --scenario autoland_xwind_right_10   # writes flight.csv
build/release/glidepath --help                               # all flights and options
```

`make live` shows the flight in Lichtblick. `make flightgear` and `make fly` show it in FlightGear.
