# glidepath

Flight software in C++ that takes off, flies and lands a simulated Cessna 172.

It lands itself on runway 31 at Palo Alto airport in crosswinds up to 10 knots, within 1.5 m of the centerline.

![The aircraft landing in a 10 knot crosswind](docs/media/landing.gif)

## Method

```mermaid
flowchart LR
  aircraft[Simulated aircraft] -- noisy sensors --> estimator[Position tracking]
  estimator --> guidance[Guidance]
  guidance --> autopilot[Autopilot]
  autopilot -- controls --> aircraft
```

- **Position tracking:** Kalman filter for position and speed, Mahony filter for attitude.
- **Guidance:** follows the flight plan, then the glideslope, flare and braking.
- **Autopilot:** PI loops that move the controls 40 times a second.

The aircraft is simulated in [JSBSim](https://github.com/JSBSim-Team/jsbsim).

## Build and run

Ubuntu on x86-64.

```
sudo apt install clang clang-format clang-tidy cmake git ninja-build
make build
make test
make view                        # fly the 10 knot crosswind landing, open it in Rerun (needs uv)
build/release/glidepath --help   # list of flights
```
