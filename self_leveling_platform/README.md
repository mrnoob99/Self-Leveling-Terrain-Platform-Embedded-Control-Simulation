# Self-Leveling Terrain Platform — simulation starter

An educational single-axis feedback-control project. The goal is to keep a virtual tabletop platform horizontal (0 degrees) while its base tilt changes. The controller runs in C++ and the telemetry is analyzed using Python. The Arduino sketch runs the **virtual plant and synthetic sensor internally**, not a physical IMU or servo. No physical hardware is needed.

This is an AI-assisted starter implementation for learning and independent experimentation. The included baseline results were produced by running the supplied desktop C++ program. They are not measurements of physical hardware or evidence of independent student work. The Arduino/Wokwi version has not been compiled or run in the environment where this package was created.

## System overview

```mermaid
flowchart LR
    R[Target: 0 deg] --> C[P / PI / PID controller]
    C --> A[Virtual actuator dynamics]
    A --> P[Platform angle]
    B[Base inclination disturbance] --> P
    P --> S[Synthetic angle sensor + noise]
    S --> F[Low-pass filter]
    F --> C
    C --> L[CSV telemetry]
    P --> L
    L --> D[Python analysis]
```

### Model and assumptions

- True platform angle = base inclination + relative actuator angle q.
- Virtual actuator equation: q'' + 2*zeta*wn*q' + wn^2*q = wn^2*u, with wn = 7 rad/s and zeta = 0.75. This is an illustrative, uncalibrated model.
- Fixed simulation step: 0.02 s (50 Hz). Semi-implicit Euler update of velocity then angle.
- Synthetic sensor noise: two sine components of 0.25 and 0.12 degrees. This is not an MPU6050 measurement or sensor fusion algorithm.
- First-order low-pass filter: filtered += 0.45 * (measured - filtered).
- Controller: error = target - filtered angle. The derivative acts on measured (filtered) angle and is smoothed. The integral contribution is conditionally updated to reduce windup. Command limited to +/-25 degrees; this is a model constraint, not a physical safety limit.
- P: Kp = 1.8; PI: Kp = 1.8, Ki = 2.5; PID: Kp = 1.8, Ki = 2.5, Kd = 0.30. These gains are illustrative, not optimized.
- Base tilt: 0 degrees initially, +12 at 2 s, -8 at 6 s, 0 at 10 s. Simulation ends at 15 s.

## Fastest way to run on Windows (browser)

1. Extract the ZIP. Open https://wokwi.com/projects/new/arduino-uno.
2. Replace the contents of `sketch.ino` with `arduino/self_leveling/self_leveling.ino`.
3. Create a new code tab/file called `control.h` and paste `arduino/self_leveling/control.h` into it. If the editor does not support creating that tab, paste the contents of `control.h` above the sketch code and remove the `#include "control.h"` line from the sketch. Leave the default Arduino Uno board, or paste the supplied `diagram.json` into its tab.
4. Press Start Simulation. Open the Serial Monitor. It should emit a CSV header and 750 lines of model output at a nominal 50 Hz. The default mode is PID; change `MODE` to 0 or 1 for P or PI, then restart.
5. Save clean serial CSV output (header + data only) as a file, and run the Python analysis below with that file. A single-mode file is supported. The desktop baseline already contains all three modes.

No Arduino sensor libraries or external wiring are required. Wokwi reference: https://docs.wokwi.com/diagram-format and https://docs.wokwi.com/guides/serial-monitor. Browser interface and Arduino compilation have not been independently tested for this package.

## Reproduce the baseline (desktop C++)

Use a C++11 or newer compiler. In a terminal opened in the extracted project directory:

Linux/macOS (g++ or substitute clang++):

```sh
g++ -std=c++11 -Wall -Wextra -pedantic native/main.cpp -o leveling_sim
./leveling_sim > results/simulation.csv
python3 -m pip install -r requirements.txt
python3 analysis/analyze.py
```

Windows with g++ already installed (Command Prompt, not PowerShell, to avoid UTF-16 output in legacy PowerShell):

```bat
g++ -std=c++11 -Wall -Wextra -pedantic native/main.cpp -o leveling_sim.exe
leveling_sim.exe > results\simulation.csv
py -m pip install -r requirements.txt
py analysis\analyze.py
```

Or use the included baseline CSV without compiling anything: install the Python dependencies and run the analysis script. For telemetry captured elsewhere use `py analysis\analyze.py my_data.csv --out my_results` on Windows (or python3 on Linux/macOS).

## Results and limitations

The supplied baseline is from the actual desktop execution of the model, with finite-angle and actuator-command-bound assertions enabled. It has 750 rows per mode. The Python script plots platform response, actuator command, and sensor errors, and computes metrics for each disturbance segment. Settling means all remaining samples of that segment stay within +/-1 degree of the target; a blank means this did not occur. RMS error is calculated across each segment; final error is the mean absolute angle during the last second of that segment.

In the +12-degree segment (2–6 s), P retains about 4.28 degrees of final mean absolute error; PI gives 0.139 degrees and PID gives 0.202 degrees. PI also settles faster in that segment (1.46 vs 1.76 s). PID is not necessarily better: derivative action, gains, filter delay and noise matter. The filter can reduce noise but cause transient lag. These are model-specific results, not physical measurements. Real actuators, friction, backlash, timing, saturation and IMU calibration would require separate investigation.

## Your own experiments (before listing this in a CV)

1. Run the program yourself and check the graphs. Explain why P has residual error and why the integral term helps.
2. Change Ki or Kd in `control.h`, one parameter at a time, and rerun. Keep the baseline in a separate directory so you can compare.
3. Change the terrain function or synthetic noise and investigate the effect on settling time and error. Record your settings, outcomes and what surprised you in `EXPERIMENT_LOG.md`.
4. Try to explain the virtual plant, the filter, and anti-windup logic without reading the code. Describe what would be needed to validate a physical prototype in a supervised lab.
5. If you publish your own version, identify AI-assisted starter code and distinguish it from your own changes, tests and conclusions. For RIGI, application materials must reflect your own ideas and actual experience; check its current AI-use rules. Do not describe this as physical hardware or independent original development.

## Files

- `arduino/self_leveling/self_leveling.ino`: Arduino serial simulation loop.
- `arduino/self_leveling/control.h`: Shared virtual model, filter and feedback controller.
- `arduino/self_leveling/diagram.json`: Optional Arduino Uno-only Wokwi setup.
- `native/main.cpp`: Desktop C++ runner and basic assertions.
- `analysis/analyze.py`: Plots and numerical metrics.
- `requirements.txt`: Python dependencies.
- `results/simulation.csv`: Generated baseline telemetry.
- `results/controller_comparison.png`: Generated baseline plot.
- `results/metrics.csv`: Generated per-segment metrics.
- `EXPERIMENT_LOG.md`: Blank worksheet for your own tests.
