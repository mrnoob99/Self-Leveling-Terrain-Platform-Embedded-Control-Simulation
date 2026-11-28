#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>
#include "../arduino/self_leveling/control.h"
using namespace leveling;
int main() {
  std::cout << "mode,time_s,base_deg,angle_deg,measured_deg,filtered_deg,command_deg\n";
  std::cout << std::fixed << std::setprecision(5);
  for (int mode = 0; mode < 3; ++mode) {
    Experiment experiment(mode);
    for (int k = 0; k < samples; ++k) {
      Row r = experiment.step(k);
      assert(std::isfinite(r.angle) && std::isfinite(r.command));
      assert(std::abs(r.command) <= 25.0001f);
      std::cout << modeName(mode) << ',' << r.time << ',' << r.base << ','
                << r.angle << ',' << r.measured << ',' << r.filtered << ',' << r.command << '\n';
    }
  }
}
