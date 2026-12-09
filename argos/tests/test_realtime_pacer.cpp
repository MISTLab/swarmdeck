#include "loop_functions/realtime_pacer.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

using swarmdeck::RealtimePacer;

static void Check(bool ok, const char* what) {
   if(!ok) throw std::runtime_error(what);
}

/* Runs `ticks` 10 ms ticks from `sim`, each costing `work_s` of wall time,
 * sleeping what the pacer asks; the wall time afterwards. */
static double Run(RealtimePacer& pacer, double factor, double& sim, double wall,
                  int ticks, double work_s) {
   for(int i = 0; i < ticks; ++i) {
      sim += 0.01;
      wall += work_s;
      wall += pacer.Wait(sim, factor, wall);
   }
   return wall;
}

int main() {
   /* Light ticks are held to the factor: 10 s of simulation in 10 s, or in
    * 10 / 0.7 s at a factor of 0.7. */
   for(double factor : {1.0, 0.7}) {
      RealtimePacer pacer;
      double sim = 0.0;
      double wall = Run(pacer, factor, sim, 100.0, 1000, 0.002);
      Check(std::fabs((wall - 100.0) - 10.0 / factor) < 0.02, "light ticks are not held to the factor");
   }
   /* One heavy tick in ten (a lidar render) is made up by the nine after it. */
   {
      RealtimePacer pacer;
      double sim = 0.0, wall = 100.0;
      for(int i = 0; i < 100; ++i) {
         wall = Run(pacer, 1.0, sim, wall, 1, 0.04);
         wall = Run(pacer, 1.0, sim, wall, 9, 0.002);
      }
      Check(std::fabs((wall - 100.0) - 10.0) < 0.05, "a heavy tick was not made up");
   }
   /* Twenty seconds at 0.8 of real time (ticks of 12.5 ms), then light ticks
    * again: the simulation does not run above its factor to catch up the four
    * seconds it lost. The old pacing ran the next 4 s of wall time at 2x. */
   {
      RealtimePacer pacer;
      double sim = 0.0;
      double wall = Run(pacer, 1.0, sim, 100.0, 1600, 0.0125);
      double sim_before = sim, wall_before = wall;
      wall = Run(pacer, 1.0, sim, wall, 1000, 0.005);
      double factor_after = (sim - sim_before) / (wall - wall_before);
      Check(factor_after < 1.03, "the simulation ran above its factor to catch up");
      Check(factor_after > 0.99, "the simulation did not return to its factor");
      RealtimePacer unlimited(1e9);  /* The old behaviour, for the record. */
      sim = 0.0;
      wall = Run(unlimited, 1.0, sim, 100.0, 1600, 0.0125);
      sim_before = sim; wall_before = wall;
      wall = Run(unlimited, 1.0, sim, wall, 400, 0.005);
      Check((sim - sim_before) / (wall - wall_before) > 1.9, "unlimited catch-up is the old 2x");
   }
   /* A factor of zero does not pace, and a clock reset starts again. */
   {
      RealtimePacer pacer;
      Check(pacer.Wait(5.0, 0.0, 100.0) == 0.0, "factor zero paced");
      pacer.Wait(5.0, 1.0, 100.0);
      Check(std::fabs(pacer.Wait(5.01, 1.0, 100.0) - 0.01) < 1e-9, "first step");
      Check(pacer.Wait(0.0, 1.0, 100.5) == 0.0, "reset");
      Check(std::fabs(pacer.Wait(0.01, 1.0, 100.5) - 0.01) < 1e-9, "step after reset");
   }
   std::cout << "realtime pacer ok" << std::endl;
   return 0;
}
