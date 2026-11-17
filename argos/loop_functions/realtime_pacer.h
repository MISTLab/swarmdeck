#pragma once

#include <algorithm>

namespace swarmdeck {

/* Holds a simulation to its real-time factor, and never above it.
 *
 * Each tick is due its simulated step, divided by the factor, after the tick
 * before it was due. A tick that comes late keeps at most `catch_up_s` of
 * its lateness to make up; the rest is lost for good.
 *
 * The pacing this replaces kept one schedule from the first tick, so a
 * simulation that had fallen behind ran unpaced until it had caught up:
 * fleet6-integ3-r1 (2026-11-17) ran at 0.73-0.98 of real time for twenty
 * minutes and then at 1.13-1.52 for the ten after, with every wall-clock
 * timer in the stack counting half as much simulated time again.
 *
 * Times are seconds on any steady clock. */
class RealtimePacer {

public:

   explicit RealtimePacer(double catch_up_s = 0.25) : m_fCatchUp(catch_up_s) {}

   void Reset() { m_bStarted = false; }

   /* Seconds to sleep at wall time `now_s` before the tick that brings the
    * simulation to `sim_s`. A factor of zero or less does not pace. */
   double Wait(double sim_s, double factor, double now_s) {
      if(factor <= 0.0) return 0.0;
      if(!m_bStarted || sim_s < m_fSim) {
         m_bStarted = true;
         m_fSim = sim_s;
         m_fDue = now_s;
         return 0.0;
      }
      m_fDue = std::max(m_fDue + (sim_s - m_fSim) / factor, now_s - m_fCatchUp);
      m_fSim = sim_s;
      return std::max(0.0, m_fDue - now_s);
   }

private:

   double m_fCatchUp;
   bool m_bStarted = false;
   double m_fSim = 0.0;
   double m_fDue = 0.0;
};

}
