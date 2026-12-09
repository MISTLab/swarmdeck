#pragma once

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

/* Opt-in, same-host monotonic timestamps; no command protocol changes. */
inline bool FlightTraceEnabled() {
   static const bool bEnabled = [] {
      const char* p = std::getenv("SWARMDECK_FLIGHT_TRACE");
      return p && std::string(p) == "1";
   }();
   return bEnabled;
}

inline void FlightTrace(const char* stage, const std::string& robot,
                        unsigned tick, double x) {
   if(!FlightTraceEnabled()) return;
   auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
   std::cerr << "FLIGHT_TRACE " << stage << ' ' << robot << ' ' << ns
             << ' ' << tick << ' ' << std::setprecision(17) << x << '\n';
}
