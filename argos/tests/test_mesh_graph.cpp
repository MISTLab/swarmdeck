#include "media/mesh_graph.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void Expect(bool condition, const std::string& what) {
   if(!condition) {
      ++g_failures;
      std::cerr << "FAILED: " << what << "\n";
   }
}

void ExpectNear(double actual, double expected, double tolerance, const std::string& what) {
   std::ostringstream message;
   message << what << ": " << actual << " is not within " << tolerance << " of " << expected;
   Expect(std::isfinite(actual) && std::fabs(actual - expected) < tolerance, message.str());
}

/* By value: callers pass the temporary that compute_mesh_routes returns. */
MeshRoute Route(const std::vector<MeshRoute>& routes,
                const std::string& source, const std::string& destination) {
   for(const MeshRoute& route : routes) {
      if(route.source == source && route.destination == destination) return route;
   }
   throw std::runtime_error("no route " + source + "->" + destination);
}

void LinkRate() {
   Expect(link_rate_mbps(0, 50) == 300, "link_rate(0,50) == 300");
   Expect(link_rate_mbps(25, 50) == 151, "link_rate(25,50) == 151");
   Expect(link_rate_mbps(50, 50) == 2, "link_rate(50,50) == 2");
   std::vector<MeshNode> nodes = {{"a", 0, 0, 0}, {"b", 50.001, 0, 0}};
   Expect(!Route(compute_mesh_routes(nodes, 50, false), "a", "b").reachable,
          "link_rate: 50.001 m apart is unreachable at range 50");
   nodes[1].x = 50.0;
   Expect(Route(compute_mesh_routes(nodes, 50, false), "a", "b").reachable,
          "link_rate: exactly 50 m apart is reachable at range 50");
}

void MultiHop() {
   std::vector<MeshNode> nodes = {
      {"base_station", 0, 0, 0}, {"A", 40, 0, 0}, {"B", 80, 0, 0}};
   std::vector<MeshRoute> routes = compute_mesh_routes(nodes, 50, false);
   Expect(routes.size() == 9, "multi_hop: all ordered pairs, self included");
   const MeshRoute route = Route(routes, "base_station", "B");
   Expect(route.reachable, "multi_hop: base->B reachable");
   Expect(route.hops == 2, "multi_hop: base->B hops == 2");
   ExpectNear(route.rate_mbps, 30.8, 1e-9, "multi_hop: base->B rate");
   const MeshRoute self = Route(routes, "A", "A");
   Expect(self.reachable && self.hops == 0 && self.rate_mbps == 300,
          "multi_hop: self route is 0 hops at 300");
   const MeshRoute direct = Route(routes, "B", "A");
   Expect(direct.hops == 1, "multi_hop: B->A is one hop");
   ExpectNear(direct.rate_mbps, 61.6, 1e-9, "multi_hop: B->A rate");
}

void VerticalRange() {
   std::vector<MeshNode> nodes = {{"low", 0, 0, 0}, {"high", 0, 0, 51}};
   const MeshRoute route = Route(compute_mesh_routes(nodes, 50, false), "low", "high");
   Expect(!route.reachable, "vertical_range: 51 m of z is unreachable");
   Expect(route.hops == 0 && route.rate_mbps == 0,
          "vertical_range: unreachable route has no hops and no rate");
}

void Unlimited() {
   std::vector<MeshNode> nodes = {
      {"base_station", 0, 0, 0}, {"A", 400, 0, 0}, {"B", 0, 900, -50}};
   for(const MeshRoute& route : compute_mesh_routes(nodes, 50, true)) {
      if(route.source == route.destination) {
         Expect(route.reachable && route.hops == 0 && route.rate_mbps == 300,
                "unlimited: self route");
      }
      else {
         Expect(route.reachable && route.hops == 1 && route.rate_mbps == 300,
                "unlimited: " + route.source + "->" + route.destination +
                   " is one hop at 300");
      }
   }
}

void RouteTie() {
   /* Two-hop candidates through "a_far" (off-axis, longer links) and
    * "b_near" (on-axis). "a_far" comes first lexicographically; the greater
    * bottleneck through "b_near" must still win. */
   std::vector<MeshNode> nodes = {
      {"base_station", 0, 0, 0}, {"a_far", 40, 10, 0}, {"b_near", 40, 0, 0}, {"dst", 80, 0, 0}};
   const MeshRoute route = Route(compute_mesh_routes(nodes, 50, false), "base_station", "dst");
   Expect(route.hops == 2, "route_tie: two hops");
   ExpectNear(route.rate_mbps, 30.8, 1e-9, "route_tie: greater bottleneck wins");

   /* Equal bottlenecks, mirrored relays: the same route from either order. */
   std::vector<MeshNode> mirrored = {
      {"base_station", 0, 0, 0}, {"m", 40, 10, 0}, {"n", 40, -10, 0}, {"dst", 80, 0, 0}};
   std::vector<MeshNode> swapped = {
      {"base_station", 0, 0, 0}, {"n", 40, 10, 0}, {"m", 40, -10, 0}, {"dst", 80, 0, 0}};
   const MeshRoute first = Route(compute_mesh_routes(mirrored, 50, false), "base_station", "dst");
   const MeshRoute second = Route(compute_mesh_routes(swapped, 50, false), "base_station", "dst");
   Expect(first == second, "route_tie: equal bottlenecks resolve the same either way");
   ExpectNear(first.rate_mbps, link_rate_mbps(std::sqrt(1700.0), 50) / 2, 1e-9,
              "route_tie: equal bottleneck rate");
}

void PermutationInvariance() {
   std::vector<MeshNode> original = {
      {"base_station", -18, 0, 0.15}, {"robot_0", 10, 0, 0}, {"robot_1", 45, 20, 3},
      {"robot_2", 70, 5, 0}, {"robot_3", 300, 0, 0}, {"robot_4", 30, -30, 8}};
   std::vector<MeshNode> permuted = {original[4], original[2], original[5],
                                     original[0], original[3], original[1]};
   std::vector<MeshRoute> routes = compute_mesh_routes(original, 50, false);
   Expect(compute_mesh_routes(permuted, 50, false) == routes,
          "permutation_invariance: routes(permuted) == routes(original)");
   Expect(routes.size() == 36, "permutation_invariance: 6x6 ordered pairs");
   Expect(std::is_sorted(routes.begin(), routes.end(),
                         [](const MeshRoute& a, const MeshRoute& b) {
                            return a.source != b.source ? a.source < b.source
                                                        : a.destination < b.destination;
                         }),
          "permutation_invariance: sorted by source then destination");
}

void InvalidInput() {
   auto throws = [](const std::vector<MeshNode>& nodes, double range, bool unlimited) {
      try {
         compute_mesh_routes(nodes, range, unlimited);
      }
      catch(const std::invalid_argument&) {
         return true;
      }
      return false;
   };
   std::vector<MeshNode> nodes = {{"a", 0, 0, 0}, {"b", 1, 0, 0}};
   Expect(throws(nodes, 0, false), "invalid: zero range");
   Expect(throws(nodes, -1, false), "invalid: negative range");
   Expect(throws(nodes, std::nan(""), false), "invalid: nan range");
   Expect(throws({{"a", 0, 0, 0}, {"a", 1, 0, 0}}, 50, false), "invalid: duplicate id");
   Expect(throws({{"a", 0, 0, 0}, {"b", std::nan(""), 0, 0}}, 50, false),
          "invalid: non-finite coordinate");
}

}

int main() {
   LinkRate();
   MultiHop();
   VerticalRange();
   Unlimited();
   RouteTie();
   PermutationInvariance();
   InvalidInput();
   if(g_failures > 0) {
      std::cerr << g_failures << " mesh_graph check(s) failed\n";
      return 1;
   }
   std::cout << "mesh routes follow geometry, hops and bottlenecks\n";
   return 0;
}
