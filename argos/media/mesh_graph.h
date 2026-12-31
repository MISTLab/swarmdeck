/**
 * @file mesh_graph.h
 *
 * Connectivity of the simulated robot mesh (spec §9.1), with no ARGoS in it so
 * that it can be tested on its own. The nodes are the robots plus the base
 * station; two nodes are linked when they are at most `range_m` apart in 3-D.
 *
 *   link rate  = 300 - 298 * d / range_m   Mbps (300 close up, 2 at range_m)
 *   path rate  = minimum link rate on the path / hops
 *
 * Routing takes the fewest hops, then the greatest bottleneck link rate, then
 * the lexicographic order of node IDs. A node's route to itself has 0 hops at
 * 300 Mbps. With `unlimited`, every distinct pair is one hop at 300 Mbps.
 */

#ifndef SWARMDECK_MESH_GRAPH_H
#define SWARMDECK_MESH_GRAPH_H

#include <cstdint>
#include <string>
#include <vector>

struct MeshNode {
   std::string id;
   double x, y, z;
};

struct MeshRoute {
   std::string source, destination;
   bool reachable;
   /* 0 when unreachable, and for a node's route to itself. */
   uint32_t hops;
   /* 0 when unreachable. */
   double rate_mbps;

   bool operator==(const MeshRoute& other) const {
      return source == other.source && destination == other.destination &&
             reachable == other.reachable && hops == other.hops &&
             rate_mbps == other.rate_mbps;
   }
};

constexpr double kMeshMaxRateMbps = 300.0;
constexpr double kMeshEdgeRateMbps = 2.0;

/* Rate of one link of length `distance_m`; 0 beyond `range_m` (no link). */
double link_rate_mbps(double distance_m, double range_m);

/* Every ordered pair of nodes, self pairs included, sorted by source then
 * destination ID, so the result does not depend on the order of `nodes`.
 * Throws std::invalid_argument on duplicate IDs, non-finite coordinates, or a
 * non-finite or non-positive range when not `unlimited`. */
std::vector<MeshRoute> compute_mesh_routes(const std::vector<MeshNode>& nodes,
                                           double range_m, bool unlimited);

#endif
