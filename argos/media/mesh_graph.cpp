#include "media/mesh_graph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

double link_rate_mbps(double distance_m, double range_m) {
   if(!(distance_m >= 0.0 && distance_m <= range_m)) return 0.0;
   return kMeshMaxRateMbps - (kMeshMaxRateMbps - kMeshEdgeRateMbps) * distance_m / range_m;
}

std::vector<MeshRoute> compute_mesh_routes(const std::vector<MeshNode>& nodes,
                                           double range_m, bool unlimited) {
   if(!unlimited && !(std::isfinite(range_m) && range_m > 0.0)) {
      throw std::invalid_argument("mesh range_m must be finite and positive");
   }
   std::set<std::string> ids;
   for(const MeshNode& node : nodes) {
      if(!ids.insert(node.id).second) {
         throw std::invalid_argument("duplicate mesh node id \"" + node.id + "\"");
      }
      if(!std::isfinite(node.x) || !std::isfinite(node.y) || !std::isfinite(node.z)) {
         throw std::invalid_argument("mesh node \"" + node.id + "\" has a non-finite position");
      }
   }
   /* Index order is ID order: the output and every tie-break follow it. */
   std::vector<MeshNode> sorted(nodes);
   std::sort(sorted.begin(), sorted.end(),
             [](const MeshNode& a, const MeshNode& b) { return a.id < b.id; });
   const size_t n = sorted.size();

   /* Symmetric link rates; 0 means no link. */
   std::vector<std::vector<double>> link(n, std::vector<double>(n, 0.0));
   for(size_t i = 0; i < n; ++i) {
      for(size_t j = i + 1; j < n; ++j) {
         double rate = unlimited
            ? kMeshMaxRateMbps
            : link_rate_mbps(std::hypot(sorted[i].x - sorted[j].x,
                                        sorted[i].y - sorted[j].y,
                                        sorted[i].z - sorted[j].z),
                             range_m);
         link[i][j] = link[j][i] = rate;
      }
   }

   constexpr uint32_t kUnreached = std::numeric_limits<uint32_t>::max();
   std::vector<MeshRoute> routes;
   routes.reserve(n * n);
   std::vector<uint32_t> hops(n);
   std::vector<double> bottleneck(n);
   for(size_t source = 0; source < n; ++source) {
      /* Breadth-first hop layers; within a layer each node keeps the greatest
       * bottleneck over its predecessors in the previous layer. A strict `>`
       * keeps the first, lexicographically smallest, predecessor on a tie. */
      std::fill(hops.begin(), hops.end(), kUnreached);
      std::fill(bottleneck.begin(), bottleneck.end(), 0.0);
      hops[source] = 0;
      bottleneck[source] = std::numeric_limits<double>::infinity();
      std::vector<size_t> frontier = {source};
      for(uint32_t layer = 1; !frontier.empty(); ++layer) {
         std::vector<size_t> next;
         for(size_t node = 0; node < n; ++node) {
            if(hops[node] != kUnreached) continue;
            for(size_t previous : frontier) {
               if(link[previous][node] <= 0.0) continue;
               double candidate = std::min(bottleneck[previous], link[previous][node]);
               if(hops[node] == kUnreached || candidate > bottleneck[node]) {
                  hops[node] = layer;
                  bottleneck[node] = candidate;
               }
            }
            if(hops[node] == layer) next.push_back(node);
         }
         frontier.swap(next);
      }
      for(size_t destination = 0; destination < n; ++destination) {
         MeshRoute route{sorted[source].id, sorted[destination].id, false, 0, 0.0};
         if(destination == source) {
            route.reachable = true;
            route.rate_mbps = kMeshMaxRateMbps;
         }
         else if(hops[destination] != kUnreached) {
            route.reachable = true;
            route.hops = hops[destination];
            route.rate_mbps = bottleneck[destination] / hops[destination];
         }
         routes.push_back(route);
      }
   }
   return routes;
}
