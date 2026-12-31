/*
 * The registered mesh medium, inside a real ARGoS experiment.
 *
 *   test_mesh_medium <libswarmdeck_argos.so> <mesh_medium_test.argos>
 *
 * The experiment loads libswarmdeck_argos only through its
 * <loop_functions library=...>, so loading at all proves the medium
 * registers that way. This executable does not link the module: it reaches
 * the medium through the CMedium the simulator holds and reads it with the
 * header's inline accessors.
 */

#include "media/mesh_medium.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/utility/plugins/dynamic_loading.h>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <typeinfo>

using namespace argos;

namespace {

int g_failures = 0;

void Expect(bool condition, const std::string& what) {
   if(!condition) {
      ++g_failures;
      std::cerr << "FAILED: " << what << "\n";
   }
}

/* By value: Routes() is replaced on every medium update. */
MeshRoute Route(const CSwarmdeckMeshMedium& medium,
                const std::string& source, const std::string& destination) {
   for(const MeshRoute& route : medium.Routes()) {
      if(route.source == source && route.destination == destination) return route;
   }
   throw std::runtime_error("no route " + source + "->" + destination);
}

std::string Replace(std::string text, const std::string& from, const std::string& to) {
   for(size_t at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) {
      text.replace(at, from.size(), to);
   }
   return text;
}

/* The bridge loop function connects in Init; a listening socket is enough,
 * and exchange_period keeps it from sending during the test. */
int Listen(const std::string& path) {
   int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
   struct sockaddr_un address;
   std::memset(&address, 0, sizeof(address));
   address.sun_family = AF_UNIX;
   std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1);
   if(fd < 0 || ::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
      ::listen(fd, 1) != 0) {
      throw std::runtime_error("cannot listen on " + path + ": " + std::strerror(errno));
   }
   return fd;
}

}

int main(int argc, char** argv) {
   if(argc != 3) {
      std::cerr << "usage: test_mesh_medium <libswarmdeck_argos.so> <mesh_medium_test.argos>\n";
      return 2;
   }
   char directoryTemplate[] = "/tmp/swarmdeck-mesh-XXXXXX";
   const char* directory = ::mkdtemp(directoryTemplate);
   if(directory == nullptr) {
      std::cerr << "mkdtemp failed\n";
      return 2;
   }
   const std::string socketPath = std::string(directory) + "/bridge.sock";
   const std::string experimentPath = std::string(directory) + "/mesh_medium.argos";
   std::ifstream input(argv[2]);
   std::stringstream source;
   source << input.rdbuf();
   std::ofstream(experimentPath)
      << Replace(Replace(source.str(), "@LIBRARY@", argv[1]), "@SOCKET@", socketPath);
   int listener = Listen(socketPath);

   CSimulator& simulator = CSimulator::GetInstance();
   try {
      CDynamicLoading::LoadAllLibraries();
      simulator.SetExperimentFileName(experimentPath);
      simulator.LoadExperiment(true);

      CMedium& base = simulator.GetMedium<CMedium>("mesh");
      /* No typeinfo from the module is linked here; compare by name. */
      Expect(std::string(typeid(base).name()) == "20CSwarmdeckMeshMedium",
             std::string("<mesh_medium> creates CSwarmdeckMeshMedium, not ") +
                typeid(base).name());
      if(g_failures > 0) throw std::runtime_error("wrong medium type");
      const auto& medium = static_cast<const CSwarmdeckMeshMedium&>(base);

      Expect(medium.Tick() == 0, "Tick() is 0 after load");
      Expect(medium.Routes().size() == 9, "three nodes give nine ordered pairs");
      Expect(Route(medium, "robot_0", "robot_1").reachable, "40 m apart: reachable");
      const MeshRoute viaRelay = Route(medium, "base_station", "robot_1");
      Expect(viaRelay.reachable && viaRelay.hops == 2,
             "base -> robot_1 relays through robot_0");
      Expect(std::fabs(viaRelay.rate_mbps - 30.8) < 0.5, "base -> robot_1 rate is about 30.8");

      simulator.UpdateSpace();
      Expect(medium.Tick() == 1, "Tick() follows the simulation clock");
      Expect(Route(medium, "robot_0", "robot_1").reachable, "still 40 m apart after a tick");

      auto& robot = dynamic_cast<CComposableEntity&>(simulator.GetSpace().GetEntity("robot_1"));
      auto& body = robot.GetComponent<CEmbodiedEntity>("body");
      Expect(body.MoveTo(CVector3(60, 0, 0), body.GetOriginAnchor().Orientation, false, true),
             "robot_1 moves to 60 m");
      Expect(Route(medium, "robot_0", "robot_1").reachable,
             "Routes() keep the sampled tick until the medium updates");

      simulator.UpdateSpace();
      Expect(medium.Tick() == 2, "Tick() advances with the move");
      Expect(!Route(medium, "robot_0", "robot_1").reachable,
             "60 m apart: unreachable on the next tick");
      Expect(!Route(medium, "base_station", "robot_1").reachable,
             "base -> robot_1 lost its relay");

      simulator.Reset();
      Expect(medium.Tick() == 0, "Reset() sets Tick() to 0");
      Expect(Route(medium, "robot_0", "robot_1").reachable,
             "Reset() recomputes routes from the reset positions");

      simulator.Destroy();
   }
   catch(CARGoSException& ex) {
      std::cerr << "ARGoS error: " << ex.what() << "\n";
      ++g_failures;
   }
   catch(std::exception& ex) {
      std::cerr << "error: " << ex.what() << "\n";
      ++g_failures;
   }
   ::close(listener);
   ::unlink(socketPath.c_str());
   ::unlink(experimentPath.c_str());
   ::rmdir(directory);
   if(g_failures > 0) {
      std::cerr << g_failures << " mesh_medium check(s) failed\n";
      return 1;
   }
   std::cout << "mesh medium registers through the module and follows the robots\n";
   return 0;
}
