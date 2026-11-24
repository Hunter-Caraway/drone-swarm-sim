// C++ compile test (AC2): generated headers must compile and be usable.
#include <cstdlib>
#include <iostream>

#include "swarm_interfaces/action/navigate_to.hpp"
#include "swarm_interfaces/msg/drone_status.hpp"
#include "swarm_interfaces/msg/swarm_state.hpp"
#include "swarm_interfaces/msg/lease_renew.hpp"
#include "swarm_interfaces/msg/leader_admissible_space.hpp"
#include "swarm_interfaces/msg/operator_request.hpp"
#include "swarm_interfaces/srv/observation_action.hpp"

int main()
{
  using namespace swarm_interfaces;
  msg::SwarmState s;
  s.drones.resize(12);  // dynamically sized (REQ-S-2)
  s.membership.push_back("uav_1");
  s.meta.provenance.push_back("uav_1");
  msg::DroneStatus d;
  d.control_mode = msg::DroneStatus::CONTROL_MANUAL_LEADER;
  d.link_loss_state = msg::DroneStatus::LL_L3_RETURN_TO_VERIFIED_SAFE_AREA;
  msg::OperatorRequest r;
  r.type = msg::OperatorRequest::TYPE_APPOINT_LEADER;
  srv::ObservationAction::Request req;
  req.action = srv::ObservationAction::Request::ACTION_REQUEST_REOBSERVE;
  action::NavigateTo::Result res;
  res.result = action::NavigateTo::Result::RESULT_INFEASIBLE;
  msg::LeaseRenew l;
  msg::LeaderAdmissibleSpace sp;
  (void)l; (void)sp;
  if (s.drones.size() != 12 || res.result != 1 || r.type != 5) {
    std::cerr << "unexpected constants\n";
    return EXIT_FAILURE;
  }
  std::cout << "cpp ok\n";
  return EXIT_SUCCESS;
}
