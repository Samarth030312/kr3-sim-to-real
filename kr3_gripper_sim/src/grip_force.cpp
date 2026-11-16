// grip_force: grip-force sizing and KR3 payload budget for a friction grip (roadmap Ch. 10).
#include <iostream>
#include <string>

#include "kr3_gripper_sim/gripper_logic.hpp"

int main(int argc, char ** argv)
{
  std::string out;
  const int rc = kr3_gripper_sim::grip_force_main(argc, argv, out);
  (rc == 2 ? std::cerr : std::cout) << out;
  return rc;
}
