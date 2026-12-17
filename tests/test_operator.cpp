// Confirmation of hardware mode, keys. Everything in-process: no program is started here, and
// hardware mode is never entered.
#include <sstream>

#include "check.hpp"
#include "config.hpp"
#include "operator_input.hpp"

using namespace g1;

int main() {
  const auto confirms = [](const std::string& typed, bool terminal) {
    std::istringstream input(typed);
    return operator_confirms_hardware(input, terminal);
  };
  CHECK(confirms("HARDWARE\n", true));
  CHECK(!confirms("HARDWARE\n", false));  // a script or pipe
  CHECK(!confirms("", true));             // end of input
  CHECK(!confirms("\n", true));
  CHECK(!confirms("hardware\n", true));
  CHECK(!confirms("HARDWARE \n", true));
  CHECK(!confirms("yes\n", true));

  const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");
  OperatorInput input(config);
  CHECK(input.velocity().vx == 0 && input.velocity().vy == 0 && input.velocity().wz == 0);
  CHECK(!input.handle_key('x') && input.take_message().empty());
  input.handle_key('w');
  input.handle_key('l');
  CHECK_NEAR(input.velocity().vx, 0.1, 1e-6);
  CHECK_NEAR(input.velocity().wz, -0.1, 1e-6);
  for (int i = 0; i < 20; ++i) input.handle_key('w');
  for (int i = 0; i < 20; ++i) input.handle_key('l');
  CHECK_NEAR(input.velocity().vx, 1.5, 1e-6);  // stays inside the training range
  CHECK_NEAR(input.velocity().wz, -1.0, 1e-6);
  CHECK(input.velocity().vy == 0);
  CHECK(input.take_message() == "command vx 1.50 wz -1.00" && input.take_message().empty());
  for (int i = 0; i < 20; ++i) input.handle_key('s');
  for (int i = 0; i < 30; ++i) input.handle_key('j');
  CHECK_NEAR(input.velocity().vx, 0, 1e-6);
  CHECK_NEAR(input.velocity().wz, 1.0, 1e-6);
  input.take_message();

  // every request is delivered once
  for (char key : {'a', 'f', 'r'}) input.handle_key(key);
  Requests requests = input.take_requests();
  CHECK(requests.arm && requests.fixstand && requests.rl && !requests.stop && !requests.exit);
  requests = input.take_requests();
  CHECK(!requests.arm && !requests.fixstand && !requests.rl);

  // the second read of a cycle leaves activations for the next cycle ...
  input.handle_key('r');
  requests = input.take_stop(false);
  CHECK(!requests.rl && !requests.stop);
  CHECK(input.take_requests().rl);
  // ... unless it finds a stop: then they are gone
  input.handle_key('r');
  input.handle_key(' ');
  requests = input.take_stop(false);
  CHECK(requests.stop && !requests.rl);
  requests = input.take_requests();
  CHECK(!requests.rl && !requests.stop);
  input.handle_key('f');
  input.take_stop(true);  // the stop of the remote has the same effect
  CHECK(!input.take_requests().fixstand);
  input.request_exit();
  CHECK(input.take_stop(false).exit && !input.take_requests().exit);
  return test_result("test_operator");
}
