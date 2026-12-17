// Command line, confirmation of hardware mode, keys. Everything in-process: no program is started here, and
// hardware mode is never entered.
#include <sstream>

#include "check.hpp"
#include "config.hpp"
#include "operator_input.hpp"
#include "options.hpp"

using namespace g1;

int main() {
  const auto parse = [](const std::vector<std::string>& arguments) { return parse_options(arguments, "default.yaml"); };
  const Options sim = parse({"--mode", "sim", "--entry", "rl", "--command", "1,0,0", "--log", "x.csv"});
  CHECK(!sim.hardware && sim.arm_into_rl && sim.velocity == "1,0,0" && sim.log_file == "x.csv" && sim.config == "default.yaml");
  CHECK_REFUSED(parse({}), "--mode sim or --mode hw is required");
  CHECK_REFUSED(parse({"--mode", "real"}), "--mode sim or --mode hw is required");
  CHECK_REFUSED(parse({"--mode"}), "missing value for --mode");
  CHECK_REFUSED(parse({"--mode", "sim", "--log", ""}), "missing value for --log");
  CHECK_REFUSED(parse({"--mode", "sim", "--entry", "walk"}), "--entry must be");
  CHECK_REFUSED(parse({"--mode", "sim", "--force", "1"}), "unknown option --force");
  CHECK_REFUSED(parse({"--mode", "sim", "--network", "eth0"}), "--network is not accepted");
  CHECK_REFUSED(parse({"--mode", "hw"}), "requires --network");
  CHECK_REFUSED(parse({"--mode", "hw", "--network", "eth0", "--entry", "rl"}), "simulation only");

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

  const Config config = Config::load(SOURCE_DIR "/config/g1_23dof.yaml");
  for (const char* wrong : {"", "1", "1,0", "1,0,0,0", "a,0,0", "1x,0,0", "nan,0,0", "1,,0"}) {
    CHECK_REFUSED(OperatorInput(config.policy, wrong), "three numbers");
  }
  for (const char* outside : {"1.6,0,0", "-0.1,0,0", "0,0.1,0", "0,0,1.1"}) {
    CHECK_REFUSED(OperatorInput(config.policy, outside), "outside the training range");
  }

  OperatorInput input(config.policy, "1.45,0,-0.95");
  CHECK(!input.handle_key('x') && input.take_message().empty());
  input.handle_key('w');
  input.handle_key('l');
  CHECK_NEAR(input.velocity().vx, 1.5, 1e-6);  // stays inside the training range
  CHECK_NEAR(input.velocity().wz, -1.0, 1e-6);
  CHECK(input.take_message() == "command vx 1.50 vy 0.00 wz -1.00" && input.take_message().empty());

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
