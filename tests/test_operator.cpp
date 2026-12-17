// Confirmation of hardware mode, console, keys. Everything in-process: no program is started here, and
// hardware mode is never entered.
#include <fcntl.h>
#include <unistd.h>

#include <sstream>

#include "check.hpp"
#include "config.hpp"
#include "controller.hpp"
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

  // ---- Output of the control loop: in hardware mode only where a write cannot wait
  const auto console_for = [](const char* output, bool hardware) {
    const int original = dup(STDOUT_FILENO);
    const int file = open(output, O_WRONLY | O_NOCTTY);
    dup2(file, STDOUT_FILENO);
    close(file);
    std::string result;
    try {
      const int console = open_console(hardware);
      result = (fcntl(console, F_GETFL) & O_NONBLOCK) != 0 ? "non-blocking" : "blocking";
      if (console != STDOUT_FILENO) close(console);
    } catch (const std::runtime_error&) {
      result = "refused";
    }
    dup2(original, STDOUT_FILENO);
    close(original);
    return result;
  };
  const std::string file = write_file("g1_test_output", "");
  const int terminal = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(terminal);
  unlockpt(terminal);
  CHECK(console_for(ptsname(terminal), true) == "non-blocking");
  for (const char* other : {file.c_str(), "/dev/null"}) {
    CHECK(console_for(other, true) == "refused");
    CHECK(console_for(other, false) == "blocking");
  }
  std::filesystem::remove(file);

  // ---- Keys
  const Config config = load_config(SOURCE_DIR "/config/g1_23dof.yaml");
  OperatorInput input(config);
  CHECK(input.velocity().vx == 0 && input.velocity().vy == 0 && input.velocity().wz == 0);
  input.handle_key('x');  // no meaning
  CHECK(input.take_message().empty());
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
