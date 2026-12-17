// Confirmation of hardware mode, console, keys. Everything in-process: no program is started here, and
// hardware mode is never entered.
#include <fcntl.h>
#include <unistd.h>

#include <chrono>
#include <sstream>
#include <thread>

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
  for (char key : {'x', 'j', 'l'}) input.handle_key(key);  // no meaning
  CHECK(input.take_message().empty());
  input.handle_key('w');
  input.handle_key('d');
  CHECK_NEAR(input.velocity().vx, 0.1, 1e-6);
  CHECK_NEAR(input.velocity().wz, -0.1, 1e-6);
  for (int i = 0; i < 20; ++i) input.handle_key('w');
  for (int i = 0; i < 20; ++i) input.handle_key('d');
  CHECK_NEAR(input.velocity().vx, 1.5, 1e-6);  // stays inside the training range
  CHECK_NEAR(input.velocity().wz, -1.0, 1e-6);
  CHECK(input.velocity().vy == 0);
  CHECK(input.take_message() == "command vx 1.50 wz -1.00" && input.take_message().empty());
  for (int i = 0; i < 20; ++i) input.handle_key('s');
  for (int i = 0; i < 30; ++i) input.handle_key('a');
  CHECK_NEAR(input.velocity().vx, 0, 1e-6);
  CHECK_NEAR(input.velocity().wz, 1.0, 1e-6);
  input.take_message();
  Requests requests = input.take_requests();
  CHECK(!requests.fixstand && !requests.rl && !requests.stop && !requests.exit);  // w, a, s, d only change the velocity

  // every request is delivered once
  for (char key : {'f', 'r'}) input.handle_key(key);
  requests = input.take_requests();
  CHECK(requests.fixstand && requests.rl && !requests.stop && !requests.exit);
  requests = input.take_requests();
  CHECK(!requests.fixstand && !requests.rl);

  // a look before sending shows everything and takes nothing
  input.handle_key('f');
  input.handle_key(' ');
  input.request_exit();
  for (int i = 0; i < 2; ++i) {
    requests = input.peek_requests();
    CHECK(requests.fixstand && requests.stop && requests.exit);
  }
  requests = input.take_requests();
  CHECK(requests.fixstand && requests.stop && requests.exit);
  requests = input.peek_requests();
  CHECK(!requests.fixstand && !requests.stop && !requests.exit);

  // ---- The keyboard thread, on a terminal that somebody has made non-blocking
  auto& keyboard = *new OperatorInput(config);  // never destroyed, its thread uses it
  const int typing = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(typing);
  unlockpt(typing);
  dup2(open(ptsname(typing), O_RDWR | O_NOCTTY | O_NONBLOCK), STDIN_FILENO);
  keyboard.start_keyboard();
  for (const char* key : {" ", "q"}) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // nothing to read meanwhile
    CHECK(write(typing, key, 1) == 1);
  }
  for (int i = 0; i < 100 && !keyboard.peek_requests().exit; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  CHECK(keyboard.peek_requests().stop && keyboard.peek_requests().exit);
  keyboard.restore_terminal();
  return test_result("test_operator");
}
