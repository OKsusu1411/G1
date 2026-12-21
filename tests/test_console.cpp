// Confirmation of hardware mode, and the console for messages. Everything in-process: no program is started here, and
// hardware mode is never entered.
#include <fcntl.h>
#include <unistd.h>

#include <sstream>

#include "check.hpp"
#include "g1_23dof/controller.hpp"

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

  return test_result("test_console");
}
