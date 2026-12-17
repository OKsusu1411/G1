// Minimal test helper: a failed check is printed and counted; test_result() is the exit code.
#ifndef G1_CHECK_HPP
#define G1_CHECK_HPP

#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

inline int g_failures = 0;
inline int g_checks = 0;

inline void check(bool ok, const char* file, int line, const std::string& what) {
  ++g_checks;
  if (ok) return;
  ++g_failures;
  std::printf("FAIL %s:%d: %s\n", file, line, what.c_str());
}

#define CHECK(condition) check(static_cast<bool>(condition), __FILE__, __LINE__, #condition)
#define CHECK_NEAR(a, b, tolerance)                                                                   \
  check(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (tolerance), __FILE__, __LINE__, \
        std::string(#a " = ") + std::to_string(a) + ", expected " + std::to_string(b))
// `action` must throw an exception whose text contains `reason`.
#define CHECK_REFUSED(action, reason) check_refused([&] { (void)(action); }, reason, __FILE__, __LINE__)

template <class Action>
void check_refused(Action&& action, const std::string& reason, const char* file, int line) {
  try {
    action();
    check(false, file, line, "not refused: " + reason);
  } catch (const std::exception& error) {
    check(std::string(error.what()).find(reason) != std::string::npos, file, line,
          "wrong reason '" + std::string(error.what()) + "', expected '" + reason + "'");
  }
}

// For tests with changed copies of a file.
inline std::string read_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), {}};
}
inline std::string write_file(const std::string& name, const std::string& content) {  // returns the path
  const std::string path = (std::filesystem::temp_directory_path() / (std::to_string(getpid()) + "_" + name)).string();
  std::ofstream(path, std::ios::binary) << content;
  return path;
}
// Every occurrence of `from`; there must be one.
inline std::string replaced(std::string text, const std::string& from, const std::string& to) {
  CHECK(text.find(from) != std::string::npos);
  for (std::size_t at = 0; (at = text.find(from, at)) != std::string::npos; at += to.size()) text.replace(at, from.size(), to);
  return text;
}

// The policy and the recorded samples are not in the repository. Without them ctest reports "Skipped", never "Passed".
inline void need_file(const std::string& path) {
  if (std::filesystem::exists(path)) return;
  std::printf("NOT RUN: %s is missing\n", path.c_str());
  std::exit(g_failures > 0 ? 1 : 77);
}

inline int test_result(const char* name) {
  std::printf("%s: %d checks, %d failures\n", name, g_checks, g_failures);
  return g_failures == 0 && g_checks > 0 ? 0 : 1;
}

#endif  // G1_CHECK_HPP
