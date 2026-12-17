// Every backticked command in README section "Daftar perintah" must be known to the CLI.
#include <fstream>
#include <sstream>
#include <string>
#include "check.h"
#include "core_helpers.h"
#include "fc_cli.h"

#ifndef README_PATH
#error "README_PATH must be defined by the Makefile"
#endif

namespace {
struct Cap : qn::TextSink {
  std::string s;
  void write(const char* t) override { s += t; }
};
}  // namespace

TEST(readme_commands_are_known) {
  std::ifstream f(README_PATH);
  CHECK(f.good());
  std::stringstream ss;
  ss << f.rdbuf();
  std::string txt = ss.str();
  size_t a = txt.find("## 5. Daftar perintah");
  size_t b = txt.find("\n## ", a + 1);
  CHECK(a != std::string::npos && b != std::string::npos);
  std::string sec = txt.substr(a, b - a);
  // Only table cells (lines starting with "| `"): the first backticked item is a command.
  int n = 0;
  std::istringstream ls(sec);
  for (std::string line; std::getline(ls, line);) {
    if (line.rfind("| `", 0) != 0) continue;
    size_t e = line.find('`', 3);
    CHECK(e != std::string::npos);
    std::string cmd = line.substr(3, e - 3);
    for (size_t i; (i = cmd.find('<')) != std::string::npos && cmd.find('>', i) != std::string::npos;)
      cmd.replace(i, cmd.find('>', i) - i + 1, "1");  // placeholder <n> -> sample value
    th::CoreRig r;
    qn::Cli cli;
    Cap c;
    cli.execute(cmd.c_str(), r.core, c);
    if (c.s.find("perintah tidak dikenal") != std::string::npos) std::fprintf(stderr, "unknown: %s\n", cmd.c_str());
    CHECK(c.s.find("perintah tidak dikenal") == std::string::npos);
    n++;
  }
  CHECK(n >= 30);
}
