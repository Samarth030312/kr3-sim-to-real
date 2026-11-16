// Small process helpers shared by the kr3_tools executables.
#pragma once

#include <cstdio>
#include <memory>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace kr3_tools
{

/// Runs a shell command, returns stdout; *rc gets the exit status (or -1).
inline std::string capture(const std::string & cmd, int * rc = nullptr)
{
  std::string out;
  FILE * p = popen(cmd.c_str(), "r");
  if (!p) {
    if (rc) { *rc = -1; }
    return out;
  }
  char buf[4096];
  while (std::fgets(buf, sizeof(buf), p)) {
    out += buf;
  }
  const int st = pclose(p);
  if (rc) { *rc = (st != -1 && WIFEXITED(st)) ? WEXITSTATUS(st) : -1; }
  return out;
}

/// fork/execvp argv (no shell), echo it like `+ cmd`, wait, return the exit code.
inline int run(const std::vector<std::string> & argv)
{
  std::string line = "+";
  for (const auto & a : argv) { line += " " + a; }
  std::printf("%s\n", line.c_str());
  std::fflush(stdout);
  if (argv.empty()) { return 127; }
  // argument vector built before fork: the child of a multithreaded process may only call
  // async-signal-safe functions until exec (no allocation, no stdio)
  std::vector<char *> args;
  args.reserve(argv.size() + 1);
  for (const auto & a : argv) { args.push_back(const_cast<char *>(a.c_str())); }
  args.push_back(nullptr);
  const pid_t pid = fork();
  if (pid < 0) { return 127; }
  if (pid == 0) {
    execvp(args[0], args.data());
    static const char msg[] = "exec failed\n";
    (void)!write(STDERR_FILENO, msg, sizeof(msg) - 1);
    _exit(127);
  }
  int st = 0;
  waitpid(pid, &st, 0);
  return WIFEXITED(st) ? WEXITSTATUS(st) : 128 + (WIFSIGNALED(st) ? WTERMSIG(st) : 0);
}

}  // namespace kr3_tools
