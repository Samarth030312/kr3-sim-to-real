// kr3_lab - lab-notebook tool for the experiment DBs (principle P6: an unlogged experiment didn't happen).
//
//   kr3_lab runs   <db> [since ISO]                     list runs (tab separated)
//   kr3_lab flag   <db> <run_id> valid|invalid <reason>  mark a run (invalid = setup failure, excluded)
//   kr3_lab report <out.md> <title> <db>...              Markdown report of the valid runs
//   kr3_lab export <out.csv> <db>...                     metrics CSV of the valid runs
//   kr3_lab stats  <out.md> <title> <group-regex> <metric-regex> <db>...
//                  mean / std / min / max per group of repeated runs (campaigns with repeats)
//
// Exit 0 on success, 1 on usage errors, 2 on DB errors.
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "kr3_metrics/experiment_db.hpp"

namespace
{
int usage()
{
  std::fprintf(stderr,
               "usage:\n  kr3_lab runs <db> [since]\n  kr3_lab flag <db> <run_id> valid|invalid <reason>\n"
               "  kr3_lab report <out.md> <title> <db>...\n  kr3_lab export <out.csv> <db>...\n"
               "  kr3_lab stats <out.md> <title> <group-regex> <metric-regex> <db>...\n");
  return 1;
}

bool write_file(const std::string & path, const std::string & text)
{
  std::ofstream f(path);
  f << text;
  return static_cast<bool>(f);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) return usage();
  const std::string cmd = argv[1];
  try {
    if (cmd == "runs") {
      kr3_metrics::ExperimentDB db(argv[2]);
      for (const auto & r : db.all_runs(argc > 3 ? argv[3] : "")) {
        std::printf("%s\t%s\t%s\t%s\t%s\t%s\t%s\n", r.run_id.c_str(), r.experiment_id.c_str(), r.start.c_str(),
                    r.hw_mode.c_str(), r.git_sha.c_str(), r.flag.empty() ? "-" : r.flag.c_str(),
                    r.flag_reason.c_str());
      }
      return 0;
    }
    if (cmd == "flag") {
      if (argc < 6) return usage();
      const std::string flag = argv[4];
      if (flag != "valid" && flag != "invalid") return usage();
      std::string reason;
      for (int i = 5; i < argc; ++i) reason += (i > 5 ? " " : "") + std::string(argv[i]);
      kr3_metrics::ExperimentDB db(argv[2]);
      db.flag_run(argv[3], flag, reason);
      return 0;
    }
    if (cmd == "stats") {
      if (argc < 7) return usage();
      std::vector<std::string> dbs(argv + 6, argv + argc);
      if (!write_file(argv[2], kr3_metrics::render_stats(dbs, argv[3], argv[4], argv[5]))) {
        std::fprintf(stderr, "cannot write %s\n", argv[2]);
        return 2;
      }
      return 0;
    }
    if (cmd == "report" || cmd == "export") {
      const int first_db = cmd == "report" ? 4 : 3;
      if (argc <= first_db) return usage();
      std::vector<std::string> dbs(argv + first_db, argv + argc);
      const std::string text = cmd == "report" ? kr3_metrics::render_report(dbs, argv[3])
                                               : kr3_metrics::export_csv(dbs);
      if (!write_file(argv[2], text)) {
        std::fprintf(stderr, "cannot write %s\n", argv[2]);
        return 2;
      }
      return 0;
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "kr3_lab: %s\n", e.what());
    return 2;
  }
  return usage();
}
