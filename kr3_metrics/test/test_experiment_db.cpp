#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

#include <unistd.h>

#include "kr3_metrics/experiment_db.hpp"

namespace fs = std::filesystem;
using namespace kr3_metrics;

namespace
{
// Every write is a SQLite transaction with fsync. On the cell PC's 5400 rpm disk that made this
// suite take 32-38 s (0.04 s of CPU) and time out under load with sanitizers, so the databases
// live in RAM (/dev/shm) when it exists; TEST_TMPDIR still wins. Durability is not under test.
fs::path temp_base()
{
  const char * env = std::getenv("TEST_TMPDIR");
  if (env != nullptr && *env != '\0') return env;
  std::error_code ec;
  if (fs::is_directory("/dev/shm", ec)) return fs::path("/dev/shm") / ("kr3_test_" + std::to_string(::getpid()));
  return ::testing::TempDir();
}

// Removes this process's /dev/shm directory when the test binary exits (RAM is not a scratch disk).
struct ShmCleanup
{
  ~ShmCleanup()
  {
    std::error_code ec;
    fs::remove_all(fs::path("/dev/shm") / ("kr3_test_" + std::to_string(::getpid())), ec);
  }
} const shm_cleanup;

fs::path fresh_dir(const std::string & name)
{
  const fs::path p = temp_base() / name;
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}
}  // namespace

TEST(ExperimentDb, FullRunLifecycle)
{
  const fs::path dir = fresh_dir("kr3_db_full");
  ExperimentDB db((dir / "exp.db").string());
  db.add_experiment("E001", "corrected L1 sim tracks the real arm within 0.2 deg RMS", "L3");
  db.add_experiment("E001", "duplicate add is a no-op", "L3");
  const fs::path cfg = dir / "ros2_controllers.yaml";
  std::ofstream(cfg) << "update_rate: 250\n";
  RunOptions opt;
  opt.hw_mode = "real";
  opt.urdf_xml = "<robot/>";
  opt.operator_name = "sam";
  opt.controllers_yaml = cfg.string();
  const std::string run = db.start_run("E001", "shadow", 10.0, opt);
  const fs::path bag = dir / "bag";
  fs::create_directories(bag);
  std::ofstream(bag / "x.mcap") << std::string(1000, '0');
  db.add_bag(run, bag.string());
  db.add_metrics(run, {{"tracking_rmse_a1", 0.12}, {"jitter_p99", 0.4}}, {{"jitter_p99", "ms"}});
  EXPECT_NEAR(db.metrics(run).at("tracking_rmse_a1"), 0.12, 1e-12);
  ASSERT_EQ(db.runs("E001").size(), 1u);
  EXPECT_EQ(std::get<0>(db.runs("E001")[0]), run);
  const auto h = db.query_text("SELECT controllers_yaml_hash FROM config_snapshot WHERE run_id=?", run);
  ASSERT_TRUE(h.has_value());
  EXPECT_EQ(h->size(), 64u);
  const auto size = db.query_text("SELECT size_mb FROM bag_file WHERE run_id=?", run);
  ASSERT_TRUE(size.has_value());
  EXPECT_NEAR(std::stod(*size), 0.001, 1e-9);
}

TEST(ExperimentDb, Constraints)
{
  const fs::path dir = fresh_dir("kr3_db_constraints");
  ExperimentDB db((dir / "exp.db").string());
  EXPECT_THROW(db.add_experiment("E2", "bad level", "L9"), DbError);
  EXPECT_THROW(db.start_run("missing-experiment", "sim", 10.0), DbError);
  db.add_experiment("E3", "ok", "L0");
  EXPECT_THROW(db.start_run("E3", "teleport", 10.0), DbError);
}

TEST(ExperimentDb, GitShaFromEnvironmentWins)
{
  setenv("KR3_GIT_SHA", "0123456789abcdef0123456789abcdef01234567-dirty", 1);
  EXPECT_EQ(git_sha("/nonexistent/repo"), "0123456789abcdef0123456789abcdef01234567-dirty");
  const fs::path dir = fresh_dir("kr3_db_gitsha");
  ExperimentDB db((dir / "exp.db").string());
  db.add_experiment("E4", "sha is stored", "L0");
  const std::string run = db.start_run("E4", "sim", 10.0);
  EXPECT_EQ(db.query_text("SELECT git_sha FROM run WHERE run_id=?", run),
            "0123456789abcdef0123456789abcdef01234567-dirty");
  unsetenv("KR3_GIT_SHA");
  EXPECT_FALSE(git_sha("/nonexistent/repo").has_value());
}

TEST(ExperimentDb, DbPathParameterThenEnvironment)
{
  unsetenv("KR3_EXPERIMENT_DB");
  EXPECT_EQ(experiment_db_path(""), "");
  setenv("KR3_EXPERIMENT_DB", "/runs/experiments.db", 1);
  EXPECT_EQ(experiment_db_path(""), "/runs/experiments.db");
  EXPECT_EQ(experiment_db_path("/tmp/x.db"), "/tmp/x.db");
  unsetenv("KR3_EXPERIMENT_DB");
}

TEST(ExperimentDb, RecordAppRunLinksMetricsAndBag)
{
  const fs::path dir = fresh_dir("kr3_db_apprun");
  const std::string path = (dir / "exp.db").string();
  const fs::path bag = dir / "bag";
  fs::create_directories(bag);
  std::ofstream(bag / "b.mcap") << std::string(2000, '0');
  AppRunRecord r;
  r.experiment_id = "pick_place";
  r.hypothesis = "randomized picks succeed";
  r.max_speed_pct = 25.0;
  r.notes = "seed=2 trials=20";
  r.metrics = {{"success_rate", 1.0}, {"cycle_mean_s", 26.6}};
  r.units = {{"cycle_mean_s", "s"}};
  r.bag_path = bag.string();
  r.bag_format = "mcap";
  const std::string run1 = record_app_run(path, r);
  const std::string run2 = record_app_run(path, r);  // same experiment, second run
  EXPECT_NE(run1, run2);
  ExperimentDB db(path);
  ASSERT_EQ(db.runs("pick_place").size(), 2u);
  EXPECT_NEAR(db.metrics(run1).at("cycle_mean_s"), 26.6, 1e-12);
  EXPECT_EQ(db.query_text("SELECT notes FROM run WHERE run_id=?", run1), "seed=2 trials=20");
  EXPECT_EQ(db.query_text("SELECT mode FROM run WHERE run_id=?", run1), "sim");
  EXPECT_EQ(db.query_text("SELECT format FROM bag_file WHERE run_id=?", run2), "mcap");
  r.hw_mode = "real";
  EXPECT_EQ(db.query_text("SELECT mode FROM run WHERE run_id=?", record_app_run(path, r)), "hil");
  r.level = "L9";
  r.experiment_id = "bad_level";
  EXPECT_THROW(record_app_run(path, r), DbError);
}

TEST(ExperimentDb, FlagsExcludeInvalidRunsFromReportAndExport)
{
  const fs::path dir = fresh_dir("kr3_db_flags");
  const std::string path = (dir / "exp.db").string();
  AppRunRecord r;
  r.experiment_id = "pick_place";
  r.hypothesis = "picks succeed";
  r.max_speed_pct = 10.0;
  r.metrics = {{"success_rate", 1.0}, {"cycle_mean_s", 25.5}};
  r.units = {{"cycle_mean_s", "s"}};
  const std::string good = record_app_run(path, r);
  r.metrics = {{"success_rate", 0.0}};
  const std::string bad = record_app_run(path, r);
  {
    ExperimentDB db(path);
    db.flag_run(bad, "invalid", "MoveGroup not reachable (setup)");
    db.flag_run(good, "valid", "");
    EXPECT_THROW(db.flag_run("no-such-run", "valid", ""), DbError);
    EXPECT_THROW(db.flag_run(good, "maybe", ""), DbError);
    const auto runs = db.all_runs();
    ASSERT_EQ(runs.size(), 2u);
    EXPECT_EQ(runs[0].flag == "invalid" ? runs[0].flag_reason : runs[1].flag_reason,
              "MoveGroup not reachable (setup)");
    EXPECT_TRUE(db.all_runs("2999-01-01T00:00:00").empty());
    ASSERT_EQ(db.experiments().size(), 1u);
    EXPECT_EQ(db.experiments()[0].hypothesis, "picks succeed");
    EXPECT_EQ(db.metric_rows(good).size(), 2u);
  }
  const std::string md = render_report({path}, "Test day");
  EXPECT_NE(md.find("# Test day"), std::string::npos);
  EXPECT_NE(md.find(good), std::string::npos);
  EXPECT_NE(md.find("cycle_mean_s = 25.5 s"), std::string::npos);
  EXPECT_NE(md.find("Invalid (excluded): `" + bad + "` MoveGroup not reachable (setup)"), std::string::npos);
  const std::string csv = export_csv({path});
  EXPECT_NE(csv.find(good), std::string::npos);
  EXPECT_EQ(csv.find(bad), std::string::npos);
  EXPECT_EQ(std::count(csv.begin(), csv.end(), '\n'), 3);  // header + 2 metrics of the valid run
}

TEST(ExperimentDb, RealHypothesisReplacesPlaceholderOnly)
{
  const fs::path dir = fresh_dir("kr3_db_hypothesis");
  ExperimentDB db((dir / "exp.db").string());
  db.add_experiment("E10", "session log", "L1");  // recorder came first
  db.add_experiment("E10", "200 randomized picks succeed >= 95 %", "L1");
  EXPECT_EQ(db.query_text("SELECT hypothesis FROM experiment WHERE id=?", "E10"),
            "200 randomized picks succeed >= 95 %");
  db.add_experiment("E10", "a different claim", "L1");  // a real hypothesis is never replaced
  EXPECT_EQ(db.query_text("SELECT hypothesis FROM experiment WHERE id=?", "E10"),
            "200 randomized picks succeed >= 95 %");
}

TEST(ExperimentDb, LevelFollowsHardwareMode)
{
  EXPECT_EQ(level_for_hw_mode("mock"), "L0");
  EXPECT_EQ(level_for_hw_mode("gz"), "L1");
  EXPECT_EQ(level_for_hw_mode("rsisim"), "L2");
  EXPECT_EQ(level_for_hw_mode("real"), "L3");
  EXPECT_EQ(level_for_hw_mode("teleport"), "");
}

TEST(ExperimentDb, Sha256KnownVectors)
{
  EXPECT_EQ(sha256_text(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(sha256_text("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(sha256_text(std::string(1000, 'a')).size(), 64u);
  EXPECT_FALSE(sha256_file("/nonexistent/file").has_value());
}

TEST(ExperimentDb, AppRunAttachesToTheSessionRunOnce)
{
  const fs::path dir = fresh_dir("kr3_db_session");
  const std::string path = (dir / "exp.db").string();
  std::string session;
  {
    // what cell_recorder does at session start
    ExperimentDB db(path);
    db.add_experiment("E210_pick", "session log", "L1");
    RunOptions opt;
    opt.hw_mode = "gz";
    opt.notes = "cell_recorder";
    session = db.start_run("E210_pick", "sim", 25.0, opt);
    db.add_metrics(session, {{"msgs/joint_states", 1000.0}});
  }
  AppRunRecord r;
  r.experiment_id = "E210_pick";
  r.hypothesis = "200 randomized picks at L1 succeed";
  r.level = "L1";
  r.hw_mode = "gz";
  r.max_speed_pct = 25.0;
  r.notes = "pick_place trials=200";
  r.metrics = {{"success_rate", 1.0}};
  r.session_run_id = session;
  EXPECT_EQ(record_app_run(path, r), session);  // one run for bag, tracking and app result

  ExperimentDB db(path);
  ASSERT_EQ(db.runs("E210_pick").size(), 1u);
  const auto m = db.metrics(session);
  EXPECT_EQ(m.at("success_rate"), 1.0);
  EXPECT_EQ(m.at("msgs/joint_states"), 1000.0);
  EXPECT_EQ(db.query_text("SELECT notes FROM run WHERE run_id=?", session),
            "cell_recorder; pick_place trials=200");
  // the placeholder hypothesis of the recorder is replaced by the real one
  EXPECT_EQ(db.query_text("SELECT hypothesis FROM experiment WHERE id=?", "E210_pick"),
            "200 randomized picks at L1 succeed");

  // a second app run in the same session: own run, the first result stays untouched
  const auto second = record_app_run(path, r);
  EXPECT_NE(second, session);
  EXPECT_EQ(db.runs("E210_pick").size(), 2u);
  // a session of another experiment (or an unknown run id) is never used
  r.experiment_id = "E220_pallet";
  EXPECT_NE(record_app_run(path, r), session);
  r.session_run_id = "no-such-run";
  EXPECT_NE(record_app_run(path, r), "no-such-run");
}

TEST(ExperimentDb, StatsGroupRepeatsAndExcludeInvalidRuns)
{
  const fs::path dir = fresh_dir("kr3_db_stats");
  const std::string path = (dir / "exp.db").string();
  auto add = [&](const std::string & exp, const std::string & level, double cycle) {
    AppRunRecord r;
    r.experiment_id = exp;
    r.level = level;
    r.hw_mode = level == "L1" ? "gz" : "mock";
    r.metrics = {{"cycle_mean_s", cycle}, {"success_rate", 1.0}, {"other", 7.0}};
    r.units = {{"cycle_mean_s", "s"}};
    return record_app_run(path, r);
  };
  add("E310_pick50_L0_s301", "L0", 12.0);
  add("E310_pick50_L0_s302", "L0", 13.0);
  add("E310_pick50_L0_s303", "L0", 14.0);
  add("E310_pick50_L1_s301", "L1", 15.0);
  const auto bad = add("E310_pick50_L1_s302", "L1", 99.0);
  ExperimentDB(path).flag_run(bad, "invalid", "setup failed");
  add("E999_unrelated", "L0", 1.0);

  const auto md = render_stats({path}, "C02", "^(E3[0-9]+_[a-z]+)[0-9]*_(L[0-9])_",
                               "^(cycle_mean_s|success_rate)$");
  // L0: 12, 13, 14 -> mean 13, sample std 1, min 12, max 14
  EXPECT_NE(md.find("| E310_pick L0 | cycle_mean_s | 3 | 13 | 1 | 12 | 14 | s |"), std::string::npos) << md;
  EXPECT_NE(md.find("| E310_pick L0 | success_rate | 3 | 1 | 0 | 1 | 1 |"), std::string::npos) << md;
  // L1: only the valid run (the invalid 99 s is excluded and counted)
  EXPECT_NE(md.find("| E310_pick L1 | cycle_mean_s | 1 | 15 | 0 | 15 | 15 | s |"), std::string::npos) << md;
  EXPECT_NE(md.find("4 valid runs (1 invalid runs excluded)"), std::string::npos) << md;
  EXPECT_EQ(md.find("other"), std::string::npos);
  EXPECT_EQ(md.find("E999"), std::string::npos);
}
