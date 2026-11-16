// Minimal experiment data model (roadmap Ch. 13, Fig. 19): SQLite + MCAP bags, tied by run_id.
// EXPERIMENT 1-n RUN; RUN 1-1 CONFIG_SNAPSHOT; RUN 1-n BAG_FILE; RUN 1-n METRIC.
// An unlogged experiment didn't happen (principle P6).
#pragma once

#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

struct sqlite3;

namespace kr3_metrics
{

/// Thrown when SQLite rejects a statement (constraint violations included).
class DbError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

std::optional<std::string> sha256_file(const std::string & path);
std::string sha256_text(const std::string & text);
/// Commit that produced a run. $KR3_GIT_SHA wins (set by scripts/sim.sh on the host, may end in
/// "-dirty"): inside a container the working directory is usually not the repository.
/// Otherwise `git -C repo rev-parse HEAD`.
std::optional<std::string> git_sha(const std::string & repo = ".");
/// True if the rosbag2 MCAP storage plugin is installed (looked up in AMENT_PREFIX_PATH).
bool mcap_available();
/// Storage id for new bags: "mcap" when available (Foxglove reads it natively), else "sqlite3".
std::string default_bag_storage();
/// Fidelity level of a hardware mode: mock L0, gz L1, rsisim L2, real L3 ("" if unknown).
std::string level_for_hw_mode(const std::string & hw_mode);
/// Experiment DB an application writes to: `param` if set, else $KR3_EXPERIMENT_DB, else "" (none).
std::string experiment_db_path(const std::string & param);

struct RunOptions
{
  std::string hw_mode;
  std::string urdf_xml;
  std::string operator_name;
  std::string notes;
  std::string repo = ".";
  std::string controllers_yaml;   // path, hashed if it exists
  std::string rsi_xml;            // path, hashed if it exists
  std::string tool_load_data;
};

struct RunInfo
{
  std::string run_id, experiment_id, start, git_sha, mode, hw_mode, notes;
  double max_speed_pct{0.0};
  std::string flag;         // "" (not reviewed), "valid", "invalid"
  std::string flag_reason;
};

struct ExperimentInfo
{
  std::string id, hypothesis, level;
};

class ExperimentDB
{
public:
  explicit ExperimentDB(const std::string & path = "runs/experiments.db");
  ~ExperimentDB();
  ExperimentDB(const ExperimentDB &) = delete;
  ExperimentDB & operator=(const ExperimentDB &) = delete;

  /// Adds the experiment if it does not exist. level must be L0..L4 (CHECK constraint).
  std::string add_experiment(const std::string & id, const std::string & hypothesis, const std::string & level);
  /// mode: sim | shadow | hil. Returns the new run_id.
  std::string start_run(const std::string & experiment_id, const std::string & mode,
                        double max_speed_pct, const RunOptions & opt = {});
  void add_bag(const std::string & run_id, const std::string & path, const std::string & format = "mcap");
  void add_metrics(const std::string & run_id, const std::map<std::string, double> & metrics,
                   const std::map<std::string, std::string> & units = {});
  std::map<std::string, double> metrics(const std::string & run_id) const;
  /// (run_id, mode, max_speed_pct) ordered by start.
  std::vector<std::tuple<std::string, std::string, double>> runs(const std::string & experiment_id) const;
  /// Single text value, for tests/inspection (empty optional if NULL / no row).
  std::optional<std::string> query_text(const std::string & sql, const std::string & arg) const;

  /// Data hygiene: mark a run valid or invalid (e.g. the setup failed, not the robot).
  /// Invalid runs stay in the DB for traceability but are excluded from exports and reports.
  void flag_run(const std::string & run_id, const std::string & flag, const std::string & reason);
  /// Appends "; text" to the notes of a run (no-op if the run does not exist).
  void append_notes(const std::string & run_id, const std::string & text);
  /// Experiment of a run, empty optional if the run does not exist.
  std::optional<std::string> experiment_of(const std::string & run_id) const;
  /// All runs (optionally only those started at or after `since`, ISO "YYYY-MM-DDTHH:MM:SS").
  std::vector<RunInfo> all_runs(const std::string & since = "") const;
  std::vector<ExperimentInfo> experiments() const;
  /// (name, value, unit) of one run, ordered by name.
  std::vector<std::tuple<std::string, double, std::string>> metric_rows(const std::string & run_id) const;
  /// (path, format, size_mb) of one run.
  std::vector<std::tuple<std::string, std::string, double>> bags(const std::string & run_id) const;

private:
  void exec(const std::string & sql) const;
  sqlite3 * db_ = nullptr;
};

/// One finished application run (one invocation of pick_place, palletizing, welding, ...).
struct AppRunRecord
{
  std::string experiment_id;      // e.g. "pick_place"
  std::string hypothesis;         // stored once per experiment
  std::string level{"L0"};        // L0..L4
  std::string hw_mode{"mock"};    // mock | gz | rsisim | real  (real -> run mode "hil")
  double max_speed_pct{0.0};
  std::string notes;              // parameters, report file, ...
  std::map<std::string, double> metrics;
  std::map<std::string, std::string> units;
  std::string bag_path;           // optional
  std::string bag_format;         // default: detected storage
  /// Session run (cell_recorder, /cell/session) to attach to. If it exists in the DB under the
  /// same experiment, metrics and bag are added to it and notes appended; else a new run.
  std::string session_run_id;
};

/// Opens (creates) the DB at db_path, adds the experiment if new, starts a run (or attaches to
/// r.session_run_id), stores metrics and the optional bag. Returns the run_id. Throws DbError
/// on constraint violations.
std::string record_app_run(const std::string & db_path, const AppRunRecord & r);

/// Markdown report over one or more experiment DBs (e.g. every class of one day): per
/// experiment the hypothesis, level and a table of valid runs with their metrics, bags and
/// git commits; invalid runs only listed with their reason. Runs marked "-dirty" are flagged.
std::string render_report(const std::vector<std::string> & db_paths, const std::string & title);

/// CSV (run_id, experiment_id, start, git_sha, mode, hw_mode, max_speed_pct, metric, value,
/// unit) of all runs that are not flagged invalid.
std::string export_csv(const std::vector<std::string> & db_paths);

/// Repeatability statistics for campaigns with repeats (e.g. C02). Valid runs whose experiment
/// id matches `group_regex` are grouped by its capture groups (joined by a space), and every
/// metric matching `metric_regex` is summarised per group: n, mean, sample standard deviation,
/// min, max. Example: group "^(E3[0-9]+_[a-z]+)[0-9]*_(L[0-9])_", metric
/// "^(success_rate|cycle_mean_s)$" gives one table row per app, level and metric. Markdown.
std::string render_stats(const std::vector<std::string> & db_paths, const std::string & title,
                         const std::string & group_regex, const std::string & metric_regex);

}  // namespace kr3_metrics
