#include "kr3_metrics/experiment_db.hpp"

#include <sqlite3.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <algorithm>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>

#include "sha256.hpp"

namespace fs = std::filesystem;

namespace kr3_metrics
{
namespace
{

const char * kSchema = R"SQL(
CREATE TABLE IF NOT EXISTS experiment (
  id TEXT PRIMARY KEY, hypothesis TEXT NOT NULL,
  level TEXT NOT NULL CHECK (level IN ('L0','L1','L2','L3','L4')));
CREATE TABLE IF NOT EXISTS run (
  run_id TEXT PRIMARY KEY, experiment_id TEXT NOT NULL REFERENCES experiment(id),
  start TEXT NOT NULL, git_sha TEXT, mode TEXT NOT NULL CHECK (mode IN ('sim','shadow','hil')),
  hw_mode TEXT, max_speed_pct REAL NOT NULL, urdf_hash TEXT, operator TEXT, notes TEXT);
CREATE TABLE IF NOT EXISTS config_snapshot (
  run_id TEXT PRIMARY KEY REFERENCES run(run_id),
  controllers_yaml_hash TEXT, rsi_xml_hash TEXT, tool_load_data TEXT);
CREATE TABLE IF NOT EXISTS bag_file (
  run_id TEXT NOT NULL REFERENCES run(run_id), path TEXT NOT NULL,
  format TEXT NOT NULL DEFAULT 'mcap', size_mb REAL);
CREATE TABLE IF NOT EXISTS metric (
  run_id TEXT NOT NULL REFERENCES run(run_id), name TEXT NOT NULL, value REAL NOT NULL, unit TEXT);
CREATE TABLE IF NOT EXISTS run_flag (
  run_id TEXT PRIMARY KEY REFERENCES run(run_id),
  flag TEXT NOT NULL CHECK (flag IN ('valid','invalid')), reason TEXT, at TEXT NOT NULL);
)SQL";

std::string col(sqlite3_stmt * s, int i)
{
  const unsigned char * t = sqlite3_column_text(s, i);
  return t ? reinterpret_cast<const char *>(t) : "";
}

using Stmt = std::unique_ptr<sqlite3_stmt, int (*)(sqlite3_stmt *)>;

Stmt prepare(sqlite3 * db, const std::string & sql)
{
  sqlite3_stmt * s = nullptr;
  if (sqlite3_prepare_v2(db, sql.c_str(), -1, &s, nullptr) != SQLITE_OK) {
    throw DbError(std::string("prepare failed: ") + sqlite3_errmsg(db));
  }
  return Stmt(s, sqlite3_finalize);
}

void bind_param(sqlite3_stmt * s, int i, const std::optional<std::string> & v)
{
  if (v) {
    sqlite3_bind_text(s, i, v->c_str(), -1, SQLITE_TRANSIENT);
  } else {
    sqlite3_bind_null(s, i);
  }
}

void step_done(sqlite3 * db, sqlite3_stmt * s)
{
  if (sqlite3_step(s) != SQLITE_DONE) {
    throw DbError(std::string("statement failed: ") + sqlite3_errmsg(db));
  }
}

std::optional<std::string> nonempty(const std::string & s)
{
  return s.empty() ? std::nullopt : std::optional<std::string>(s);
}

std::string now_str(const char * fmt)
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), fmt, &tm);
  return buf;
}

}  // namespace

std::optional<std::string> sha256_file(const std::string & path)
{
  if (path.empty() || !fs::exists(path)) {
    return std::nullopt;
  }
  std::ifstream f(path, std::ios::binary);
  detail::Sha256 h;
  char buf[1 << 16];
  while (f.read(buf, sizeof(buf)) || f.gcount() > 0) {
    h.update(reinterpret_cast<const uint8_t *>(buf), static_cast<std::size_t>(f.gcount()));
  }
  return h.hex();
}

std::string sha256_text(const std::string & text)
{
  detail::Sha256 h;
  h.update(text);
  return h.hex();
}

std::optional<std::string> git_sha(const std::string & repo)
{
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  if (const char * env = std::getenv("KR3_GIT_SHA"); env && *env) {
    return std::string(env);
  }
  const std::string cmd = "git -C '" + repo + "' rev-parse HEAD 2>/dev/null";
  std::unique_ptr<FILE, int (*)(FILE *)> p(popen(cmd.c_str(), "r"), pclose);
  if (!p) {
    return std::nullopt;
  }
  char buf[128] = {0};
  if (!std::fgets(buf, sizeof(buf), p.get())) {
    return std::nullopt;
  }
  std::string s(buf);
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) {
    s.pop_back();
  }
  return s.size() == 40 ? std::optional<std::string>(s) : std::nullopt;
}

bool mcap_available()
{
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * prefix = std::getenv("AMENT_PREFIX_PATH");
  if (!prefix) {
    return false;
  }
  const std::string p(prefix);
  size_t start = 0;
  while (start <= p.size()) {
    const size_t end = p.find(':', start);
    const std::string dir = p.substr(start, end == std::string::npos ? std::string::npos : end - start);
    if (!dir.empty() && fs::exists(dir + "/share/rosbag2_storage_mcap")) {
      return true;
    }
    if (end == std::string::npos) {
      break;
    }
    start = end + 1;
  }
  return false;
}

std::string default_bag_storage()
{
  return mcap_available() ? "mcap" : "sqlite3";
}

std::string level_for_hw_mode(const std::string & hw_mode)
{
  if (hw_mode == "mock") return "L0";
  if (hw_mode == "gz") return "L1";
  if (hw_mode == "rsisim") return "L2";
  if (hw_mode == "real") return "L3";
  return "";
}

std::string experiment_db_path(const std::string & param)
{
  if (!param.empty()) {
    return param;
  }
  // NOLINTNEXTLINE(concurrency-mt-unsafe): read-only environment (no setenv/putenv in the code)
  const char * env = std::getenv("KR3_EXPERIMENT_DB");
  return env ? std::string(env) : std::string();
}

std::string record_app_run(const std::string & db_path, const AppRunRecord & r)
{
  ExperimentDB db(db_path);
  db.add_experiment(r.experiment_id, r.hypothesis.empty() ? r.experiment_id : r.hypothesis, r.level);
  std::string run_id;
  // attach once: a second application run in the same session (metric names already present)
  // gets a run of its own rather than overwriting or duplicating the first one's result
  bool attach = !r.session_run_id.empty() && db.experiment_of(r.session_run_id) == r.experiment_id;
  if (attach) {
    const auto existing = db.metrics(r.session_run_id);
    for (const auto & kv : r.metrics) {
      if (existing.count(kv.first)) { attach = false; break; }
    }
  }
  if (attach) {
    run_id = r.session_run_id;  // same cell session: one run for bag, tracking and app result
    db.append_notes(run_id, r.notes);
  } else {
    RunOptions opt;
    opt.hw_mode = r.hw_mode;
    opt.notes = r.notes;
    run_id = db.start_run(r.experiment_id, r.hw_mode == "real" ? "hil" : "sim",
                          r.max_speed_pct, opt);
  }
  if (!r.metrics.empty()) {
    db.add_metrics(run_id, r.metrics, r.units);
  }
  if (!r.bag_path.empty()) {
    db.add_bag(run_id, r.bag_path, r.bag_format.empty() ? default_bag_storage() : r.bag_format);
  }
  return run_id;
}

ExperimentDB::ExperimentDB(const std::string & path)
{
  const fs::path parent = fs::path(path).parent_path();
  if (!parent.empty()) {
    fs::create_directories(parent);
  }
  if (sqlite3_open(path.c_str(), &db_) != SQLITE_OK) {
    const std::string msg = db_ ? sqlite3_errmsg(db_) : "out of memory";
    sqlite3_close(db_);
    db_ = nullptr;
    throw DbError("cannot open " + path + ": " + msg);
  }
  // Recorder, application and experiment runner write the same DB concurrently: wait for a
  // lock instead of failing with SQLITE_BUSY (which would drop that writer's metrics).
  sqlite3_busy_timeout(db_, 10000);
  exec("PRAGMA foreign_keys = ON;");
  exec(kSchema);
}

ExperimentDB::~ExperimentDB()
{
  sqlite3_close(db_);
}

void ExperimentDB::exec(const std::string & sql) const
{
  char * err = nullptr;
  if (sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err) != SQLITE_OK) {
    const std::string msg = err ? err : "unknown";
    sqlite3_free(err);
    throw DbError(msg);
  }
}

std::string ExperimentDB::add_experiment(const std::string & id, const std::string & hypothesis,
                                         const std::string & level)
{
  // plain INSERT: 'OR IGNORE' would also swallow CHECK violations (e.g. level 'L9')
  if (const auto existing = query_text("SELECT hypothesis FROM experiment WHERE id=?", id)) {
    // A session recorder may have created the experiment first with a placeholder text;
    // the first real hypothesis replaces it (never one real hypothesis by another).
    const bool placeholder = existing->empty() || *existing == "session log" || *existing == id;
    if (placeholder && !hypothesis.empty() && hypothesis != "session log" && hypothesis != id) {
      auto u = prepare(db_, "UPDATE experiment SET hypothesis=? WHERE id=?");
      bind_param(u.get(), 1, hypothesis);
      bind_param(u.get(), 2, id);
      step_done(db_, u.get());
    }
    return id;
  }
  auto s = prepare(db_, "INSERT INTO experiment VALUES (?,?,?)");
  bind_param(s.get(), 1, id);
  bind_param(s.get(), 2, hypothesis);
  bind_param(s.get(), 3, level);
  step_done(db_, s.get());
  return id;
}

std::string ExperimentDB::start_run(const std::string & experiment_id, const std::string & mode,
                                    double max_speed_pct, const RunOptions & opt)
{
  static std::mt19937 rng(std::random_device{}());
  char suffix[8];
  std::snprintf(suffix, sizeof(suffix), "%06x", static_cast<unsigned>(rng() & 0xffffff));
  std::string run_id = now_str("%Y-%m-%d-%H%M%S-") + suffix;
  auto s = prepare(db_, "INSERT INTO run VALUES (?,?,?,?,?,?,?,?,?,?)");
  bind_param(s.get(), 1, run_id);
  bind_param(s.get(), 2, experiment_id);
  bind_param(s.get(), 3, now_str("%Y-%m-%dT%H:%M:%S"));
  bind_param(s.get(), 4, git_sha(opt.repo));
  bind_param(s.get(), 5, mode);
  bind_param(s.get(), 6, opt.hw_mode);
  sqlite3_bind_double(s.get(), 7, max_speed_pct);
  bind_param(s.get(), 8, opt.urdf_xml.empty() ? std::nullopt : std::optional<std::string>(sha256_text(opt.urdf_xml)));
  bind_param(s.get(), 9, opt.operator_name);
  bind_param(s.get(), 10, opt.notes);
  step_done(db_, s.get());
  auto c = prepare(db_, "INSERT INTO config_snapshot VALUES (?,?,?,?)");
  bind_param(c.get(), 1, run_id);
  bind_param(c.get(), 2, sha256_file(opt.controllers_yaml));
  bind_param(c.get(), 3, sha256_file(opt.rsi_xml));
  bind_param(c.get(), 4, nonempty(opt.tool_load_data));
  step_done(db_, c.get());
  return run_id;
}

void ExperimentDB::add_bag(const std::string & run_id, const std::string & path, const std::string & format)
{
  std::optional<double> size_mb;
  if (fs::exists(path)) {
    uintmax_t total = 0;
    if (fs::is_directory(path)) {
      for (const auto & e : fs::recursive_directory_iterator(path)) {
        if (e.is_regular_file()) {
          total += e.file_size();
        }
      }
    } else {
      total = fs::file_size(path);
    }
    size_mb = static_cast<double>(total) / 1e6;
  }
  auto s = prepare(db_, "INSERT INTO bag_file VALUES (?,?,?,?)");
  bind_param(s.get(), 1, run_id);
  bind_param(s.get(), 2, path);
  bind_param(s.get(), 3, format);
  if (size_mb) {
    sqlite3_bind_double(s.get(), 4, *size_mb);
  } else {
    sqlite3_bind_null(s.get(), 4);
  }
  step_done(db_, s.get());
}

void ExperimentDB::add_metrics(const std::string & run_id, const std::map<std::string, double> & metrics,
                               const std::map<std::string, std::string> & units)
{
  exec("BEGIN;");
  try {
    for (const auto & [name, value] : metrics) {
      auto s = prepare(db_, "INSERT INTO metric VALUES (?,?,?,?)");
      bind_param(s.get(), 1, run_id);
      bind_param(s.get(), 2, name);
      sqlite3_bind_double(s.get(), 3, value);
      auto u = units.find(name);
      bind_param(s.get(), 4, std::string(u == units.end() ? "" : u->second));
      step_done(db_, s.get());
    }
    exec("COMMIT;");
  } catch (...) {
    exec("ROLLBACK;");
    throw;
  }
}

std::map<std::string, double> ExperimentDB::metrics(const std::string & run_id) const
{
  auto s = prepare(db_, "SELECT name, value FROM metric WHERE run_id=?");
  bind_param(s.get(), 1, run_id);
  std::map<std::string, double> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    out[reinterpret_cast<const char *>(sqlite3_column_text(s.get(), 0))] = sqlite3_column_double(s.get(), 1);
  }
  return out;
}

std::vector<std::tuple<std::string, std::string, double>> ExperimentDB::runs(const std::string & experiment_id) const
{
  auto s = prepare(db_, "SELECT run_id, mode, max_speed_pct FROM run WHERE experiment_id=? ORDER BY start");
  bind_param(s.get(), 1, experiment_id);
  std::vector<std::tuple<std::string, std::string, double>> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    out.emplace_back(reinterpret_cast<const char *>(sqlite3_column_text(s.get(), 0)),
                     reinterpret_cast<const char *>(sqlite3_column_text(s.get(), 1)),
                     sqlite3_column_double(s.get(), 2));
  }
  return out;
}

std::optional<std::string> ExperimentDB::query_text(const std::string & sql, const std::string & arg) const
{
  auto s = prepare(db_, sql);
  bind_param(s.get(), 1, arg);
  if (sqlite3_step(s.get()) != SQLITE_ROW || sqlite3_column_type(s.get(), 0) == SQLITE_NULL) {
    return std::nullopt;
  }
  return std::string(reinterpret_cast<const char *>(sqlite3_column_text(s.get(), 0)));
}

void ExperimentDB::flag_run(const std::string & run_id, const std::string & flag, const std::string & reason)
{
  if (!query_text("SELECT run_id FROM run WHERE run_id=?", run_id)) {
    throw DbError("unknown run " + run_id);
  }
  auto s = prepare(db_, "INSERT OR REPLACE INTO run_flag VALUES (?,?,?,?)");
  bind_param(s.get(), 1, run_id);
  bind_param(s.get(), 2, flag);
  bind_param(s.get(), 3, reason);
  bind_param(s.get(), 4, now_str("%Y-%m-%dT%H:%M:%S"));
  step_done(db_, s.get());
}

void ExperimentDB::append_notes(const std::string & run_id, const std::string & text)
{
  auto s = prepare(db_,
    "UPDATE run SET notes = CASE WHEN notes IS NULL OR notes = '' THEN ? ELSE notes || '; ' || ? END "
    "WHERE run_id = ?");
  bind_param(s.get(), 1, text);
  bind_param(s.get(), 2, text);
  bind_param(s.get(), 3, run_id);
  step_done(db_, s.get());
}

std::optional<std::string> ExperimentDB::experiment_of(const std::string & run_id) const
{
  return query_text("SELECT experiment_id FROM run WHERE run_id=?", run_id);
}

std::vector<RunInfo> ExperimentDB::all_runs(const std::string & since) const
{
  auto s = prepare(db_,
    "SELECT r.run_id, r.experiment_id, r.start, r.git_sha, r.mode, r.hw_mode, r.notes, r.max_speed_pct, "
    "f.flag, f.reason FROM run r LEFT JOIN run_flag f ON f.run_id = r.run_id "
    "WHERE r.start >= ? ORDER BY r.start, r.run_id");
  bind_param(s.get(), 1, since);
  std::vector<RunInfo> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    RunInfo r;
    r.run_id = col(s.get(), 0);
    r.experiment_id = col(s.get(), 1);
    r.start = col(s.get(), 2);
    r.git_sha = col(s.get(), 3);
    r.mode = col(s.get(), 4);
    r.hw_mode = col(s.get(), 5);
    r.notes = col(s.get(), 6);
    r.max_speed_pct = sqlite3_column_double(s.get(), 7);
    r.flag = col(s.get(), 8);
    r.flag_reason = col(s.get(), 9);
    out.push_back(r);
  }
  return out;
}

std::vector<ExperimentInfo> ExperimentDB::experiments() const
{
  auto s = prepare(db_, "SELECT id, hypothesis, level FROM experiment ORDER BY id");
  std::vector<ExperimentInfo> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    out.push_back({col(s.get(), 0), col(s.get(), 1), col(s.get(), 2)});
  }
  return out;
}

std::vector<std::tuple<std::string, double, std::string>> ExperimentDB::metric_rows(const std::string & run_id) const
{
  auto s = prepare(db_, "SELECT name, value, unit FROM metric WHERE run_id=? ORDER BY name");
  bind_param(s.get(), 1, run_id);
  std::vector<std::tuple<std::string, double, std::string>> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    out.emplace_back(col(s.get(), 0), sqlite3_column_double(s.get(), 1), col(s.get(), 2));
  }
  return out;
}

std::vector<std::tuple<std::string, std::string, double>> ExperimentDB::bags(const std::string & run_id) const
{
  auto s = prepare(db_, "SELECT path, format, size_mb FROM bag_file WHERE run_id=?");
  bind_param(s.get(), 1, run_id);
  std::vector<std::tuple<std::string, std::string, double>> out;
  while (sqlite3_step(s.get()) == SQLITE_ROW) {
    out.emplace_back(col(s.get(), 0), col(s.get(), 1), sqlite3_column_double(s.get(), 2));
  }
  return out;
}

namespace
{
std::string fmt(double v)
{
  std::ostringstream o;
  if (std::abs(v - std::round(v)) < 1e-9 && std::abs(v) < 1e9) {
    o << static_cast<long long>(std::llround(v));
  } else {
    o << std::setprecision(4) << v;
  }
  return o.str();
}

std::string short_sha(const std::string & sha)
{
  if (sha.empty()) return "-";
  const bool dirty = sha.size() > 6 && sha.compare(sha.size() - 6, 6, "-dirty") == 0;
  return sha.substr(0, 7) + (dirty ? " (dirty)" : "");
}

std::string csv_field(const std::string & s)
{
  if (s.find_first_of(",\"\n") == std::string::npos) return s;
  std::string q = "\"";
  for (char c : s) q += (c == '"') ? std::string("\"\"") : std::string(1, c);
  return q + "\"";
}
}  // namespace

std::string render_report(const std::vector<std::string> & db_paths, const std::string & title)
{
  std::ostringstream md;
  md << "# " << title << "\n\n";
  md << "Generated by `kr3_lab report` from: ";
  for (size_t i = 0; i < db_paths.size(); ++i) md << (i ? ", " : "") << "`" << db_paths[i] << "`";
  md << ".\nOnly runs not flagged invalid are tabulated; runs with a `(dirty)` commit are not "
        "reproducible from git.\n";
  for (const auto & path : db_paths) {
    if (!fs::exists(path)) continue;
    ExperimentDB db(path);
    const auto runs = db.all_runs();
    for (const auto & e : db.experiments()) {
      std::vector<RunInfo> valid, invalid;
      for (const auto & r : runs) {
        if (r.experiment_id != e.id) continue;
        (r.flag == "invalid" ? invalid : valid).push_back(r);
      }
      if (valid.empty() && invalid.empty()) continue;
      md << "\n## " << e.id << " (" << e.level << ")\n\n";
      if (!e.hypothesis.empty() && e.hypothesis != e.id) md << "Hypothesis: " << e.hypothesis << "\n\n";
      if (!valid.empty()) {
        md << "| Run | Start | Commit | HW | Speed % | Metrics | Bag |\n|---|---|---|---|---|---|---|\n";
        for (const auto & r : valid) {
          std::string m;
          for (const auto & [name, value, unit] : db.metric_rows(r.run_id)) {
            if (name.rfind("msgs/", 0) == 0) continue;  // message counts: in the DB, not the report
            m += (m.empty() ? "" : "<br>") + name + " = " + fmt(value) + (unit.empty() ? "" : " " + unit);
          }
          std::string b;
          for (const auto & [p, f, mb] : db.bags(r.run_id)) b += (b.empty() ? "" : "<br>") + f + " " + fmt(mb) + " MB";
          md << "| `" << r.run_id << "` | " << r.start.substr(11) << " | " << short_sha(r.git_sha) << " | "
             << r.hw_mode << " | " << fmt(r.max_speed_pct) << " | " << (m.empty() ? "-" : m) << " | "
             << (b.empty() ? "-" : b) << " |\n";
          if (!r.notes.empty() && r.notes != "cell_recorder") md << "| | " << r.notes << " | | | | | |\n";
        }
      }
      if (!invalid.empty()) {
        md << "\nInvalid (excluded): ";
        for (size_t i = 0; i < invalid.size(); ++i) {
          md << (i ? "; " : "") << "`" << invalid[i].run_id << "` " << invalid[i].flag_reason;
        }
        md << "\n";
      }
    }
  }
  return md.str();
}

std::string export_csv(const std::vector<std::string> & db_paths)
{
  std::ostringstream csv;
  csv << "run_id,experiment_id,start,git_sha,mode,hw_mode,max_speed_pct,metric,value,unit\n";
  for (const auto & path : db_paths) {
    if (!fs::exists(path)) continue;
    ExperimentDB db(path);
    for (const auto & r : db.all_runs()) {
      if (r.flag == "invalid") continue;
      for (const auto & [name, value, unit] : db.metric_rows(r.run_id)) {
        csv << csv_field(r.run_id) << "," << csv_field(r.experiment_id) << "," << r.start << ","
            << csv_field(r.git_sha) << "," << r.mode << "," << r.hw_mode << "," << fmt(r.max_speed_pct)
            << "," << csv_field(name) << "," << std::setprecision(10) << value << "," << csv_field(unit) << "\n";
      }
    }
  }
  return csv.str();
}

std::string render_stats(const std::vector<std::string> & db_paths, const std::string & title,
                         const std::string & group_regex, const std::string & metric_regex)
{
  const std::regex group_re(group_regex), metric_re(metric_regex);
  // group -> metric -> values (map: sorted, so the report is stable)
  std::map<std::string, std::map<std::string, std::vector<double>>> data;
  std::map<std::string, std::string> units;
  std::map<std::string, std::set<std::string>> commits;
  size_t runs = 0, invalid = 0;
  for (const auto & path : db_paths) {
    if (!fs::exists(path)) continue;
    ExperimentDB db(path);
    for (const auto & r : db.all_runs()) {
      std::smatch m;
      if (!std::regex_search(r.experiment_id, m, group_re)) continue;
      if (r.flag == "invalid") {
        ++invalid;
        continue;
      }
      std::string key;
      for (size_t i = 1; i < m.size(); ++i) key += (i > 1 ? " " : "") + m[i].str();
      if (key.empty()) key = m[0].str();
      ++runs;
      commits[key].insert(r.git_sha.substr(0, 7));
      for (const auto & [name, value, unit] : db.metric_rows(r.run_id)) {
        if (!std::regex_search(name, metric_re)) continue;
        data[key][name].push_back(value);
        if (!unit.empty()) units[name] = unit;
      }
    }
  }
  std::ostringstream md;
  md << "# " << title << "\n\n" << runs << " valid runs";
  if (invalid) md << " (" << invalid << " invalid runs excluded)";
  md << "; standard deviation over repeats (n - 1).\n\n";
  md << "| group | metric | n | mean | std | min | max | unit |\n|---|---|---|---|---|---|---|---|\n";
  for (const auto & [group, metrics] : data) {
    for (const auto & [name, v] : metrics) {
      const double n = static_cast<double>(v.size());
      double mean = 0.0;
      for (double x : v) mean += x;
      mean /= n;
      double ss = 0.0;
      for (double x : v) ss += (x - mean) * (x - mean);
      const double sd = v.size() > 1 ? std::sqrt(ss / (n - 1.0)) : 0.0;
      const auto [lo, hi] = std::minmax_element(v.begin(), v.end());
      md << "| " << group << " | " << name << " | " << v.size() << " | " << fmt(mean) << " | "
         << fmt(sd) << " | " << fmt(*lo) << " | " << fmt(*hi) << " | "
         << (units.count(name) ? units[name] : "") << " |\n";
    }
  }
  md << "\nCommits per group:";
  for (const auto & [group, shas] : commits) {
    md << " " << group << " [";
    bool first = true;
    for (const auto & s : shas) { md << (first ? "" : ",") << s; first = false; }
    md << "]";
  }
  md << "\n";
  return md.str();
}

}  // namespace kr3_metrics
