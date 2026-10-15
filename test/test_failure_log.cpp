// Every row of test/failure_log.csv is a failure that happened once. The
// `outcomes` column is what the backend returned during that run (recorded by
// RecordingRobot); replaying it through FakeRobot reproduces the tree's exact
// decisions. A row that stops passing means a tree change brought a fixed bug
// back, or changed how a known failure is handled -- either way, someone has to look.

#include "urbt/fake_robot.hpp"
#include "urbt/trial.hpp"

#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

namespace urbt {
namespace {

struct LoggedFailure {
  std::string id;
  std::string source;
  std::string tree;
  std::string outcomes;
  std::string expect_status;
  bool expect_safe_stop = false;
  std::string description;
};

// So a failing row prints as "F009 (sim:seed=1)" instead of a byte dump.
void PrintTo(const LoggedFailure& row, std::ostream* os) { *os << row.id << " (" << row.source << ")"; }

// Minimal CSV: comma-separated, double quotes around fields that contain commas.
std::vector<std::string> splitCsvLine(const std::string& line) {
  std::vector<std::string> fields(1);
  bool quoted = false;
  for (size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '"') {
      if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
        fields.back() += '"';
        ++i;
      } else {
        quoted = !quoted;
      }
    } else if (c == ',' && !quoted) {
      fields.emplace_back();
    } else if (c != '\r') {
      fields.back() += c;
    }
  }
  return fields;
}

std::vector<LoggedFailure> loadFailureLog() {
  std::ifstream in(URBT_FAILURE_LOG);
  if (!in) throw std::runtime_error("cannot open " URBT_FAILURE_LOG);
  std::vector<LoggedFailure> rows;
  std::string line;
  std::getline(in, line);  // header
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    const auto f = splitCsvLine(line);
    if (f.size() != 7) throw std::runtime_error("bad failure_log row: " + line);
    rows.push_back({f[0], f[1], f[2], f[3], f[4], f[5] == "1", f[6]});
  }
  return rows;
}

class FailureLog : public ::testing::TestWithParam<LoggedFailure> {};

TEST_P(FailureLog, ReplaysToExpectedOutcome) {
  const LoggedFailure& row = GetParam();
  SCOPED_TRACE(row.id + " (" + row.source + "): " + row.description);

  FakeRobot fake(OutcomeScript::parse(row.outcomes));
  TrialConfig cfg;
  cfg.tree_file = std::string(URBT_TREES_DIR) + "/pick_place_" + row.tree + ".xml";
  cfg.max_ticks = 5000;
  const TrialResult r = runTrial(fake.robot(), cfg);

  ASSERT_FALSE(r.timed_out);
  EXPECT_EQ(BT::toStr(r.status), row.expect_status);
  EXPECT_EQ(r.log.safe_stopped, row.expect_safe_stop);
  EXPECT_EQ(fake.activeJobs(), 0);
}

INSTANTIATE_TEST_SUITE_P(Logged, FailureLog, ::testing::ValuesIn(loadFailureLog()),
                         [](const auto& info) { return info.param.id + "_" + info.param.tree; });

}  // namespace
}  // namespace urbt
