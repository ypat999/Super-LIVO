#include "fast_livo_split/state_stage_recorder.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

int main() {
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() / "state_stage_ring_test.csv";
  {
    fast_livo_split::StateStageRecorder recorder(3);
    for (uint64_t i = 0; i < 5; ++i) {
      fast_livo_split::StateStageSample s;
      s.sequence = i;
      s.event_time = 100.0 + i;
      s.stage = "test";
      s.p = {static_cast<double>(i), 0, 0};
      s.q = {0, 0, 0, 1};
      s.valid = 3;
      recorder.record(s);
    }
    if (recorder.size() != 3 || recorder.dropped() != 2) {
      std::cerr << "ring capacity/drop count failed\n";
      return 1;
    }
    std::string error;
    if (!recorder.flushCsv(path.string(), &error)) {
      std::cerr << error << '\n';
      return 1;
    }
  }
  std::ifstream in(path);
  std::string line;
  int data_rows = 0;
  uint64_t first_sequence = 0;
  int first_valid = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == 'w' || line[0] == '#') continue;
    std::stringstream ss(line);
    std::string field;
    uint64_t sequence = 0;
    int column = 0;
    while (std::getline(ss, field, ',')) {
      if (column == 2) sequence = std::stoull(field);
      if (column == 35) first_valid = std::stoi(field);
      ++column;
    }
    if (data_rows == 0) {
      first_sequence = sequence;
      if (column != 36) {
        std::cerr << "unexpected CSV column count: " << column << '\n';
        return 1;
      }
    }
    ++data_rows;
  }
  if (data_rows != 3 || first_sequence != 2 || first_valid != 3) {
    std::cerr << "ring order or CSV row count failed: rows=" << data_rows
              << " first_sequence=" << first_sequence
              << " first_valid=" << first_valid << '\n';
    return 1;
  }
  std::cout << "state stage ring checks passed\n";
  return 0;
}
