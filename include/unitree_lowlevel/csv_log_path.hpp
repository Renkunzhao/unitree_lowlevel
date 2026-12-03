#pragma once

// Per-run file names for the CsvLogger output.
//
// The nodes used to write every run to the fixed name <log_path>/data.csv, so each launch overwrote the
// previous run's data. These helpers give every run its own file:
//
//   <log_path>/data_<YYYYMMDD_HHMMSS>_<config stem>.csv
//
// The time is the local wall clock when the node starts logging (the same clock as the rosbag2 directory
// names on the robot). The config stem is the policy/controller YAML name without extension, so a file can be
// matched to the policy that produced it. If that name already exists when the node saves (two runs started
// in the same second with the same config), "_pid<pid>" is appended instead of overwriting.
//
// After a successful save, <log_path>/data_latest.csv is pointed (relative symlink) at the newest file. An
// existing regular file called data_latest.csv is never replaced, and the old data.csv is never touched.

#include <unistd.h>

#include <ctime>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>

namespace unitree_lowlevel {

// Keep only characters that are safe in a file name; everything else becomes '_'.
inline std::string sanitizeCsvTag(const std::string& raw) {
  std::string out;
  out.reserve(raw.size());
  for (const char c : raw) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' ||
                    c == '_' || c == '.';
    out.push_back(ok ? c : '_');
  }
  if (out.size() > 96) {
    out.resize(96);
  }
  return out;
}

// "<dir>/data_<YYYYMMDD_HHMMSS>_<stem of config_file>.csv" (local time). dir may or may not end in '/'.
inline std::string makeRunCsvPath(const std::string& dir, const std::string& config_file) {
  const std::time_t now = std::time(nullptr);
  std::tm local_tm{};
  localtime_r(&now, &local_tm);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local_tm);

  std::string name = std::string("data_") + stamp;
  const std::string tag = sanitizeCsvTag(std::filesystem::path(config_file).stem().string());
  if (!tag.empty()) {
    name += "_" + tag;
  }
  return (std::filesystem::path(dir) / (name + ".csv")).string();
}

// Return path unchanged if nothing exists there yet, otherwise "<stem>_pid<pid>.csv" (then "_pid<pid>_<n>").
inline std::string uniqueCsvPath(const std::string& path) {
  namespace fs = std::filesystem;
  std::error_code ec;
  if (!fs::exists(path, ec)) {
    return path;
  }
  const fs::path p(path);
  const std::string base = (p.parent_path() / p.stem()).string() + "_pid" + std::to_string(::getpid());
  std::string candidate = base + ".csv";
  for (int n = 1; fs::exists(candidate, ec) && n < 1000; ++n) {
    candidate = base + "_" + std::to_string(n) + ".csv";
  }
  return candidate;
}

// Point "<dir of path>/data_latest.csv" at path (relative symlink). Best effort: failures only print a warning.
inline void updateLatestCsvLink(const std::string& path) {
  namespace fs = std::filesystem;
  std::error_code ec;
  const fs::path target(path);
  if (!fs::is_regular_file(target, ec)) {
    return;  // save() failed or wrote nothing; leave the previous link alone
  }
  const fs::path link = target.parent_path() / "data_latest.csv";
  if (fs::exists(fs::symlink_status(link, ec)) && !fs::is_symlink(fs::symlink_status(link, ec))) {
    std::cerr << "[CsvLogPath] " << link << " is a regular file, not replacing it" << std::endl;
    return;
  }
  const fs::path tmp = target.parent_path() / (".data_latest.csv.tmp" + std::to_string(::getpid()));
  fs::remove(tmp, ec);
  fs::create_symlink(target.filename(), tmp, ec);
  if (!ec) {
    fs::rename(tmp, link, ec);  // atomic replace of the old link
  }
  if (ec) {
    fs::remove(tmp, ec);
    std::cerr << "[CsvLogPath] could not update " << link << std::endl;
  }
}

}  // namespace unitree_lowlevel
