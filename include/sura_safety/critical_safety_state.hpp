#pragma once

#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include <filesystem>

namespace sura_safety
{

// Active critical diagnostics shared with the mission status publisher.
class CriticalSafetyState
{
public:
  void configurePersistence(
    const std::filesystem::path & directory,
    const std::vector<std::string> & expected_sources);

  void set(const std::string & diagnostic, const std::string & reason)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reasons_[diagnostic] = reason;
  }

  void clear(const std::string & diagnostic)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latched_.count(diagnostic) == 0) {reasons_.erase(diagnostic);}
  }

  bool latch(const std::string & diagnostic, const std::string & reason);

  bool isLatched(const std::string & diagnostic) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latched_.count(diagnostic) != 0;
  }

  bool hasLatched() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return !latched_.empty();
  }

  bool reset(const std::string & diagnostic);

  std::optional<std::pair<std::string, std::string>> first() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (reasons_.empty()) {return std::nullopt;}
    return *reasons_.begin();
  }

private:
  std::filesystem::path markerPath(const std::string & diagnostic) const;
  bool writeMarker(const std::string & diagnostic) const;

  mutable std::mutex mutex_;
  std::map<std::string, std::string> reasons_;
  std::set<std::string> latched_;
  std::set<std::string> persisted_;
  std::filesystem::path persistence_directory_;
};

}  // namespace sura_safety
