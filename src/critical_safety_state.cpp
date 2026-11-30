#include "sura_safety/critical_safety_state.hpp"

#include <cctype>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace sura_safety
{

std::filesystem::path CriticalSafetyState::markerPath(const std::string & diagnostic) const
{
  std::string filename;
  for (unsigned char c : diagnostic) {
    filename.push_back(std::isalnum(c) ? static_cast<char>(c) : '_');
  }
  return persistence_directory_ / (filename + ".latch");
}

void CriticalSafetyState::configurePersistence(
  const std::filesystem::path & directory,
  const std::vector<std::string> & expected_sources)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::filesystem::create_directories(directory);
  persistence_directory_ = directory;
  for (const auto & source : expected_sources) {
    if (std::filesystem::exists(markerPath(source))) {
      latched_.insert(source);
      persisted_.insert(source);
      reasons_[source] = "Latched safety fault awaiting manual reset: " + source;
    }
  }
}

bool CriticalSafetyState::writeMarker(const std::string & diagnostic) const
{
  try {
    const auto marker = markerPath(diagnostic);
    const auto temporary = marker.string() + ".tmp." + std::to_string(getpid());
    {
      std::ofstream output(temporary, std::ios::trunc);
      output << diagnostic << '\n';
      output.flush();
      if (!output) {throw std::runtime_error("Could not write fault marker");}
    }
    std::filesystem::rename(temporary, marker);
    return true;
  } catch (const std::exception & error) {
    std::cerr << "[sura_safety] Could not persist latched fault '" << diagnostic <<
      "': " << error.what() << std::endl;
    return false;
  }
}

bool CriticalSafetyState::latch(const std::string & diagnostic, const std::string & reason)
{
  std::lock_guard<std::mutex> lock(mutex_);
  reasons_[diagnostic] = reason;
  const bool newly_latched = latched_.insert(diagnostic).second;
  if (!persistence_directory_.empty() && persisted_.count(diagnostic) == 0 &&
    writeMarker(diagnostic))
  {
    persisted_.insert(diagnostic);
  }
  return newly_latched;
}

bool CriticalSafetyState::reset(const std::string & diagnostic)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (latched_.count(diagnostic) == 0) {return false;}
  if (!persistence_directory_.empty()) {
    std::error_code error;
    std::filesystem::remove(markerPath(diagnostic), error);
    if (error) {
      std::cerr << "[sura_safety] Could not remove latched fault '" << diagnostic <<
        "': " << error.message() << std::endl;
      return false;
    }
  }
  latched_.erase(diagnostic);
  persisted_.erase(diagnostic);
  reasons_.erase(diagnostic);
  return true;
}

}  // namespace sura_safety
