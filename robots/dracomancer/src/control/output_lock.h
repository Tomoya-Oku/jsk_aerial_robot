#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace dracomancer
{
class OutputLock
{
public:
  OutputLock(const std::vector<std::string>& topics, std::string master,
             const std::filesystem::path& directory);
  ~OutputLock();
  OutputLock(const OutputLock&) = delete;
  OutputLock& operator=(const OutputLock&) = delete;

private:
  void close() noexcept;
  std::vector<int> descriptors_;
};
}
