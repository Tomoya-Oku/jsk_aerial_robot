#include "output_lock.h"

#include <openssl/sha.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace dracomancer
{
OutputLock::OutputLock(const std::vector<std::string>& topics, std::string master,
                       const std::filesystem::path& directory)
{
  master.erase(master.find_last_not_of('/') + 1);
  const std::set<std::string> unique(topics.begin(), topics.end());
  descriptors_.reserve(unique.size());
  try
  {
    for (const auto& topic : unique)
    {
      // Use the same lock identity for the native driver and Python haptics.
      const std::string key = master + '\n' + topic;
      unsigned char hash[SHA256_DIGEST_LENGTH];
      SHA256(reinterpret_cast<const unsigned char*>(key.data()), key.size(), hash);
      std::ostringstream filename;
      filename << "dracomancer-" << std::hex << std::setfill('0');
      for (unsigned char byte : hash)
        filename << std::setw(2) << static_cast<unsigned int>(byte);
      filename << ".lock";
      const int fd = ::open((directory / filename.str()).c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
      if (fd >= 0)
        descriptors_.push_back(fd);
      if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("Haptic output already owned or unavailable: " + topic);
    }
  }
  catch (...)
  {
    close();
    throw;
  }
}

OutputLock::~OutputLock() { close(); }

void OutputLock::close() noexcept
{
  // Never unlink a lock file. Another process may already hold that inode.
  for (int fd : descriptors_)
    ::close(fd);
  descriptors_.clear();
}
}
