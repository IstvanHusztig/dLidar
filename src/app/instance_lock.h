#pragma once

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/file.h>
#include <unistd.h>

// Only one dLidar at a time (openspec single-pairing-button): every mode
// holds an exclusive flock on <output directory>/.dlidar.lock while it runs,
// so a second bin/dLidar (by hand next to the service) stops before it
// touches a leftover recording or the sensor. The kernel drops the lock when
// the process ends, also on a crash; the empty file stays (the scan list
// skips dot files). Before the pairing button became the only one, the
// record button's busy GPIO line was the guard.
class InstanceLock
{
public:
	enum class Result
	{
		Held,       // this process holds the lock
		Busy,       // another process holds it
		Unavailable // the file cannot be opened (no directory): not guarded
	};

	explicit InstanceLock(const std::string &directory)
		: path_(directory + (!directory.empty() && directory.back() == '/' ? "" : "/") + ".dlidar.lock")
	{
		fd_ = open(path_.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
		if (fd_ < 0)
		{
			result_ = Result::Unavailable;
			error_ = path_ + ": " + strerror(errno);
			return;
		}
		if (flock(fd_, LOCK_EX | LOCK_NB) == 0)
			result_ = Result::Held;
		else
		{
			result_ = errno == EWOULDBLOCK ? Result::Busy : Result::Unavailable;
			error_ = path_ + ": " + strerror(errno);
		}
	}
	InstanceLock(const InstanceLock &) = delete;
	InstanceLock &operator=(const InstanceLock &) = delete;
	~InstanceLock()
	{
		if (fd_ >= 0)
			close(fd_); // releases the lock
	}

	Result Get() const { return result_; }
	const std::string &Error() const { return error_; }

private:
	std::string path_;
	int fd_ = -1;
	Result result_ = Result::Unavailable;
	std::string error_;
};
