/* SPDX-License-Identifier: GPL-2.0-only */
#include "dma.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <system_error>

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/sirius_bps.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace sirius {

using Clock = std::chrono::steady_clock;
using namespace std::chrono;

void check(bool ok, const char *message)
{
	if (!ok)
		throw std::runtime_error(message);
}

void systemError(const std::string &op)
{
	throw std::system_error(errno, std::generic_category(), op);
}

bool Format::valid(size_t count) const
{
	if (!count || count > SIRIUS_BPS_MAX_FDS)
		return false;
	if (!((width == 640 && height == 480) || (width == 2016 && height == 1512) ||
	      (count == 1 && ((width == 4032 && height == 3024) ||
			      (width == 2592 && (height == 1944 || height == 1940)) ||
			      (width == 5184 && height == 3880)))))
		return false;
	return pitch == ((width * 5 / 4 + 15) & ~15U) || pitch == ((width * 5 / 4 + 63) & ~63U);
}

FD heap(size_t bytes)
{
	FD file(open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC));
	if (!file.isValid())
		systemError("open system heap");
	dma_heap_allocation_data data{};
	data.len = bytes;
	data.fd_flags = O_RDWR | O_CLOEXEC;
	if (ioctl(file.get(), DMA_HEAP_IOCTL_ALLOC, &data))
		systemError("DMA_HEAP_IOCTL_ALLOC");
	return FD(data.fd);
}

Mapping::Mapping(int fd, size_t bytes, Access access)
	: fd_(fd), size_(bytes), access_(access)
{
	ptr_ = mmap(nullptr, size_, PROT_READ | (access == Read ? 0 : PROT_WRITE), MAP_SHARED, fd_, 0);
	if (ptr_ == MAP_FAILED)
		systemError("mmap DMA-BUF");
	dma_buf_sync sync{ DMA_BUF_SYNC_START | uint64_t(access) };
	while (ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync)) {
		if (errno == EINTR || errno == EAGAIN)
			continue;
		int err = errno;
		munmap(ptr_, size_);
		throw std::system_error(err, std::generic_category(), "DMA_BUF_SYNC_START");
	}
}

Mapping::~Mapping()
{
	dma_buf_sync sync{ DMA_BUF_SYNC_END | uint64_t(access_) };
	while (ioctl(fd_, DMA_BUF_IOCTL_SYNC, &sync)) {
		if (errno == EINTR || errno == EAGAIN)
			continue;
		std::cerr << "DMA_BUF_SYNC_END: " << std::strerror(errno) << '\n';
		break;
	}
	munmap(ptr_, size_);
}

int64_t job(unsigned long command, void *data)
{
	FD file(open("/dev/sirius-bps", O_RDWR | O_CLOEXEC));
	if (!file.isValid())
		systemError("open BPS");
	auto start = Clock::now();
	if (ioctl(file.get(), command, data))
		systemError("BPS ioctl");
	return duration_cast<microseconds>(Clock::now() - start).count();
}

static void matrix(sirius_bps_color &params, const Values &ccm)
{
	check(ccm.size() == 9, "bad CCM");
	for (size_t i = 0; i < 9; ++i)
		params.rgb_q10[i] = std::lround(ccm[i] * 1024);
}

int64_t BpsStream::process(Format f, int raw, int output, const Values &ccm)
{
	sirius_bps_color params{};
	auto &req = params.buffers;
	req.width = f.width;
	req.height = f.height;
	req.raw_stride = f.pitch;
	req.count = 1;
	req.raw_fd[0] = raw;
	req.p010_fd[0] = output;
	matrix(params, ccm);
	if (!legacy_) {
		bool first = !fd_.isValid();
		if (first) {
			fd_ = FD(open("/dev/sirius-bps", O_RDWR | O_CLOEXEC));
			if (!fd_.isValid())
				systemError("open BPS stream");
		}
		auto start = Clock::now();
		if (!ioctl(fd_.get(), SIRIUS_BPS_STREAM_COLOR, &params))
			return duration_cast<microseconds>(Clock::now() - start).count();
		int err = errno;
		close();
		/* Previous kernels reject unknown ioctls before decoding them. */
		if (!first || (err != ENOTTY && err != EPERM))
			throw std::system_error(err, std::generic_category(), "streaming BPS");
		legacy_ = true;
	}
	return job(SIRIUS_BPS_COLOR, &params);
}

int64_t submit(Format format, std::span<const int> raw, std::span<const int> output,
	       const Values *ccm)
{
	check(raw.size() == output.size() && !raw.empty() && raw.size() <= SIRIUS_BPS_MAX_FDS,
	      "bad DMA batch");
	sirius_bps_color params{};
	auto &req = params.buffers;
	req.width = format.width;
	req.height = format.height;
	req.raw_stride = format.pitch;
	req.count = raw.size();
	std::copy(raw.begin(), raw.end(), req.raw_fd);
	std::copy(output.begin(), output.end(), req.p010_fd);
	if (ccm)
		matrix(params, *ccm);
	return job(ccm ? SIRIUS_BPS_COLOR : SIRIUS_BPS_DMABUF, &params);
}

} /* namespace sirius */
