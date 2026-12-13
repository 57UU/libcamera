/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <libcamera/base/unique_fd.h>

#include "chromatix.h"

namespace sirius {

using FD = libcamera::UniqueFD;
using Buffers = std::vector<FD>;

struct Format {
	unsigned int width;
	unsigned int height;
	unsigned int pitch;
	bool grbg() const { return width == 2592 || width == 5184; }
	unsigned int pixels() const { return width * height; }
	unsigned int rawBytes() const { return pitch * height; }
	unsigned int outputBytes() const { return 3 * pixels(); }
	bool valid(size_t count) const;
};

void check(bool ok, const char *message);
void systemError(const std::string &op);
FD heap(size_t bytes);

class Mapping
{
public:
	enum Access { Read = 1, Write = 2, Both = 3 };
	Mapping(int fd, size_t bytes, Access access);
	~Mapping();
	Mapping(const Mapping &) = delete;
	Mapping &operator=(const Mapping &) = delete;
	uint8_t *data() const { return static_cast<uint8_t *>(ptr_); }
	uint16_t *words() const { return static_cast<uint16_t *>(ptr_); }
private:
	int fd_;
	size_t size_;
	Access access_;
	void *ptr_;
};

int64_t job(unsigned long command, void *data);
int64_t submit(Format format, std::span<const int> raw, std::span<const int> output,
	       const Values *ccm = nullptr);

/* Opened lazily on the first Photo conversion. Closing this descriptor
 * ends the firmware session independently of other cameras. */
class BpsStream
{
public:
	int64_t process(Format format, int raw, int output, const Values &ccm);
	void close() { fd_.reset(); }

private:
	FD fd_;
	bool legacy_ = false;
};

} /* namespace sirius */
