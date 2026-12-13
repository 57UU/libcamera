/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once
#include "dma.h"

namespace sirius {

/* Create before starting any camera threads. The worker has no inherited
 * frame descriptors. One request and one response per private socketpair.
 */
class Worker
{
public:
	Worker();
	~Worker();
	Worker(const Worker &) = delete;
	Worker &operator=(const Worker &) = delete;
	Buffers exchange(Format format, std::span<const int> raw);
private:
	FD socket_;
	int pid_ = -1;
};

void dmaTest();
void batchTest();
void compareTest();
void colorTest();
void streamTest();
void compare(Format format, int raw, int output);
void capture(const std::string &mode, bool exportP010);

} /* namespace sirius */
