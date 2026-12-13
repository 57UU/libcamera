/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include "dma.h"
#include <memory>

namespace sirius {

class PhotoGpu
{
public:
	PhotoGpu();
	~PhotoGpu();
	void correct(Format f, std::span<const int> frames, int raw, int limit,
		     std::span<const uint16_t> linear, std::span<const uint16_t> mesh,
		     std::span<const uint16_t> gamma);
	void convert(int p010, int rgba);
private:
	struct Impl;
	std::unique_ptr<Impl> gpu_;
};

} /* namespace sirius */
