/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once
#include "dma.h"
#ifdef HAVE_SIRIUS_VULKAN
#include "gpu.h"
#endif
#include <optional>

namespace sirius {

struct Shot {
	Settings settings;
	White white;
	double gain;
	double lift;
	int exposureUs = 0;
};

void verifyCurves(const std::filesystem::path &vendor, bool test);
struct Image {
	FD fd;
	int64_t usec;
	double before, after;
};

Image render(Format f, std::span<const int> frames, const Shot &shot);

/* One per Photo stream. The sensor mode is fixed until stop. */
class PhotoRenderer
{
public:
	int64_t render(Format f, std::span<const int> frames, const Shot &shot,
		       std::span<uint8_t> rgba);
#ifdef HAVE_SIRIUS_VULKAN
	std::optional<int64_t> renderGpu(Format f, std::span<const int> frames, const Shot &shot, int output);
#endif
private:
	void allocate(Format f);
#ifdef HAVE_SIRIUS_VULKAN
	std::unique_ptr<PhotoGpu> gpu_;
	bool cpuOnly_ = false;
#endif
	FD raw_, linear_;
	BpsStream stream_;
	std::vector<uint16_t> columns_;
};

} /* namespace sirius */

extern "C" void p010_to_rgb(const uint16_t *src, int width, int height, uint8_t *out,
			    int w, int h, int stride, int bytes, int red_first, int rotate180);
