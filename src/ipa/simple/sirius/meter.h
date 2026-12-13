/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include "chromatix.h"

#include <span>

namespace sirius {

struct Exposure {
	int lines;
	double gain;
};

struct Patch {
	double red, green, blue;
};

struct Statistics {
	double luma = 0;
	double clipped = 0;
	std::array<Patch, 256> tiles;
};

Exposure splitExposure(const Profile &profile, double sensitivity, double lineNs,
		       int minimum, int maximum);
Statistics measure(const uint8_t *data, unsigned int width, unsigned int height,
		   unsigned int pitch, bool grbg, const Profile &profile, double black);
White estimateWhite(const Profile &profile, std::span<const Patch> tiles, size_t &matches);
double gainFactor(double target, double luma, double clipped);

} /* namespace sirius */
