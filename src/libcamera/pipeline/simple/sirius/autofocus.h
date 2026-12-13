/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include <array>
#include <cstdint>
#include <span>

namespace sirius {

struct FocusSample {
	double contrast = 0;
	double light = 0;
};

FocusSample measureFocus(std::span<const uint8_t> raw, unsigned int width,
			 unsigned int height, unsigned int stride, unsigned int green);

/* The caller feeds only frames exposed after the lens has settled. All
 * positions are within the module's own calibrated V4L2 range.
 */
class Autofocus
{
public:
	enum class Phase { Warmup, Coarse, Fine, Track, Locked, Failed };

	Autofocus(int far, int near, int position);
	void exposure(double sensitivity);
	void update(FocusSample sample);
	int target() const { return target_; }
	Phase phase() const { return phase_; }

private:
	struct Probe {
		int position;
		double contrast;
	};

	void scan();
	void nextProbe(double score);
	void track(double score);
	void park(bool success);

	const int far_;
	const int near_;
	int target_;
	int origin_;
	Phase phase_ = Phase::Warmup;
	Probe best_{};
	double floor_ = 0;
	double reference_ = 0;
	double lastLight_ = 0;
	double exposure_ = 0;
	unsigned int aeDelay_ = 0;

	std::array<double, 3> scores_{};
	unsigned int count_ = 0;
	unsigned int age_ = 0;
	unsigned int changed_ = 0;
	unsigned int probe_ = 0;
	int direction_ = 1;
	int step_ = 0;
	int secondFine_ = 0;
	unsigned int dark_ = 0;
	unsigned int unsettled_ = 0;
};

} /* namespace sirius */
