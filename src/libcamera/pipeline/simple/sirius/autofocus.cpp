/* SPDX-License-Identifier: GPL-2.0-only */
#include "autofocus.h"

#include <algorithm>
#include <cmath>

namespace sirius {

/* Sample the high bytes of like-coloured green sites in packed RAW10. Each
 * cell sums four sites. The diagonal residual estimates the noise power of
 * that sum. The two differences contain four cells' worth of noise.
 */
FocusSample measureFocus(std::span<const uint8_t> raw, unsigned int width,
			 unsigned int height, unsigned int stride, unsigned int green)
{
	if (width < 64 || height < 64 || width % 4 || green > 1 ||
	    stride < width / 4 * 5 || raw.size() < size_t(height) * stride)
		return {};

	const unsigned int step = std::max(8U, (width / 144) & ~3U);
	const int row = 2 * stride;
	auto cell = [row](const uint8_t *p) {
		return p[0] + p[2] + p[row] + p[row + 2];
	};

	double energy = 0, noise = 0, signal = 0, light = 0;
	unsigned int samples = 0;
	for (unsigned int y = (height / 4) & ~1U; y < height * 3 / 4; y += step) {
		for (unsigned int x = (width / 4) & ~3U; x < width * 3 / 4; x += step) {
			const uint8_t *p = raw.data() + y * stride + x / 4 * 5 + green;
			const int luma = cell(p) - 4 * 16;
			if (luma < 12 || luma > 900)
				continue;
			int dx = cell(p - 5) - cell(p + 5);
			int dy = cell(p - 2 * row) - cell(p + 2 * row);
			int residual = p[0] - p[2] - p[row] + p[row + 2];
			energy += dx * dx + dy * dy;
			noise += residual * residual;
			signal += luma * luma;
			light += luma;
			++samples;
		}
	}

	if (samples < 32)
		return {};
	return { std::max(0.0, energy - 4 * noise) / signal, light / (4 * samples) };
}

namespace {

constexpr unsigned int coarseSteps = 5;
constexpr double minContrast = 0.002;

} /* namespace */

Autofocus::Autofocus(int far, int near, int position)
	: far_(far), near_(near), target_(position), origin_(position)
{
}

void Autofocus::exposure(double sensitivity)
{
	/* AE runs every fourth frame. Comparing only adjacent RAW means
	 * can mistake the three intervening frames for a stable exposure.
	 */
	if (sensitivity > 0) {
		if (std::abs(sensitivity - exposure_) > exposure_ * 0.08)
			aeDelay_ = 7;
		exposure_ = sensitivity;
	}
}

void Autofocus::scan()
{
	origin_ = target_;
	phase_ = Phase::Coarse;
	direction_ = target_ - far_ <= near_ - target_ ? 1 : -1;
	target_ = direction_ > 0 ? far_ : near_;
	probe_ = count_ = unsettled_ = 0;
	best_ = { origin_, 0 };
	floor_ = 1e10;
}

void Autofocus::park(bool success)
{
	phase_ = success ? Phase::Locked : Phase::Failed;
	target_ = success ? best_.position : origin_;
	reference_ = best_.contrast;
	age_ = changed_ = count_ = 0;
}

void Autofocus::nextProbe(double score)
{
	if (score > best_.contrast)
		best_ = { target_, score };
	floor_ = std::min(floor_, score);

	if (phase_ == Phase::Coarse) {
		if (++probe_ <= coarseSteps) {
			int offset = (near_ - far_) * probe_ / coarseSteps;
			target_ = direction_ > 0 ? far_ + offset : near_ - offset;
			return;
		}
		if (best_.contrast < minContrast || best_.contrast < floor_ * 1.10) {
			park(false);
			return;
		}

		/* Refine on both sides of the best coarse sample. Start from
		 * the nearer side and skip probes beyond the calibrated stops.
		 */
		phase_ = Phase::Fine;
		probe_ = 0;
		step_ = std::max(1, (near_ - far_) / int(3 * coarseSteps));
		const int centre = best_.position;
		secondFine_ = std::clamp(centre - direction_ * step_, far_, near_);
		target_ = std::clamp(centre + direction_ * step_, far_, near_);
		if (target_ != centre)
			return;
	}

	if (!probe_ && secondFine_ != target_ && secondFine_ != best_.position) {
		++probe_;
		target_ = secondFine_;
		return;
	}
	park(true);
}

void Autofocus::track(double score)
{
	if (score > best_.contrast * 1.04) {
		best_ = { target_, score };
	} else {
		direction_ = -direction_;
		step_ /= 2;
	}
	int next = std::clamp(best_.position + step_ * direction_, far_, near_);
	if (++probe_ >= 6 || step_ < 7 || next == best_.position) {
		park(true);
		return;
	}
	target_ = next;
}

void Autofocus::update(FocusSample sample)
{
	bool stable = lastLight_ > 0 && std::abs(sample.light - lastLight_) < lastLight_ * 0.20;
	lastLight_ = sample.light;
	double score = sample.contrast;
	++age_;
	if (aeDelay_) {
		--aeDelay_;
		if (phase_ != Phase::Warmup || age_ < 72)
			stable = false;
	}

	/* Ignore short occlusions. In darkness leave the lens where it is
	 * (or return to the start of an interrupted scan) and wait for light.
	 */
	if (!sample.light) {
		changed_ = count_ = 0;
		if (++dark_ == 12) {
			if (phase_ == Phase::Locked || phase_ == Phase::Track)
				origin_ = best_.position;
			best_.contrast = 0;
			park(false);
		}
		return;
	}
	dark_ = 0;

	if (phase_ == Phase::Warmup || phase_ == Phase::Failed) {
		/* Do not sweep a featureless wall over and over. A failed scan
		 * needs a change in the scene, not just another timer expiry. */
		if (stable && score >= minContrast &&
		    (phase_ == Phase::Warmup || std::abs(score - reference_) > reference_ * 0.35))
			++changed_;
		else
			changed_ = 0;
		if (phase_ == Phase::Warmup && age_ >= 80 && !changed_)
			park(false);
		else if (age_ >= (phase_ == Phase::Warmup ? 12U : 18U) && changed_ >= 4)
			scan();
		return;
	}

	if (phase_ == Phase::Locked) {
		if (age_ <= 10) {
			if (stable && score >= minContrast)
				reference_ += (score - reference_) * 0.2;
			return;
		}

		/* Require several consistent observations. A small change needs
		 * a local adjustment; major defocus needs a fresh bracket.
		 */
		if (!stable || (score >= reference_ * 0.90 && score <= reference_ * 1.6)) {
			changed_ = 0;
			/* Follow a rising score faster than a falling one. Otherwise
			 * a slowly approaching subject can drift out of focus. */
			if (stable)
				reference_ += (score - reference_) * (score > reference_ ? 0.035 : 0.003);
			return;
		}
		if (++changed_ < 5)
			return;
		if (score < reference_ * 0.35) {
			scan();
			return;
		}

		phase_ = Phase::Track;
		probe_ = count_ = unsettled_ = 0;
		best_ = { target_, score };
		step_ = std::max(1, (near_ - far_) / 14);
		direction_ = target_ + step_ > near_ ? -1 : 1;
		target_ = std::clamp(target_ + direction_ * step_, far_, near_);
		return;
	}

	/* Allow AE to settle after a step, but bound the extra wait. */
	if (!stable && unsettled_ < 3) {
		++unsettled_;
		count_ = 0;
		return;
	}
	/* A median suppresses individual blurred or noisy frames. */
	scores_[count_++] = score;
	if (count_ < scores_.size())
		return;
	count_ = unsettled_ = 0;
	std::sort(scores_.begin(), scores_.end());
	if (phase_ == Phase::Track)
		track(scores_[1]);
	else
		nextProbe(scores_[1]);
}

} /* namespace sirius */
