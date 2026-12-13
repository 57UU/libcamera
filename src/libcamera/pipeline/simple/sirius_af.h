/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include <memory>

#include <libcamera/base/object.h>
#include <libcamera/base/signal.h>
#include <libcamera/base/timer.h>
#include <libcamera/stream.h>

#include "sirius/autofocus.h"
#include "sirius/device.h"

namespace libcamera {

class SiriusAf : public Object
{
public:
	static std::unique_ptr<SiriusAf> create(const StreamConfiguration &input);
	~SiriusAf();

	void observe(uint32_t frame, uint64_t timestamp, std::span<const uint8_t> raw);
	bool settled(uint64_t timestamp) const { return !motor_.isRunning() && timestamp >= settled_; }
	int32_t observePhoto(uint32_t frame, uint64_t timestamp, std::span<const uint8_t> raw);
	void exposure(double sensitivity) { controller_.exposure(sensitivity); }
	Signal<uint32_t, int32_t, int32_t> result;

private:
	SiriusAf(const StreamConfiguration &input, unsigned int green, sirius::Device lens,
		 int far, int near, int position);
	void update(uint32_t frame, uint64_t timestamp, sirius::FocusSample sample);
	void advance();

	const Size size_;
	const unsigned int stride_, green_;
	sirius::Device lens_;
	const int initial_;
	int position_;
	sirius::Autofocus controller_;
	Timer motor_;
	uint64_t settled_ = 0;
	int32_t state_ = 0;
	bool disabled_ = false;
};

} /* namespace libcamera */
