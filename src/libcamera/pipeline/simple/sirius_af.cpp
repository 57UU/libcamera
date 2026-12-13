/* SPDX-License-Identifier: GPL-2.0-only */
#include "sirius_af.h"

#include <algorithm>
#include <chrono>
#include <fstream>

#include <libcamera/base/log.h>
#include <libcamera/control_ids.h>

#include "libcamera/internal/bayer_format.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(SiriusAf)

using namespace std::chrono_literals;
using Phase = sirius::Autofocus::Phase;

std::unique_ptr<SiriusAf> SiriusAf::create(const StreamConfiguration &input)
{
	const auto bayer = BayerFormat::fromPixelFormat(input.pixelFormat);
	if (bayer.packing != BayerFormat::Packing::CSI2 || bayer.bitDepth != 10 ||
	    bayer.order == BayerFormat::MONO)
		return nullptr;
	const unsigned int green = bayer.order == BayerFormat::RGGB || bayer.order == BayerFormat::BGGR;

	/* The 0x20 module uses a different actuator at the same address. */
	std::ifstream id(std::filesystem::path(sirius::Calibration) / "sirius-rear/nvmem",
			 std::ios::binary);
	if (id.seekg(9).get() != 0x23)
		return nullptr;

	try {
		sirius::Device lens("ak7374");
		if (!lens.fd.isValid())
			return nullptr;
		auto limits = lens.bounds(V4L2_CID_FOCUS_ABSOLUTE);
		int position = lens.get(V4L2_CID_FOCUS_ABSOLUTE);
		if (limits.minimum <= 0 || limits.maximum > 1023 || limits.maximum <= limits.minimum ||
		    position < limits.minimum || position > limits.maximum)
			return nullptr;
		LOG(SiriusAf, Info) << "Continuous AF, AK7374 " << limits.minimum << "-"
				    << limits.maximum << ", initial " << position;
		return std::unique_ptr<SiriusAf>(new SiriusAf(input, green, std::move(lens),
							      limits.minimum, limits.maximum, position));
	} catch (const std::exception &e) {
		LOG(SiriusAf, Warning) << "Cannot start autofocus: " << e.what();
		return nullptr;
	}
}

SiriusAf::SiriusAf(const StreamConfiguration &input, unsigned int green, sirius::Device lens,
		   int far, int near, int position)
	: size_(input.size), stride_(input.stride), green_(green), lens_(std::move(lens)),
	  initial_(position), position_(position), controller_(far, near, position)
{
	motor_.timeout.connect(this, &SiriusAf::advance);
}

SiriusAf::~SiriusAf()
{
	motor_.stop();
	if (position_ == initial_)
		return;
	try {
		lens_.set(V4L2_CID_FOCUS_ABSOLUTE, initial_);
	} catch (const std::exception &e) {
		LOG(SiriusAf, Warning) << "Cannot restore lens: " << e.what();
	}
}

/* Called on the software ISP thread while the RAW buffer is mapped and
 * synchronised. Only scalar measurements cross to the camera manager. */
void SiriusAf::observe(uint32_t frame, uint64_t timestamp, std::span<const uint8_t> raw)
{
	auto sample = sirius::measureFocus(raw, size_.width, size_.height, stride_, green_);
	invokeMethod(&SiriusAf::update, ConnectionTypeQueued, frame, timestamp, sample);
}

/* Photo already runs on the camera manager. Update before choosing a
 * burst so images from opposite sides of a lens move cannot be merged. */
int32_t SiriusAf::observePhoto(uint32_t frame, uint64_t timestamp, std::span<const uint8_t> raw)
{
	update(frame, timestamp, sirius::measureFocus(raw, size_.width, size_.height, stride_, green_));
	return state_;
}

void SiriusAf::advance()
{
	try {
		/* Start each step from the position accepted by V4L2, including
		 * when a diagnostic client has moved the lens since the last lock. */
		position_ = lens_.get(V4L2_CID_FOCUS_ABSOLUTE);
		int next = position_ + std::clamp(controller_.target() - position_, -16, 16);
		lens_.set(V4L2_CID_FOCUS_ABSOLUTE, next);
		position_ = next;
	} catch (const std::exception &e) {
		disabled_ = true;
		LOG(SiriusAf, Warning) << "Autofocus stopped: " << e.what();
		return;
	}

	if (position_ != controller_.target()) {
		motor_.start(2ms);
		return;
	}

	/* CAMSS timestamps end-of-frame with ktime_get_ns(). Ignore frames
	 * queued or integrating before the motor reached its new position. */
	auto deadline = std::chrono::steady_clock::now() + 60ms;
	settled_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
		deadline.time_since_epoch()).count();
}

void SiriusAf::update(uint32_t frame, uint64_t timestamp, sirius::FocusSample sample)
{
	const auto phase = controller_.phase();
	if (!disabled_ && settled(timestamp)) {
		controller_.update(sample);
		if (phase != controller_.phase() || controller_.target() != position_) {
			LOG(SiriusAf, Debug) << "frame=" << frame << " pos=" << position_
					     << " contrast=" << sample.contrast << " luma=" << sample.light
					     << " target=" << controller_.target();
		}
		if (position_ != controller_.target())
			advance();
	}

	state_ = controls::AfStateScanning;
	if (disabled_ || controller_.phase() == Phase::Failed)
		state_ = controls::AfStateFailed;
	else if (controller_.phase() == Phase::Locked && settled(timestamp))
		state_ = controls::AfStateFocused;
	result.emit(frame, state_, static_cast<int32_t>(sample.contrast * 10000));
}

} /* namespace libcamera */
