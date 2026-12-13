/* SPDX-License-Identifier: GPL-2.0-only */
#include "sirius_still.h"
#include "sirius_af.h"

#include "device.h"
#include "meter.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include <libcamera/base/log.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <libcamera/request.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <optional>
#include <utility>

namespace libcamera {

LOG_DECLARE_CATEGORY(SimplePipeline)

using namespace std::chrono_literals;
using namespace ::sirius;

namespace {

struct Lens : Device {
	int initialFocus;

	Lens()
		: Device("ak7374"), initialFocus(fd.isValid() ? get(V4L2_CID_FOCUS_ABSOLUTE) : 0)
	{
	}

	~Lens()
	{
		if (fd.isValid()) {
			try {
				move(initialFocus);
			} catch (const std::exception &e) {
				LOG(SimplePipeline, Warning) << e.what() << '\n';
			}
		}
	}
};

/* Correlate green gradients across two pairs of frames to reject noise. */
bool focus(SiriusStill &session, Device &lens, Format f)
{
	const auto limits = lens.bounds(V4L2_CID_FOCUS_ABSOLUTE);
	int far = limits.minimum, near = limits.maximum;
	check(far > 0 && far < near && near <= 1023, "No calibrated focus range");
	using Samples = std::vector<std::array<int, 3>>;
	auto gradients = [f](const uint8_t *data) {
		Samples samples;
		int dy = 4 * f.pitch;
		for (unsigned int y = (f.height / 4) & ~1U; y < 3 * f.height / 4; y += 24) {
			for (unsigned int x = f.width / 4; x < 3 * f.width / 4; x += 24) {
				auto p = data + y * f.pitch + x / 4 * 5 + 1;
				samples.push_back({ p[-5] + p[-10] - p[5] - p[10], p[-dy] - p[dy], p[0] - 16 });
			}
		}
		return samples;
	};
	double peak = 0, lowest = 1e10;
	int best = far;
	for (int step = 0; step <= 6; ++step) {
		int pos = far + std::nearbyint((near - far) * step / 6.0);
		lens.move(pos);
		std::array<Samples, 4> frames;
		for (size_t i = 0; i < frames.size(); ++i)
			frames[i] = session.sample(i ? 0 : 5, gradients);
		double energy = 0, signal = 0, noise = 0;
		for (size_t i = 0; i < frames.front().size(); ++i) {
			int light = 0;
			for (auto &g : frames)
				light += g[i][2];
			if (light <= 16 || light >= 900)
				continue;
			signal += light * light;
			for (int j : { 0, 1 }) {
				int a = frames[0][i][j] + frames[1][i][j];
				int b = frames[2][i][j] + frames[3][i][j];
				energy += a * b;
				noise += (a - b) * (a - b);
			}
		}
		double score = signal && energy > noise * 0.15 ? energy / signal : 0;
		if (score > peak) {
			peak = score;
			best = pos;
		}
		lowest = std::min(lowest, score);
	}
	bool reliable = peak > 1.1 * lowest;
	lens.move(reliable ? best : far);
	LOG(SimplePipeline, Info) << "focus=" << (reliable ? best : far) << " range=" << far << '-' << near
		  << " method=" << (reliable ? "contrast" : "infinity-fallback") << " contrast=" << peak;
	return reliable;
}

/* Both single shots and continuous Photo use the same exposure table,
 * metering, white balance and shadow lift. A change invalidates all RAWs
 * captured at the previous setting. */
class Meter
{
public:
	Meter(Device &sensor, Format f, const Profile &profile)
		: sensor_(sensor), f_(f), profile_(profile), sony_(!f.grbg())
	{
		auto exposure = sensor.bounds(V4L2_CID_EXPOSURE);
		defaultBlank_ = blank_ = sensor.get(V4L2_CID_VBLANK);
		margin_ = int(f.height) + blank_ - exposure.maximum;
		line_ = sensor.lineTime(f.width);
		double limit = 0;
		for (const auto &k : profile.knees)
			limit = std::max(limit, k.timeNs);
		auto vblank = sensor.bounds(V4L2_CID_VBLANK);
		minLines_ = exposure.minimum;
		maxLines_ = std::min(int(f.height) + vblank.maximum - margin_,
				     int(std::nearbyint(std::min(limit, 80e6) / line_)));
		check(maxLines_ >= minLines_, "Invalid exposure range");
		if (sony_)
			sensor_.set(V4L2_CID_DIGITAL_GAIN, 256);
		lines_ = sensor_.get(V4L2_CID_EXPOSURE);
		code_ = sensor_.get(V4L2_CID_ANALOGUE_GAIN);
	}

	std::optional<Shot> evaluate(const uint8_t *raw, int attempt, int limit, bool diagnostic)
	{
		const auto &p = profile_;
		double gain = sony_ ? 512.0 / (512 - code_) : code_ / 32.0;
		double sensitivity = lines_ * line_ * gain;
		double level = p.index(sensitivity);
		double target = p.target(level);
		double black = p.settings(level, p.initial.kelvin, gain).black;
		auto stats = measure(raw, f_.width, f_.height, f_.pitch, f_.grbg(), p, black);
		double factor = gainFactor(target, stats.luma, stats.clipped);
		auto next = splitExposure(p, sensitivity * factor, line_, minLines_, maxLines_);
		int nextCode = std::nearbyint(sony_ ? 512 - 512 / next.gain : next.gain * 32);
		if (attempt < limit && (next.lines != lines_ || nextCode != code_) &&
		    (factor < 0.9 || factor > 1.1)) {
			/* Grow the frame before lengthening exposure. On returning
			 * to a bright scene shorten the exposure first. */
			int nextBlank = std::max(defaultBlank_, next.lines + margin_ - int(f_.height));
			if (nextBlank > blank_)
				sensor_.set(V4L2_CID_VBLANK, nextBlank);
			sensor_.set(V4L2_CID_EXPOSURE, next.lines);
			if (nextBlank < blank_)
				sensor_.set(V4L2_CID_VBLANK, nextBlank);
			sensor_.set(V4L2_CID_ANALOGUE_GAIN, nextCode);
			blank_ = nextBlank;
			code_ = nextCode;
			lines_ = next.lines;
			return std::nullopt;
		}

		size_t matches;
		White white = estimateWhite(p, stats.tiles, matches);
		double lift = 1;
		if (gain >= 15.9 && stats.luma >= 8 && stats.luma < target && stats.clipped < 0.02)
			lift = std::max(1.0, std::min({ 4.0, target / stats.luma, p.knees.back().gain / gain }));
		if (diagnostic)
			LOG(SimplePipeline, Info) << "AE steps=" << attempt << " exposure_us=" << lines_ * line_ / 1000 << " gain=" << gain
				<< " lift=" << lift << " luma=" << stats.luma << "/" << target << " clipped=" << stats.clipped
				<< " index=" << level << " CCT=" << white.kelvin << "K neutral_tiles=" << matches
				<< " WB=" << white.red << ",1," << white.blue;
		return Shot{ p.settings(p.index(sensitivity * lift), white.kelvin, gain),
			     white, gain, lift, int(std::lround(lines_ * line_ / 1000)) };
	}

private:
	Device &sensor_;
	const Format f_;
	const Profile &profile_;
	bool sony_;
	int defaultBlank_, blank_, margin_, minLines_, maxLines_, lines_, code_;
	double line_;
};

} /* namespace */

struct SiriusStill::Live {
	static constexpr auto rawDeadline = 1s;

	SiriusAf *af = nullptr;
	std::span<const std::unique_ptr<FrameBuffer>> buffers;
	Timer rawTimeout;
	Timer watchdog;
	PhotoRenderer renderer;
	std::optional<Device> sensor;
	std::optional<Meter> meter;
	FrameBuffer *pending = nullptr;
	unsigned int skip = 3;
	int attempts = 0;
	std::optional<Shot> ready;
	std::optional<int32_t> afState;
	std::deque<FrameBuffer *> history;
};

SiriusStill::SiriusStill(V4L2VideoDevice *video, const std::string &model,
			 Format input, const StreamConfiguration &output,
			 std::span<const std::unique_ptr<FrameBuffer>> photoBuffers, SiriusAf *af)
	: video_(video), model_(model), input_(input), output_(output)
{
	if (!photoBuffers.empty()) {
		held_.reserve(3);
		live_ = std::make_unique<Live>();
		live_->af = af;
		live_->buffers = photoBuffers;
		live_->rawTimeout.timeout.connect(this, &SiriusStill::restartCapture);
		live_->watchdog.timeout.connect(this, &SiriusStill::failLive);
	}
	video_->bufferReady.connect(this, &SiriusStill::bufferReady);
}

SiriusStill::~SiriusStill()
{
	{
		std::lock_guard lock(mutex_);
		stopping_ = true;
	}
	ready_.notify_one();
	if (worker_.joinable())
		worker_.join();
	/* Object disconnects the video notifier and removes any queued calls
	 * before the pipeline streams off and frees the internal buffers.
	 */
}

/* Keep the most recent compatible triplet while the previous triplet
 * is being rendered. Only the manager touches history and sensor controls.
 * The worker owns a separate, immutable triplet until finish(). */
void SiriusStill::clearHistory()
{
	for (auto *old : live_->history)
		queue(old);
	live_->history.clear();
	live_->ready.reset();
}

/* CAMSS can stop returning RAW frames even with buffers still queued.
 * Only restart while waiting for a burst, when the worker owns no buffers.
 * Keep the request and its original deadline. The one-shot RAW timer stays
 * disarmed until the next request, even if the restart fails.
 */
void SiriusStill::restartCapture()
{
	auto &live = *live_;
	ASSERT(live.pending && !worker_.joinable() && held_.empty());
	LOG(SimplePipeline, Warning) << "Sirius Photo: no RAW frames for "
				     << Live::rawDeadline.count() << " s, restarting capture";
	if (video_->streamOff() < 0)
		return;

	/* STREAMOFF returned the queued buffers. Drop the partial burst and
	 * requeue the entire pool once, including any frames in history. */
	live.history.clear();
	live.ready.reset();
	live.afState.reset();
	live.attempts = 0;
	live.skip = 3;
	for (const auto &buffer : live.buffers) {
		if (video_->queueBuffer(buffer.get()) < 0) {
			video_->streamOff();
			return;
		}
	}
	if (video_->streamOn() < 0)
		video_->streamOff();
}

void SiriusStill::failLive()
{
	live_->rawTimeout.stop();
	clearHistory();
	live_->meter.reset();
	live_->attempts = 0;
	live_->skip = 3;
	if (live_->pending) {
		auto *output = std::exchange(live_->pending, nullptr);
		live_->watchdog.stop();
		LOG(SimplePipeline, Error) << "Photo did not receive a valid RAW burst";
		invokeMethod(&SiriusStill::finish, ConnectionTypeQueued, output);
	}
}

void SiriusStill::liveFrame(FrameBuffer *raw)
{
	auto &live = *live_;
	auto *af = live.af;
	const auto &md = raw->metadata();
	auto &history = live.history;
	if (!live.pending && !worker_.joinable()) {
		clearHistory();
		queue(raw);
		return;
	}

	if (md.status != FrameMetadata::FrameSuccess || md.planes().size() != 1 ||
	    md.planes()[0].bytesused < input_.rawBytes() || raw->planes().size() != 1 ||
	    raw->planes()[0].offset || raw->planes()[0].length < input_.rawBytes()) {
		clearHistory();
		queue(raw);
		return;
	}

	if (!live.meter) {
		if (!profile_)
			profile_.emplace(Profile::camera(model_, Vendor, Calibration));
		live.sensor.emplace(model_);
		check(live.sensor->fd.isValid(), "Missing sensor node");
		live.meter.emplace(*live.sensor, input_, *profile_);
		LOG(SimplePipeline, Info) << "Sirius Photo " << profile_->name
					  << " calibration=" << profile_->calibration;
	}

	if (live.skip || (af && !af->settled(md.timestamp))) {
		if (live.skip)
			--live.skip;
		clearHistory();
		queue(raw);
		return;
	}
	if (!history.empty() &&
	    (md.sequence != history.back()->metadata().sequence + 1 ||
	     (af && !af->settled(history.front()->metadata().timestamp))))
		clearHistory();

	std::optional<Shot> shot;
	std::optional<int32_t> afState;
	/* While rendering, keep tracking exposure in the background. Limit
	 * changes between outputs so fluctuating light cannot starve the app.
	 */
	if (live.ready) {
		/* No available output yet. Slide forward without building a
		 * backlog of frames that will already be old at delivery. */
		queue(history.front());
		history.pop_front();
		live.ready.reset();
	}
	const bool measureNow = history.size() == 2;
	if (measureNow || af) {
		Mapping map(raw->planes()[0].fd.get(), input_.rawBytes(), Mapping::Read);
		if (measureNow) {
			shot = live.meter->evaluate(map.data(), live.attempts + 1, 4, false);
			if (shot && af)
				af->exposure(shot->gain * shot->exposureUs);
		}
		if (af)
			afState = af->observePhoto(md.sequence, md.timestamp,
						  { map.data(), input_.rawBytes() });
	}

	if (measureNow && !shot) {
		/* A sensor update takes effect several frames later. */
		++live.attempts;
		live.skip = 3;
		clearHistory();
		queue(raw);
		return;
	}

	history.push_back(raw);
	if (shot) {
		live.ready = std::move(shot);
		live.afState = afState;
		if (live.pending)
			launchReady();
	}
}

void SiriusStill::launchReady()
{
	auto &live = *live_;
	ASSERT(live.pending && live.ready && live.history.size() == 3 && !worker_.joinable());
	live.rawTimeout.stop();
	live.watchdog.stop();
	live.attempts = 0;
	held_.assign(live.history.begin(), live.history.end());
	live.history.clear();
	launch(std::exchange(live.pending, nullptr), std::exchange(live.ready, std::nullopt),
	       live.afState);
}

void SiriusStill::bufferReady(FrameBuffer *raw)
{
	if (live_) {
		/* streamOff() synchronously returns every queued RAW buffer. */
		if (raw->metadata().status == FrameMetadata::FrameCancelled)
			return;
		if (live_->rawTimeout.isRunning())
			live_->rawTimeout.start(Live::rawDeadline);
		try {
			liveFrame(raw);
		} catch (const std::exception &e) {
			LOG(SimplePipeline, Error) << e.what();
			queue(raw);
			failLive();
		}
		return;
	}
	{
		std::lock_guard lock(mutex_);
		if (accepting_) {
			frames_.push_back(raw);
			ready_.notify_one();
			return;
		}
	}
	queue(raw);
}

void SiriusStill::queue(FrameBuffer *raw)
{
	if (video_->queueBuffer(raw) < 0)
		LOG(SimplePipeline, Error) << "Cannot requeue Sirius RAW buffer";
}

FrameBuffer *SiriusStill::take()
{
	std::unique_lock lock(mutex_);
	check(ready_.wait_for(lock, 3s, [&] { return stopping_ || !frames_.empty(); }),
	      "Sirius capture timeout");
	check(!stopping_, "Sirius capture cancelled");
	auto *raw = frames_.front();
	frames_.pop_front();
	held_.push_back(raw);
	const auto &md = raw->metadata();
	check(md.status == FrameMetadata::FrameSuccess && md.planes().size() == 1 &&
	      md.planes()[0].bytesused >= input_.rawBytes() &&
	      raw->planes().size() == 1 && !raw->planes()[0].offset &&
	      raw->planes()[0].length >= input_.rawBytes(), "Incomplete Sirius RAW10");
	return raw;
}

void SiriusStill::recycle(FrameBuffer *raw)
{
	ASSERT(held_.back() == raw);
	held_.pop_back();
	invokeMethod(&SiriusStill::queue, ConnectionTypeQueued, raw);
}

void SiriusStill::discard(unsigned int count)
{
	for (unsigned int i = 0; i < count; ++i)
		recycle(take());
}

void SiriusStill::capture(FrameBuffer *output)
{
	auto &metadata = output->_d()->metadata();
	metadata.status = FrameMetadata::FrameError;
	metadata.timestamp = 0;
	for (auto &plane : metadata.planes())
		plane.bytesused = 0;
	if (live_) {
		live_->pending = output;
		if (live_->ready) {
			launchReady();
		} else {
			live_->rawTimeout.start(Live::rawDeadline);
			live_->watchdog.start(4s);
		}
		return;
	}
	launch(output, std::nullopt, std::nullopt);
}

void SiriusStill::launch(FrameBuffer *output, std::optional<Shot> shot,
			 std::optional<int32_t> afState)
{
	try {
		worker_ = std::thread([this, output, shot = std::move(shot), afState] {
			try {
				if (shot)
					deliver(output, *shot, afState);
				else
					process(output);
			} catch (const std::exception &e) {
				std::lock_guard lock(mutex_);
				if (!stopping_)
					LOG(SimplePipeline, Error) << e.what();
			}
			invokeMethod(&SiriusStill::finish, ConnectionTypeQueued, output);
		});
	} catch (const std::system_error &e) {
		LOG(SimplePipeline, Error) << e.what();
		invokeMethod(&SiriusStill::finish, ConnectionTypeQueued, output);
	}
}

void SiriusStill::finish(FrameBuffer *output)
{
	if (worker_.joinable())
		worker_.join();
	accepting_ = false;
	for (auto *frame : held_)
		queue(frame);
	held_.clear();
	for (auto *frame : frames_)
		queue(frame);
	frames_.clear();
	done.emit(output);
}

void SiriusStill::process(FrameBuffer *output)
{
	if (!profile_)
		profile_.emplace(Profile::camera(model_, Vendor, Calibration));
	const auto &profile = *profile_;
	LOG(SimplePipeline, Info) << "Sirius StillCapture profile=" << profile.name
				  << " calibration=" << profile.calibration;
	Device sensor(model_);
	check(sensor.fd.isValid(), "Missing sensor node");
	std::optional<Lens> lens;
	if (profile.name == "ofilm_imx363_ii")
		lens.emplace();
	{
		std::lock_guard lock(mutex_);
		check(!stopping_, "Sirius capture cancelled");
		accepting_ = true;
	}
	Meter meter(sensor, input_, profile);
	std::optional<Shot> shot;
	for (int i = 1; !shot; i++) {
		shot = sample(5, [&](const uint8_t *data) {
			return meter.evaluate(data, i, 6, true);
		});
	}
	std::optional<int32_t> afState;
	if (lens && lens->fd.isValid())
		afState = focus(*this, *lens, input_) ? controls::AfStateFocused : controls::AfStateFailed;
	discard(5);
	for (int i = 0; i < 3; ++i)
		take();
	{
		std::lock_guard lock(mutex_);
		accepting_ = false;
	}
	lens.reset();
	deliver(output, *shot, afState);
}

void SiriusStill::deliver(FrameBuffer *output, const Shot &shot, std::optional<int32_t> afState)
{
	std::array<int, 3> frames;
	uint32_t first = 0;
	uint64_t timestamp = 0;
	for (size_t i = 0; i < frames.size(); ++i) {
		auto *frame = held_.at(i);
		auto &md = frame->metadata();
		if (!i)
			first = md.sequence;
		check(md.sequence == uint32_t(first + i), "Discontinuous Sirius RAW burst");
		if (i == 1)
			timestamp = md.timestamp;
		frames[i] = frame->planes()[0].fd.get();
	}
	if (live_) {
		check(output_.pixelFormat == formats::ABGR8888 && output_.stride == 4 * input_.width &&
		      output_.size == Size(input_.width, input_.height) && output->planes().size() == 1,
		      "Invalid Photo output");
		std::optional<int64_t> usec;
#ifdef HAVE_SIRIUS_VULKAN
		const auto &out = output->planes()[0];
		if (!out.offset && out.length >= output_.frameSize)
			usec = live_->renderer.renderGpu(input_, frames, shot, out.fd.get());
#endif
		if (!usec) {
			MappedFrameBuffer dst(output, MappedFrameBuffer::MapFlag::Write);
			check(dst.isValid(), "Cannot map Photo output");
			DmaSyncer sync(output->planes()[0].fd, DmaSyncer::SyncType::Write);
			const auto &plane = dst.planes()[0];
			usec = live_->renderer.render(input_, frames, shot, { plane.data(), plane.size() });
		}
		LOG(SimplePipeline, Debug) << "Photo seq=" << first + 1 << " bps_us=" << *usec
					   << " exposure_us=" << shot.exposureUs;
	} else {
		auto image = render(input_, frames, shot);
		LOG(SimplePipeline, Info) << "bps_us=" << image.usec << " mean_Y=" << image.before
					  << " -> " << image.after << " P010=" << input_.outputBytes() << " bytes";
		writeImage(output, image.fd.get());
	}

	auto &md = output->_d()->metadata();
	md.status = FrameMetadata::FrameSuccess;
	md.timestamp = timestamp;
	md.sequence = output->request()->sequence();
	for (size_t i = 0; i < md.planes().size(); ++i)
		md.planes()[i].bytesused = output_.pixelFormat == formats::P010
					    ? input_.pixels() * (i ? 1 : 2) : output_.frameSize;
	auto &meta = output->request()->_d()->metadata();
	meta.set(controls::SensorTimestamp, timestamp);
	meta.set(controls::ExposureTime, shot.exposureUs);
	meta.set(controls::AnalogueGain, float(shot.gain));
	meta.set(controls::ColourTemperature, int32_t(shot.white.kelvin));
	meta.set(controls::ColourGains, { float(shot.white.red), float(shot.white.blue) });
	std::array<float, 9> matrix;
	std::copy_n(shot.settings.rgb.begin(), matrix.size(), matrix.begin());
	meta.set(controls::ColourCorrectionMatrix, matrix);
	if (afState)
		meta.set(controls::AfState, *afState);
}

void SiriusStill::writeImage(FrameBuffer *output, int fd)
{
	Mapping image(fd, input_.outputBytes(), Mapping::Read);
	const bool p010 = output_.pixelFormat == formats::P010;
	check(output->planes().size() == (p010 ? 2 : 1), "Invalid still plane count");
	MappedFrameBuffer dst(output, MappedFrameBuffer::MapFlag::Write);
	check(dst.isValid(), "Cannot map still output");
	DmaSyncer sync(output->planes()[0].fd, DmaSyncer::SyncType::Write);
	if (p010) {
		const size_t pixels = input_.pixels();
		check(dst.planes()[0].size() >= 2 * pixels && dst.planes()[1].size() >= pixels,
		      "Short P010 buffer");
		std::optional<DmaSyncer> chroma;
		if (output->planes()[0].fd.get() != output->planes()[1].fd.get())
			chroma.emplace(output->planes()[1].fd, DmaSyncer::SyncType::Write);
		std::memcpy(dst.planes()[0].data(), image.data(), 2 * pixels);
		std::memcpy(dst.planes()[1].data(), image.data() + 2 * pixels, pixels);
		return;
	}
	check(dst.planes()[0].size() >= output_.frameSize, "Short RGB buffer");
	const auto fmt = output_.pixelFormat;
	const bool redFirst = fmt == formats::ABGR8888 || fmt == formats::XBGR8888 ||
			      fmt == formats::BGR888;
	p010_to_rgb(image.words(), input_.width, input_.height, dst.planes()[0].data(),
		    output_.size.width, output_.size.height, output_.stride,
		    output_.stride / output_.size.width, redFirst, model_ == "imx363");
}

} /* namespace libcamera */
