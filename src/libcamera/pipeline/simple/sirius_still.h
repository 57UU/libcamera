/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <thread>

#include <libcamera/base/object.h>
#include <libcamera/base/signal.h>
#include <libcamera/base/timer.h>
#include <libcamera/stream.h>

#include "sirius/develop.h"

namespace libcamera {

class V4L2VideoDevice;
class SiriusAf;

/* One instance per start/stop. Only the camera manager queues CAMSS buffers
 * and completes requests. The worker borrows dequeued buffers until it has
 * finished CPU access, including when the application cancels a shot.
 */
class SiriusStill : public Object
{
public:
	SiriusStill(V4L2VideoDevice *video, const std::string &model,
		    sirius::Format input, const StreamConfiguration &output,
		    std::span<const std::unique_ptr<FrameBuffer>> photoBuffers, SiriusAf *af);
	~SiriusStill();

	void bufferReady(FrameBuffer *raw);
	void capture(FrameBuffer *output);
	Signal<FrameBuffer *> done;

	template<typename Fn>
	auto sample(unsigned int skip, Fn fn)
	{
		discard(skip);
		auto *frame = take();
		auto result = [&] {
			sirius::Mapping map(frame->planes()[0].fd.get(), input_.rawBytes(),
					    sirius::Mapping::Read);
			return fn(map.data());
		}();
		recycle(frame);
		return result;
	}

private:
	struct Live;

	void discard(unsigned int count);
	FrameBuffer *take();
	void recycle(FrameBuffer *frame);
	void queue(FrameBuffer *frame);
	void finish(FrameBuffer *output);
	void liveFrame(FrameBuffer *raw);
	void clearHistory();
	void launchReady();
	void restartCapture();
	void failLive();
	void launch(FrameBuffer *output, std::optional<sirius::Shot> shot,
		    std::optional<int32_t> afState);
	void process(FrameBuffer *output);
	void deliver(FrameBuffer *output, const sirius::Shot &shot, std::optional<int32_t> afState);
	void writeImage(FrameBuffer *output, int fd);

	V4L2VideoDevice *video_;
	const std::string model_;
	const sirius::Format input_;
	const StreamConfiguration output_;
	std::optional<sirius::Profile> profile_;
	std::unique_ptr<Live> live_;
	std::thread worker_;
	std::mutex mutex_;
	std::condition_variable ready_;
	std::deque<FrameBuffer *> frames_;
	std::vector<FrameBuffer *> held_;
	bool accepting_ = false;
	bool stopping_ = false;
};

} /* namespace libcamera */
