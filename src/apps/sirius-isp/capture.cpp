/* SPDX-License-Identifier: GPL-2.0-only */
#include "bps.h"
#include "device.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <system_error>

#include <linux/media-bus-format.h>
#include <linux/v4l2-subdev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <libcamera/libcamera.h>
#include <libcamera/transform.h>

namespace sirius {

using namespace libcamera;
using namespace std::chrono_literals;

namespace {

struct Mode {
	const char *name;
	const char *model;
	Size size;
};

constexpr Mode modes[] = {
	{ "main", "imx363", { 4032, 3024 } },
	{ "main-binned", "imx363", { 2016, 1512 } },
	{ "aux", "s5k5e8yx", { 2592, 1944 } },
	{ "front", "s5k2t7sp", { 5184, 3880 } },
	{ "front-binned", "s5k2t7sp", { 2592, 1940 } },
};

void checked(int ret, const char *op)
{
	if (ret < 0)
		throw std::system_error(-ret, std::generic_category(), op);
}

class Session
{
public:
	explicit Session(std::shared_ptr<Camera> camera)
		: camera_(std::move(camera)), allocator_(camera_)
	{
	}

	~Session()
	{
		if (running_)
			camera_->stop();
		camera_->requestCompleted.disconnect(this);
	}

	Format start(const Mode &mode, Device &sensor, bool raw)
	{
		auto config = camera_->generateConfiguration({ StreamRole::Raw });
		check(config && !config->empty(), "No raw stream available");
		auto &cfg = config->at(0);
		cfg.size = mode.size;
		cfg.bufferCount = 6;
		if (!raw && std::string(mode.model) == "imx363")
			config->orientation = config->orientation * Transform::Rot180;
		check(config->validate() != CameraConfiguration::Invalid && cfg.size == mode.size,
		      "Requested RAW size unavailable");
		checked(camera_->configure(config.get()), "configure");
		f_ = { cfg.size.width, cfg.size.height, cfg.stride };
		auto mbus = sensor.format().format;
		std::cerr << mode.model << " " << cfg.toString() << " stride=" << f_.pitch
			  << " bus=0x" << std::hex << mbus.code << std::dec << '\n';
		check(f_.valid(1) && cfg.frameSize >= f_.rawBytes(), "Unsupported RAW stride");
		check(cfg.pixelFormat == (f_.grbg() ? formats::SGRBG10_CSI2P : formats::SBGGR10_CSI2P) ||
		      (raw && !f_.grbg() && cfg.pixelFormat == formats::SRGGB10_CSI2P),
		      "Expected packed MIPI RAW10");
		check(mbus.width == f_.width && mbus.height == f_.height &&
		      (mbus.code == (f_.grbg() ? MEDIA_BUS_FMT_SGRBG10_1X10 : MEDIA_BUS_FMT_SBGGR10_1X10) ||
		       (raw && !f_.grbg() && mbus.code == MEDIA_BUS_FMT_SRGGB10_1X10)), "Unexpected Bayer order");
		auto stream = cfg.stream();
		checked(allocator_.allocate(stream), "allocate buffers");
		for (const auto &buffer : allocator_.buffers(stream)) {
			auto request = camera_->createRequest();
			check(request && buffer->planes().size() == 1 && !buffer->planes()[0].offset &&
			      buffer->planes()[0].length >= f_.rawBytes(), "Invalid RAW buffer");
			checked(request->addBuffer(stream, buffer.get()), "add buffer");
			requests_.push_back(std::move(request));
		}
		check(requests_.size() >= 5, "Insufficient buffers");
		camera_->requestCompleted.connect(this, &Session::complete);
		checked(camera_->start(), "start");
		running_ = true;
		for (const auto &request : requests_)
			checked(camera_->queueRequest(request.get()), "queue request");
		return f_;
	}

	void stop()
	{
		checked(camera_->stop(), "stop");
		running_ = false;
	}

	Request *take(std::chrono::seconds timeout = 3s)
	{
		std::unique_lock lock(mutex_);
		check(ready_.wait_for(lock, timeout, [&] { return !queue_.empty(); }), "Camera timeout");
		Request *req = queue_.front();
		queue_.pop_front();
		check(req->status() == Request::RequestComplete, "Capture cancelled");
		const auto &md = buffer(req)->metadata();
		check(md.status == FrameMetadata::FrameSuccess && !md.planes().empty() && md.planes()[0].bytesused >= f_.rawBytes(),
		      "Incomplete CAMSS frame");
		return req;
	}

	void recycle(Request *req)
	{
		req->reuse(Request::ReuseBuffers);
		checked(camera_->queueRequest(req), "requeue");
	}

	static FrameBuffer *buffer(Request *req)
	{
		return req->buffers().begin()->second;
	}

	int hold()
	{
		return buffer(take())->planes()[0].fd.get();
	}

	/* Use the same StillCapture API as ordinary applications. */
	void photo(const Mode &mode, bool exportP010)
	{
		auto config = camera_->generateConfiguration({ StreamRole::StillCapture });
		check(config && config->size() == 1, "No still capture stream");
		auto &cfg = config->at(0);
		cfg.size = mode.size;
		cfg.pixelFormat = formats::P010;
		cfg.bufferCount = 1;
		check(config->validate() != CameraConfiguration::Invalid &&
		      cfg.pixelFormat == formats::P010 && cfg.size == mode.size,
		      "Sirius still capture unavailable");
		checked(camera_->configure(config.get()), "configure still");
		auto *stream = cfg.stream();
		checked(allocator_.allocate(stream), "allocate still buffer");
		auto *image = allocator_.buffers(stream).at(0).get();
		auto request = camera_->createRequest();
		check(!!request, "Missing request");
		checked(request->addBuffer(stream, image), "add still buffer");
		requests_.push_back(std::move(request));
		camera_->requestCompleted.connect(this, &Session::complete);
		checked(camera_->start(), "start still");
		running_ = true;
		checked(camera_->queueRequest(requests_.front().get()), "queue still");
		check(take(20s) == requests_.front().get(), "Wrong still request");
		stop();
		size_t total = 0;
		for (const auto &p : image->metadata().planes())
			total += p.bytesused;
		check(total == cfg.frameSize && total == mode.size.width * mode.size.height * 3,
		      "Incomplete P010 frame");
		if (!exportP010)
			return;
		Mapping map(image->planes()[0].fd.get(), total, Mapping::Read);
		for (size_t done = 0; done < total;) {
			ssize_t n = write(STDOUT_FILENO, map.data() + done, total - done);
			if (n < 0 && errno == EINTR)
				continue;
			if (n < 0)
				systemError("write P010");
			check(n != 0, "Short P010 write");
			done += n;
		}
	}

	void benchmark()
	{
		uint64_t first = 0, last = 0;
		unsigned int seq = 0;
		for (int i = 0; i < 60; ++i) {
			Request *req = take();
			auto &md = buffer(req)->metadata();
			if (!i)
				first = md.timestamp;
			else
				check(md.sequence == seq + 1 && md.timestamp > last, "Dropped RAW frame");
			last = md.timestamp;
			seq = md.sequence;
			recycle(req);
		}
		std::cout << "frames=60 fps=" << (59e9 / (last - first)) << " dropped=0\n";
	}

private:
	void complete(Request *req)
	{
		std::lock_guard lock(mutex_);
		queue_.push_back(req);
		ready_.notify_one();
	}

	std::shared_ptr<Camera> camera_;
	FrameBufferAllocator allocator_;
	std::vector<std::unique_ptr<Request>> requests_;
	Format f_{};
	bool running_ = false;
	std::mutex mutex_;
	std::condition_variable ready_;
	std::deque<Request *> queue_;
};

struct Acquisition {
	std::shared_ptr<Camera> camera;

	Acquisition(CameraManager &manager, const std::string &model)
	{
		for (const auto &cam : manager.cameras()) {
			if (cam->properties().get(properties::Model) == model) {
				check(!camera, "Ambiguous camera");
				camera = cam;
			}
		}
		check(!!camera, "Camera not found");
		checked(camera->acquire(), "acquire camera");
	}

	~Acquisition()
	{
		camera->release();
	}
};

} /* namespace */

void capture(const std::string &mode, bool exportP010)
{
	bool raw = mode.starts_with("raw-"), tune = mode.starts_with("tune-");
	check(raw || tune || mode.starts_with("dma-"), "Unknown capture mode");
	std::string name = mode.substr(mode.find('-') + 1);
	if (mode == "dma-full")
		name = "main";
	if (mode == "dma-binned")
		name = "main-binned";
	const auto *selected = std::find_if(std::begin(modes), std::end(modes),
					    [&](const Mode &m) { return m.name == name; });
	check(selected != std::end(modes), "Unknown camera");
	std::optional<Worker> worker;
	if (!raw && !tune)
		worker.emplace();

	CameraManager manager;
	checked(manager.start(), "start libcamera");
	Acquisition acquisition(manager, selected->model);
	Session session(acquisition.camera);
	if (tune) {
		session.photo(*selected, exportP010);
		return;
	}

	Device sensor(selected->model);
	check(sensor.fd.isValid(), "Missing sensor node");
	Format f = session.start(*selected, sensor, raw);
	std::vector<int> frames;
	if (raw) {
		session.benchmark();
	} else {
		for (int i = 0; i < 5; ++i)
			session.recycle(session.take());
		int count = mode == "dma-binned" ? 4 : 1;
		for (int i = 0; i < count; ++i)
			frames.push_back(session.hold());
	}
	session.stop();
	if (worker) {
		auto outputs = worker->exchange(f, frames);
		for (size_t i = 0; i < frames.size(); ++i)
			compare(f, frames[i], outputs.at(i).get());
	}
}

} /* namespace sirius */
