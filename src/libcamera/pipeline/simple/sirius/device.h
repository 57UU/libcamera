/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include "dma.h"
#include <algorithm>
#include <fcntl.h>
#include <fstream>
#include <linux/v4l2-subdev.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace sirius {

/* libcamera owns the graph and queue. Only access sensor controls while the
 * camera is acquired, as the simple pipeline exposes no controls on RAW.
 */
struct Device {
	FD fd;

	explicit Device(const std::string &model)
	{
		for (const auto &entry : std::filesystem::directory_iterator("/sys/class/video4linux")) {
			std::string name;
			std::ifstream(entry.path() / "name") >> name;
			if (name != model)
				continue;
			check(!fd.isValid(), "Ambiguous sensor");
			auto path = "/dev" / entry.path().filename();
			fd = FD(open(path.c_str(), O_RDWR | O_CLOEXEC));
			if (!fd.isValid())
				systemError(path);
		}
	}

	int get(unsigned int id)
	{
		v4l2_control c{ id, 0 };
		if (ioctl(fd.get(), VIDIOC_G_CTRL, &c))
			systemError("get sensor control " + std::to_string(id));
		return c.value;
	}

	void set(unsigned int id, int value)
	{
		v4l2_control c{ id, value };
		if (ioctl(fd.get(), VIDIOC_S_CTRL, &c))
			systemError("set sensor control " + std::to_string(id));
	}

	v4l2_queryctrl bounds(unsigned int id)
	{
		v4l2_queryctrl range{};
		range.id = id;
		if (ioctl(fd.get(), VIDIOC_QUERYCTRL, &range))
			systemError("query sensor limits");
		return range;
	}

	double lineTime(int width)
	{
		v4l2_ext_control rate{};
		rate.id = V4L2_CID_PIXEL_RATE;
		v4l2_ext_controls ctrls{};
		ctrls.controls = &rate;
		ctrls.count = 1;
		if (ioctl(fd.get(), VIDIOC_G_EXT_CTRLS, &ctrls))
			systemError("get pixel rate");
		check(rate.value64 > 0, "Invalid pixel rate");
		return (width + get(V4L2_CID_HBLANK)) * 1e9 / rate.value64;
	}

	v4l2_subdev_format format()
	{
		v4l2_subdev_format f{};
		f.which = V4L2_SUBDEV_FORMAT_ACTIVE;
		if (ioctl(fd.get(), VIDIOC_SUBDEV_G_FMT, &f))
			systemError("get sensor format");
		return f;
	}

	void move(int target)
	{
		int pos = get(V4L2_CID_FOCUS_ABSOLUTE);
		while (pos != target) {
			pos += std::clamp(target - pos, -16, 16);
			set(V4L2_CID_FOCUS_ABSOLUTE, pos);
			usleep(1500);
		}
	}
};

} /* namespace sirius */
