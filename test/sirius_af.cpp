/* SPDX-License-Identifier: GPL-2.0-only */
#include "autofocus.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <vector>

using namespace sirius;
using Phase = Autofocus::Phase;

static void testMeter()
{
	constexpr unsigned int width = 192, height = 144, stride = 256;
	std::vector<uint8_t> data(stride * height, 0xff);
	for (unsigned int green : { 0U, 1U }) {
		auto measure = [&](int scale, bool stripes) {
			for (unsigned int y = 0; y < height; y += 2) {
				for (unsigned int x = 0; x < width; x += 4) {
					auto *p = data.data() + y * stride + x / 4 * 5;
					int value = stripes && (x / 8) % 2 ? 90 : 30;
					p[green] = p[green + 2] = 16 + value * scale;
				}
			}
			return measureFocus(data, width, height, stride, green);
		};
		assert(measure(1, false).contrast == 0);
		auto bright = measure(2, true), dim = measure(1, true);
		assert(dim.contrast > 0 && dim.contrast == bright.contrast);
		assert(dim.light * 2 == bright.light);
	}
	assert(!measureFocus(data, width, height, width, 1).light);
	data.pop_back();
	assert(!measureFocus(data, width, height, stride, 1).light);
}

int main()
{
	testMeter();
	Autofocus ramp(323, 754, 323);
	for (int i = 0; i < 52; i++) {
		ramp.exposure(1000 * std::pow(1.2, i / 4));
		ramp.update({ 0.05, 55 });
		assert(ramp.phase() == Phase::Warmup);
	}
	for (int i = 0; i < 9; i++)
		ramp.update({ 0.05, 55 });
	assert(ramp.phase() == Phase::Coarse);

	/* On the 720p stream a substantial motor displacement can reduce
	 * contrast by as little as 15%. A short dip must not start tracking. */
	Autofocus drift(323, 754, 323);
	for (int i = 0; i < 90; i++)
		drift.update({ drift.target() == 495 ? 0.32 : 0.2, 50 });
	assert(drift.phase() == Phase::Locked);
	for (int i = 0; i < 4; i++)
		drift.update({ 0.27, 50 });
	assert(drift.phase() == Phase::Locked);
	drift.update({ 0.27, 50 });
	assert(drift.phase() == Phase::Track);

	for (int start : { 323, 518, 754 }) {
		Autofocus af(323, 754, start);
		auto feed = [&](int optimum, unsigned int count) {
			for (unsigned int i = 0; i < count; ++i) {
				const double delta = (af.target() - optimum) / 75.0;
				const double noise = (int(i % 5) - 2) * 0.01;
				af.update({ (1.0 + noise) / (1.0 + delta * delta), 48 });
				assert(af.target() >= 323 && af.target() <= 754);
			}
		};
		feed(492, 85);
		assert(af.phase() == Phase::Locked && std::abs(af.target() - 492) <= 16);
		int locked = af.target();
		for (int i = 0; i < 300; ++i) {
			feed(492, 1);
			assert(af.phase() == Phase::Locked && af.target() == locked);
		}
		/* A flash or a passing hand must not cause a rescan. */
		af.update({ 0.01, 163 });
		for (int i = 0; i < 4; ++i)
			af.update({});
		feed(492, 8);
		assert(af.target() == locked);
		feed(550, 6);
		assert(af.phase() == Phase::Track);
		feed(550, 40);
		assert(af.phase() == Phase::Locked && std::abs(af.target() - 550) <= 18);
		feed(754, 6);
		assert(af.phase() == Phase::Coarse);
		feed(754, 60);
		assert(af.phase() == Phase::Locked && af.target() == 754);
		feed(323, 70);
		assert(af.phase() == Phase::Locked && af.target() == 323);

		/* Slow drift, then stop on the same subject. */
		for (int optimum = 324; optimum <= 510; ++optimum)
			feed(optimum, 1);
		feed(510, 70);
		assert(af.phase() == Phase::Locked && std::abs(af.target() - 510) <= 40);
		int held = af.target();
		for (int i = 0; i < 100; ++i)
			af.update({});
		assert(af.phase() == Phase::Failed && af.target() == held);
		feed(652, 65);
		assert(af.phase() == Phase::Locked && std::abs(af.target() - 652) <= 16);
	}

	/* Texture with no distinct peak must not cause periodic hunting. */
	Autofocus flat(323, 754, 465);
	for (int i = 0; i < 300; ++i) {
		flat.update({ 0.015, 60 });
		if (i >= 42)
			assert(flat.phase() == Phase::Failed && flat.target() == 465);
	}
	Autofocus dark(323, 754, 450);
	for (int i = 0; i < 90; ++i) {
		dark.update({ 0, 25 });
		assert(dark.target() == 450);
	}
	assert(dark.phase() == Phase::Failed);
}
