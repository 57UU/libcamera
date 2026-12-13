/* SPDX-License-Identifier: GPL-2.0-only */
#include "develop.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <cstdlib>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <thread>
#include <tuple>
#include <unistd.h>

extern "C" {
void correct_raw(const uint8_t *, const uint8_t *, const uint8_t *, uint8_t *,
		 int, int, int, const uint16_t *, const uint16_t *, int);
void gamma_p010(uint16_t *, int, int, const uint16_t *);
void correct_raw_rows(const uint8_t *, const uint8_t *, const uint8_t *, uint8_t *,
		      int, int, int, const uint16_t *, const uint16_t *, int,
		      const uint16_t *, int, int);
void photo_rgba_rows(const uint16_t *, int, int, const uint16_t *, uint8_t *, int, int, int);
}

namespace sirius {

namespace {

/* Chromatix uses R, Gr, Gb, B. The pixel loop consumes 2x2 sites in scan order. */
struct Tables {
	std::array<uint16_t, 4096> linear;
	std::array<uint16_t, Mesh * 4> mesh;
	std::array<uint16_t, 1024> gamma;

	Tables(const Shot &shot, bool grbg)
	{
		const auto &s = shot.settings;
		const auto order = grbg ? std::array{ 1, 0, 3, 2 } : std::array{ 3, 2, 1, 0 };
		const double wb[] = { shot.white.red, 1, 1, shot.white.blue };
		for (unsigned int k = 0; k < 4; ++k) {
			int c = order[k];
			auto x = &s.linear[c * 17], y = x + 9;
			unsigned int j = 0;
			auto lut = &linear[k * 1024];
			for (int i = 0; i < 1024; ++i) {
				while (j < 6 && i * 16 >= x[j + 1])
					++j;
				double slope = (y[j + 1] - y[j]) / (x[j + 1] - x[j]);
				double v = y[j] + (i * 16 - x[j]) * slope - s.bls;
				check(std::isfinite(v) && v < 32768, "Invalid linearization");
				lut[i] = std::max(0.0, std::nearbyint(v));
			}
			check(lut[1023] >= 14000 && lut[1023] <= 17000, "Linear range");
			for (int i = 0; i < 1024; ++i)
				lut[i] = std::nearbyint(lut[i] * 16368.0 / lut[1023]);
			for (unsigned int i = 0; i < Mesh; ++i) {
				double scale = std::nearbyint(s.mesh[c * Mesh + i] * wb[c] * 1024);
				check(scale > 0 && scale < 32768, "Invalid mesh gain");
				mesh[k * Mesh + i] = scale;
			}
		}

		auto sample = [](const auto &curve, double x) {
			size_t i = std::min<size_t>(255, x);
			return std::lerp(curve[i], curve[i + 1], x - i);
		};
		std::array<double, 257> curve;
		for (size_t i = 0; i < curve.size(); ++i)
			curve[i] = sample(s.gamma, i * shot.lift / (1 + (shot.lift - 1) * i / 256));
		for (size_t i = 0; i < gamma.size(); ++i)
			gamma[i] = std::nearbyint(sample(curve, i * 256.0 / 1023));
	}
};

double mean(Format f, const uint16_t *image)
{
	for (size_t i = 0; i < f.outputBytes() / 2; i += 137)
		check(!(image[i] & 63), "Invalid P010 alignment");
	double sum = 0;
	for (size_t i = 0; i < f.pixels(); i += 257)
		sum += image[i] >> 6;
	return sum / ((f.pixels() + 256) / 257);
}

/* Run four strips with even boundaries, including on sensors whose
 * height is not divisible by eight. Join before ending DMA access. */
template<typename Fn>
void strips(unsigned int height, Fn fn)
{
	std::array<std::jthread, 3> workers;
	unsigned int start = 0;
	for (unsigned int i = 0; i < workers.size(); ++i) {
		unsigned int end = (height * (i + 1) / 4) & ~1U;
		workers[i] = std::jthread(fn, start, end);
		start = end;
	}
	fn(start, height);
}

int64_t developRaw(Format f, std::span<const int> frames, const Shot &shot, const Tables &lut,
		   int src, int dst, const uint16_t *columns, BpsStream *stream)
{
	{
		Mapping a(frames[0], f.rawBytes(), Mapping::Read);
		Mapping b(frames[1], f.rawBytes(), Mapping::Read);
		Mapping c(frames[2], f.rawBytes(), Mapping::Read);
		Mapping raw(src, f.rawBytes(), Mapping::Write);
		int limit = std::nearbyint(6 * std::sqrt(shot.gain));
		auto correct = [&](int first, int end) {
			correct_raw_rows(a.data(), b.data(), c.data(), raw.data(), f.width, f.height,
					 f.pitch, lut.linear.data(), lut.mesh.data(), limit,
					 columns, first, end);
		};
		if (columns)
			strips(f.height, correct);
		else
			correct(0, f.height);
	}
	if (stream)
		return stream->process(f, src, dst, shot.settings.rgb);
	std::array in{ src }, out{ dst };
	return submit(f, in, out, &shot.settings.rgb);
}

} /* namespace */

void PhotoRenderer::allocate(Format f)
{
	if (!raw_.isValid())
		raw_ = heap(f.rawBytes());
	if (!linear_.isValid())
		linear_ = heap(f.outputBytes());
	if (columns_.empty()) {
		columns_.resize(f.width);
		for (unsigned int x = 0; x < f.width; ++x)
			columns_[x] = x * (16 << 10) / (f.width - 1);
	}
}

#ifdef HAVE_SIRIUS_VULKAN
std::optional<int64_t> PhotoRenderer::renderGpu(Format f, std::span<const int> frames,
					       const Shot &shot, int output)
{
	using namespace std::chrono;
	if (cpuOnly_ || std::getenv("SIRIUS_PHOTO_CPU"))
		return std::nullopt;
	check(f.valid(1) && frames.size() == 3, "Invalid GPU frame");
	allocate(f);
	Tables lut(shot, f.grbg());
	const int limit = std::nearbyint(6 * std::sqrt(shot.gain));
	const bool verify = std::getenv("SIRIUS_PHOTO_CHECK");
	bool submitting = false;
	try {
		if (!gpu_) {
			gpu_ = std::make_unique<PhotoGpu>();
			std::clog << "Sirius Photo: Vulkan RAW10 and RGBA\n";
		}
		auto start = steady_clock::now();
		gpu_->correct(f, frames, raw_.get(), limit, lut.linear, lut.mesh, lut.gamma);
		auto corrected = steady_clock::now();
		submitting = true;
		int64_t usec = stream_.process(f, raw_.get(), linear_.get(), shot.settings.rgb);
		submitting = false;
		auto processed = steady_clock::now();
		gpu_->convert(linear_.get(), output);
		auto end = steady_clock::now();
		if (std::getenv("SIRIUS_PHOTO_TRACE"))
			std::clog << "Photo GPU raw_us=" << duration_cast<microseconds>(corrected - start).count()
				  << " bps_us=" << usec << " rgba_us="
				  << duration_cast<microseconds>(end - processed).count() << '\n';
		if (verify) {
			Mapping a(frames[0], f.rawBytes(), Mapping::Read);
			Mapping b(frames[1], f.rawBytes(), Mapping::Read);
			Mapping c(frames[2], f.rawBytes(), Mapping::Read);
			Mapping actual(raw_.get(), f.rawBytes(), Mapping::Read);
			std::vector<uint8_t> expected(f.rawBytes());
			correct_raw(a.data(), b.data(), c.data(), expected.data(), f.width, f.height,
				    f.pitch, lut.linear.data(), lut.mesh.data(), limit);
			for (unsigned int y = 0; y < f.height; y++)
				check(!memcmp(actual.data() + y * f.pitch, expected.data() + y * f.pitch,
					      f.width * 5 / 4), "GPU RAW mismatch");
			Mapping image(linear_.get(), f.outputBytes(), Mapping::Read);
			Mapping rgba(output, f.pixels() * 4, Mapping::Read);
			expected.resize(f.pixels() * 4);
			photo_rgba_rows(image.words(), f.width, f.height, lut.gamma.data(), expected.data(),
					!f.grbg(), 0, f.height);
			check(!memcmp(rgba.data(), expected.data(), expected.size()), "GPU RGBA mismatch");
			std::clog << "Photo GPU RAW and RGBA match CPU\n";
		}
		return usec;
	} catch (const std::exception &e) {
		if (submitting)
			throw;
		/* Wait for any outstanding device work before the caller can
		 * recycle these buffers, including on a failed comparison. */
		gpu_.reset();
		stream_.close();
		if (verify)
			throw;
		std::clog << "Sirius Photo: using CPU: " << e.what() << '\n';
		cpuOnly_ = true;
		return std::nullopt;
	}
}
#endif

int64_t PhotoRenderer::render(Format f, std::span<const int> frames, const Shot &shot,
			      std::span<uint8_t> rgba)
{
	check(f.valid(1) && frames.size() == 3 && rgba.size() >= 4 * f.pixels(),
	      "Invalid Photo frame");
	allocate(f);
	Tables lut(shot, f.grbg());
	auto usec = developRaw(f, frames, shot, lut, raw_.get(), linear_.get(), columns_.data(), &stream_);
	Mapping image(linear_.get(), f.outputBytes(), Mapping::Read);
	strips(f.height, [&](int first, int end) {
		photo_rgba_rows(image.words(), f.width, f.height, lut.gamma.data(), rgba.data(),
				!f.grbg(), first, end);
	});
	return usec;
}

Image render(Format f, std::span<const int> frames, const Shot &shot)
{
	check(f.valid(1) && frames.size() == 3, "Invalid RAW frames");
	Tables lut(shot, f.grbg());
	FD src = heap(f.rawBytes()), dst = heap(f.outputBytes());
	auto us = developRaw(f, frames, shot, lut, src.get(), dst.get(), nullptr, nullptr);
	Mapping image(dst.get(), f.outputBytes(), Mapping::Both);
	double before = mean(f, image.words());
	gamma_p010(image.words(), f.width, f.height, lut.gamma.data());
	return { std::move(dst), us, before, mean(f, image.words()) };
}

void verifyCurves(const std::filesystem::path &vendor, bool test)
{
	for (std::string name : Profiles) {
		Profile p(name, vendor);
		auto s = p.settings(220, 5000, 2);
		std::cout << name << " AEC=" << p.knees.size() << " AWB=" << p.whites.size()
			  << " LSC=4x17x13 peak=" << std::fixed << std::setprecision(2)
			  << *std::max_element(s.mesh.begin(), s.mesh.end()) << " black=" << s.black
			  << " CCM_RR=" << std::setprecision(4) << s.rgb[0]
			  << " gamma[128]=" << std::setprecision(1) << s.gamma[128] << '\n';
		if (!test)
			continue;
		for (auto [level, kelvin, gain] : { std::tuple{ 0, 6500, 1 }, { 250, 4700, 3 }, { 420, 2600, 16 } }) {
			Tables lut({ p.settings(level, kelvin, gain), p.initial, double(gain), 1 },
				   name.find("imx363") == std::string::npos);
			for (int i = 0; i < 4; ++i)
				check(lut.linear[1024 * i + 64] <= 32 && lut.linear[1024 * i + 1023] == 16368,
				      "Linearization failed");
			check(lut.gamma[128] > 128, "Invalid transfer curve");
			std::array<uint8_t, 80 * 48> black, corrected;
			for (size_t i = 0; i < black.size(); ++i)
				black[i] = i % 5 == 4 ? 0 : 16;
			correct_raw(black.data(), black.data(), black.data(), corrected.data(), 64, 48, 80,
				    lut.linear.data(), lut.mesh.data(), 8);
			for (size_t i = 0; i < corrected.size(); ++i)
				check(i % 5 == 4 || corrected[i] <= 4, "Black correction failed");
			std::array<uint16_t, 12> image{};
			std::fill_n(image.begin(), 8, 128 << 6);
			std::fill_n(image.begin() + 8, 4, 512 << 6);
			gamma_p010(image.data(), 4, 2, lut.gamma.data());
			check(image.front() == lut.gamma[128] << 6 && image.back() == 512 << 6,
			      "Gamma correction failed");
		}
		std::cout << name << " factory curves OK\n";
	}
}

} /* namespace sirius */
