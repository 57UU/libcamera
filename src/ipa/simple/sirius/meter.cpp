/* SPDX-License-Identifier: GPL-2.0-only */
#include "meter.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <tuple>

namespace sirius {

Exposure splitExposure(const Profile &profile, double sensitivity, double lineNs,
		       int minimum, int maximum)
{
	Curve times;
	for (const auto &k : profile.knees)
		times.push_back({ k.index, k.index, { std::log(k.timeNs) } });
	double time = std::min({ sensitivity, maximum * lineNs,
				 std::exp(interpolate(times, profile.index(sensitivity))[0]) });
	/* Use multiples of 10 ms above one half-cycle under 50 Hz illumination. */
	constexpr double period = 10000000;
	if (time >= period) {
		double periods = std::max(std::round(time / period), std::ceil(sensitivity / (16 * period)));
		time = std::min(periods, std::floor(std::min(sensitivity, (maximum + 0.5) * lineNs) /
						    period)) * period;
	}
	int lines = std::clamp(int(std::round(time / lineNs)), minimum, maximum);
	return { lines, std::clamp(sensitivity / (lines * lineNs), 1.0, 16.0) };
}

double gainFactor(double target, double luma, double clipped)
{
	return std::clamp(target / std::max(luma, 1.0), 0.125, clipped > 0.06 ? 0.75 : 8.0);
}

Statistics measure(const uint8_t *data, unsigned int width, unsigned int height,
		   unsigned int pitch, bool grbg, const Profile &profile, double black)
{
	Statistics stats;
	auto pixel = [](const uint8_t *row, int x) {
		return row[x] * 4 + ((row[4] >> (2 * x)) & 3);
	};
	for (unsigned int i = 0; i < stats.tiles.size(); ++i) {
		unsigned int y = std::min(height - 4, ((i / 16 * 2 + 1) * height / 32) & ~1U);
		unsigned int x = ((i % 16 * 2 + 1) * width / 32) & ~3U;
		int red = 0, green = 0, blue = 0;
		for (int line : { 0, 2 }) {
			const uint8_t *row = data + (y + line) * pitch + x / 4 * 5;
			const uint8_t *top = grbg ? row + pitch : row;
			const uint8_t *bottom = grbg ? row : row + pitch;
			for (int j : { 0, 2 }) {
				blue += pixel(top, j);
				green += pixel(top, j + 1) + pixel(bottom, j);
				red += pixel(bottom, j + 1);
			}
		}
		Patch &tile = stats.tiles[i];
		tile = { red / 4.0 - black, green / 8.0 - black, blue / 4.0 - black };
		stats.luma += profile.weights[i] * std::max(0.0, tile.green);
		if (std::max({ tile.red, tile.green, tile.blue }) >= 930)
			stats.clipped += 1.0 / stats.tiles.size();
	}
	stats.luma /= std::accumulate(profile.weights.begin(), profile.weights.end(), 0.0);
	return stats;
}

/* Project neutral candidates onto the factory R/G, B/G illuminant locus
 * in log space. The corresponding Kelvin labels are estimates.
 */
White estimateWhite(const Profile &profile, std::span<const Patch> tiles, size_t &matches)
{
	static constexpr std::array<double, 10> kelvin = {
		9000, 7500, 6500, 5000, 4200, 4000, 3800, 3200, 2850, 2300
	};
	auto points = profile.whites;
	for (auto &pair : points)
		for (double &v : pair)
			v = std::log(v);
	std::vector<std::tuple<double, double, double>> votes;
	for (auto [r, g, b] : tiles) {
		if (std::min({ r, g, b }) < 10 || std::max({ r, g, b }) > 850)
			continue;
		double x = std::log(r / g), y = std::log(b / g);
		double closest = 0.05;
		std::tuple<double, double, double> best;
		for (size_t i = 0; i + 1 < points.size(); ++i) {
			auto [u, v] = points[i];
			double dx = points[i + 1][0] - u, dy = points[i + 1][1] - v;
			double t = ((x - u) * dx + (y - v) * dy) / std::max(1e-8, dx * dx + dy * dy);
			t = std::clamp(t, 0.0, 1.0);
			double a = u + t * dx, d = v + t * dy;
			double error = (x - a) * (x - a) + (y - d) * (y - d);
			if (error < closest) {
				best = { i + t, a, d };
				closest = error;
			}
		}
		if (closest < 0.05)
			votes.push_back(best);
	}
	matches = votes.size();
	if (matches < std::min<size_t>(8, tiles.size()) || !matches)
		return profile.initial;
	std::sort(votes.begin(), votes.end());
	auto [pos, a, b] = votes[matches / 2];
	size_t i = std::min<size_t>(pos, kelvin.size() - 2);
	return { std::exp(-a), std::exp(-b), std::lerp(kelvin[i], kelvin[i + 1], pos - i) };
}

} /* namespace sirius */
