/* SPDX-License-Identifier: GPL-2.0-only */
/* Host regression tests. The distro test driver provides synthetic ParameterParser data. */
#include "meter.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <fstream>

using namespace sirius;
namespace fs = std::filesystem;

int main(int argc, char **argv)
{
	assert(argc == 2);
	const fs::path dir = argv[1];
	Profile p(Profiles[0], dir);
	assert(p.settings(0, 5000, 1).black == 64);
	assert(p.yaml(false).find("  - Lut:") != std::string::npos);
	assert(p.yaml(true).find("  - Ccm:") != std::string::npos);
	assert(p.yaml(true).find("blackLevel: 4096") != std::string::npos);
	assert(p.target(220) == 180);
	Curve curve{ { 10, 20, { 0, 1 } }, { 40, 60, { 2, 5 } } };
	assert(interpolate(curve, 0) == curve.front().values);
	assert(interpolate(curve, 20) == curve.front().values);
	assert(interpolate(curve, 30) == Values({ 1, 3 }));
	assert(interpolate(curve, 99) == curve.back().values);

	auto low = splitExposure(p, 100, 10000, 4, 3050);
	auto high = splitExposure(p, 1e10, 10000, 4, 3050);
	assert(low.lines == 4 && low.gain == 1);
	assert(high.lines == 3000 && high.gain == 16);
	assert(gainFactor(180, 10, 0.08) == 0.75);

	size_t matches;
	std::array<Patch, 10> tiles{};
	auto wb = estimateWhite(p, tiles, matches);
	assert(!matches && wb.kelvin == p.initial.kelvin);
	tiles.fill({ 50, 100, 75 });
	wb = estimateWhite(p, tiles, matches);
	assert(matches == 10 && wb.kelvin == 9000);
	assert(std::abs(wb.red - 2) < 1e-6 && std::abs(wb.blue - 4.0 / 3) < 1e-6);

	for (bool grbg : { true, false }) {
		/* Packed B=100, G=201, R=302, with padding on every row. */
		std::vector<uint8_t> frame(832 * 480);
		for (int y = 0; y < 480; ++y) {
			std::array<uint8_t, 5> bg{ 25, 50, 25, 50, 0x44 };
			std::array<uint8_t, 5> gr{ 50, 75, 50, 75, 0x99 };
			const auto &group = ((y & 1) == grbg) ? bg : gr;
			for (int x = 0; x < 800; x += 5)
				std::copy(group.begin(), group.end(), frame.begin() + y * 832 + x);
		}
		auto stats = measure(frame.data(), 640, 480, 832, grbg, p, 64);
		assert(stats.luma == 137 && !stats.clipped);
		for (const auto &tile : stats.tiles)
			assert(tile.red == 238 && tile.green == 137 && tile.blue == 36);
	}

	auto module = Profile::camera("imx363", dir, dir);
	assert(module.name == Profiles[1] && module.calibration == "mesh+wb");
	assert(std::abs(module.initial.red - 2 / 1.125) < 1e-6);
	assert(module.settings(0, 5000, 1).mesh.back() == 0.8);
	auto cache = dir / "calibration";
	auto cached = cache / "sirius-rear/nvmem";
	stageCalibration(dir, cache);
	assert(fs::file_size(cached) == 0x87 + Mesh * 8);
	assert(std::ifstream(cached).seekg(24).get() == 0);
	auto staged = Profile::camera("imx363", dir, cache);
	assert(staged.name == module.name && staged.calibration == module.calibration);
	assert(staged.settings(0, 5000, 1).mesh == module.settings(0, 5000, 1).mesh);
	fs::resize_file(dir / "sirius-rear0/nvmem", 100);
	stageCalibration(dir, cache);
	assert(!fs::exists(cached));
	assert(Profile::camera("imx363", dir, dir).calibration == "profile");

	auto yaml = dir / "out/simple/imx363.yaml";
	std::ofstream(dir / "template") << "  - Lut:\n";
	generateProfiles(dir, dir / "template", dir / "out");
	assert(fs::exists(yaml));
	fs::remove(dir / "com.qti.tuned.ofilm_imx363.bin");
	generateProfiles(dir, dir / "template", dir / "out");
	assert(!fs::exists(yaml) && fs::exists(dir / "out/simple/s5k5e8yx.yaml"));

	for (const auto &file : fs::directory_iterator(dir / "invalid")) {
		fs::copy_file(file.path(), dir / "com.qti.tuned.ofilm_imx363.bin",
			      fs::copy_options::overwrite_existing);
		try {
			Profile invalid(Profiles[0], dir);
			assert(false && "corrupt profile accepted");
		} catch (const std::runtime_error &) {
		}
	}
}
