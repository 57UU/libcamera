/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace sirius {

constexpr unsigned int Mesh = 17 * 13;
constexpr const char *Vendor = "/mnt/sirius-vendor/lib/camera";
constexpr const char *Calibration = "/run/sirius-glue/libcamera/calibration";
constexpr const char *Nvmem = "/sys/bus/nvmem/devices";
constexpr std::array<const char *, 4> Profiles = {
	"ofilm_imx363", "ofilm_imx363_ii", "ofilm_s5k5e8yx", "sunny_s5k2t7sp"
};

using Values = std::vector<double>;
struct Region {
	double low;
	double high;
	Values values;
};
using Curve = std::vector<Region>;
struct Branch {
	double low;
	double high;
	Curve colors;
};
using Tree = std::vector<Branch>;

struct Settings {
	double black;
	double bls;
	Values linear;
	Values mesh;
	Values rgb;
	Values gamma;
};

struct Knee {
	double gain;
	double timeNs;
	double index;
};
struct White {
	double red, blue, kelvin;
};

struct Profile {
	explicit Profile(const std::string &name, const std::filesystem::path &dir = Vendor);
	static Profile camera(const std::string &model, const std::filesystem::path &dir = Vendor,
			      const std::filesystem::path &nvmem = Nvmem);

	Settings settings(double level, double kelvin, double gain) const;
	Values colorMatrix(double level, double kelvin) const;
	double index(double sensitivity) const;
	double target(double level) const;
	std::string yaml(bool modern) const;

	std::string name;
	std::string calibration = "profile";
	std::array<double, 256> weights;
	std::array<std::array<double, 2>, 10> whites;
	White initial;
	std::vector<Knee> knees;

private:
	void calibrate(const std::filesystem::path &eeprom);
	Tree linear_, bls_, lsc_, cc_, gamma_;
	Curve targets_, exposure_;
	Values golden_;
	std::array<double, 2> reference_;
};

Values interpolate(const Curve &curve, double value);
void stageCalibration(const std::filesystem::path &nvmem,
		      const std::filesystem::path &destination);
void generateProfiles(const std::filesystem::path &vendor, const std::filesystem::path &templateFile,
		      const std::filesystem::path &destination);

} /* namespace sirius */
