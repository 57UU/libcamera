/* SPDX-License-Identifier: GPL-2.0-only */
/* Read the default ambient SDR profile from MIUI 12.5.1 ParameterParser files. */
#include "chromatix.h"
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace sirius {
namespace fs = std::filesystem;

namespace {

void require(bool ok, const std::string &what)
{
	if (!ok)
		throw std::runtime_error("Invalid Sirius profile: " + what);
}

/* No struct casts: some ParameterParser fields are not naturally aligned. */
struct Block {
	std::span<const uint8_t> bytes;

	Block slice(size_t off, size_t size) const
	{
		require(off <= bytes.size() && size <= bytes.size() - off, "section bounds");
		return { bytes.subspan(off, size) };
	}

	uint32_t word(size_t off) const
	{
		auto p = slice(off, 4).bytes;
		return p[0] | (p[1] << 8) | (p[2] << 16) | (uint32_t(p[3]) << 24);
	}

	double real(size_t off) const
	{
		float v = std::bit_cast<float>(word(off));
		require(std::isfinite(v), "non-finite coefficient");
		return v;
	}

	Values values(size_t off, size_t count) const
	{
		Values v(count);
		for (size_t i = 0; i < count; ++i)
			v[i] = real(off + 4 * i);
		return v;
	}

	Block records(size_t count, size_t stride) const
	{
		require(count && count <= 64 && count * stride == bytes.size(), "record size");
		return *this;
	}
};

class Symbols
{
public:
	explicit Symbols(const fs::path &path)
	{
		std::ifstream file(path, std::ios::binary | std::ios::ate);
		if (!file)
			throw std::runtime_error("Cannot read " + path.string());
		auto length = file.tellg();
		require(length >= 196 && length <= 8 * 1024 * 1024, "container size");
		data_.resize(length);
		file.seekg(0);
		require(bool(file.read(reinterpret_cast<char *>(data_.data()), length)), "short read");
		Block h{ data_ };
		require(!memcmp(data_.data(), "QTI Chromatix Header", 21), "header");
		require(h.word(152) == 160 && h.word(156) == 3 && h.word(160) == 0 &&
			h.word(164) == 196 && h.word(172) == 1, "section directory");

		size_t size = h.word(168);
		require(size % 64 == 0 && size / 64 <= 8192 && h.word(176) == 196 + size,
			"symbol directory");
		auto payload = h.slice(h.word(176), h.word(180));
		for (size_t pos = 196; pos < 196 + size; pos += 64) {
			const char *s = reinterpret_cast<const char *>(data_.data() + pos + 4);
			std::string name(s, strnlen(s, 32));
			Block block = payload.slice(h.word(pos + 56), h.word(pos + 60));
			require(entries_.emplace(h.word(pos), Entry{ name, block }).second,
				"duplicate symbol");
			if (!h.word(pos + 44))
				roots_.emplace(name, block);
		}
	}

	Block root(const std::string &name, size_t size) const
	{
		require(roots_.count(name) == 1, "missing or ambiguous " + name);
		return roots_.find(name)->second.records(1, size);
	}

	Block get(unsigned int id, const std::string &name, size_t count, size_t stride) const
	{
		auto it = entries_.find(id);
		require(it != entries_.end() && it->second.name == name, "link to " + name);
		return it->second.block.records(count, stride);
	}

	Tree readTree(const std::string &name, size_t rootSize, size_t stride) const;

private:
	struct Entry {
		std::string name;
		Block block;
	};
	std::vector<uint8_t> data_;
	std::map<uint32_t, Entry> entries_;
	std::multimap<std::string, Block> roots_;
};

Tree Symbols::readTree(const std::string &name, size_t rootSize, size_t stride) const
{
	const std::string mod = "mod_" + name.substr(0, name.find('_')) + "_";
	const bool lens = name == "lsc34_bps";
	const bool linear = name == "linearization34_bps";
	auto rootBlock = root(name, rootSize);
	size_t link = rootSize - (lens ? 16 : 8);
	unsigned int count = rootBlock.word(link);
	unsigned int id = rootBlock.word(link + 4);
	auto descend = [&](const std::string &key, size_t len) {
		require(count == 1, key);
		auto b = get(id, key, count, len);
		count = b.word(len - 8);
		id = b.word(len - 4);
	};
	if (lens)
		descend(mod + "lens_position_data", 16);
	/* The 32-byte symbol field abbreviates this name. */
	descend(linear ? "mod_line-ization34_drc_gain_data" : mod + "drc_gain_data", 16);
	descend(mod + "hdr_aec_data", 24);
	auto leds = get(id, mod + "led_idx_data", count, 12);
	require(leds.word(0) == 0, "missing ambient branch");
	count = leds.word(4);
	auto aec = get(leds.word(8), mod + "aec_data", count, 24);
	require(name != "cc13_ipe" || count >= 2, "ambient CCM");

	Tree tree;
	for (unsigned int i = 0; i < count; ++i) {
		auto a = aec.slice(i * 24, 24);
		unsigned int n = a.word(16);
		auto table = get(a.word(20), mod + "cct_data", n, stride);
		size_t axis = linear || name == "bls12_bps" ? 8 : 0;
		Branch branch{ a.real(axis), a.real(axis + 4), {} };
		require(branch.low >= 0 && branch.low <= branch.high && branch.high <= 2000,
			"exposure trigger");
		for (unsigned int j = 0; j < n; ++j) {
			auto c = table.slice(j * stride, stride);
			Region region{ c.real(0), c.real(4), {} };
			require(region.low >= 0 && region.low <= region.high && region.high <= 20000,
				"colour temperature");
			auto &v = region.values;
			if (name == "gamma15_ipe") {
				require(c.word(8) == 3, "gamma channel count");
				auto channels = get(c.word(12), mod + "channel_data", 3, 1032);
				std::set<uint32_t> ids;
				for (unsigned int ch = 0; ch < 3; ++ch) {
					ids.insert(channels.word(ch * 1032));
					auto curve = channels.values(ch * 1032 + 4, 257);
					require(!ch || v == curve, "per-channel gamma");
					v = std::move(curve);
				}
				require(ids == std::set<uint32_t>{ 0, 1, 2 } && v.front() >= 0 &&
					v.front() <= 8 && v.back() >= 1000 && v.back() <= 1023 &&
					std::is_sorted(v.begin(), v.end()), "gamma ramp");
			} else if (name == "cc13_ipe") {
				v = c.values(8, 9);
				for (size_t k = 0; k < 9; ++k)
					require(std::abs(v[k]) <= 3, "CCM coefficient");
				for (size_t row = 0; row < 3; ++row) {
					auto first = v.begin() + 3 * row;
					require(std::abs(std::accumulate(first, first + 3, 0.0) - 1) < 0.012 &&
						!c.real(44 + 4 * row), "CCM white or offset");
				}
			} else if (linear) {
				v = c.values(8, 68);
				for (size_t k = 0; k < 68; k += 17) {
					require(v[k] >= 0 && v[k] < 2048 && v[k + 7] < 16384 &&
						v[k + 8] == 0 && v[k + 9] == 0 && v[k + 16] < 16384,
						"linearization range");
					for (size_t p = 1; p < 8; ++p)
						require(v[k + p] > v[k + p - 1] &&
							v[k + p + 9] > v[k + p + 8], "linearization knees");
				}
			} else if (lens) {
				v = c.values(8, 4 * Mesh);
				for (double gain : v)
					require(gain >= 0.5 && gain <= 8, "mesh gain");
			} else {
				v = c.values(8, 1);
				require(v[0] >= 0 && v[0] <= 2048, "black level");
			}
			branch.colors.push_back(std::move(region));
		}
		tree.push_back(std::move(branch));
	}
	return tree;
}

Values blend(Values a, const Values &b, double t)
{
	require(a.size() == b.size(), "interpolation dimensions");
	for (size_t k = 0; k < a.size(); ++k)
		a[k] += (b[k] - a[k]) * t;
	return a;
}

template<class R, class F>
Values sample(const std::vector<R> &table, double x, F values)
{
	require(!table.empty() && std::isfinite(x), "empty curve or invalid trigger");
	const R *previous = nullptr;
	for (const R &r : table) {
		if (previous && x < r.low)
			return blend(values(*previous), values(r), (x - previous->high) / (r.low - previous->high));
		if (x <= r.high)
			return values(r);
		previous = &r;
	}
	return values(table.back());
}

Values evaluate(const Tree &tree, double level, double kelvin)
{
	return sample(tree, level, [kelvin](const Branch &r) { return interpolate(r.colors, kelvin); });
}

} /* namespace */

Values interpolate(const Curve &curve, double value)
{
	return sample(curve, value, [](const Region &r) { return r.values; });
}

Profile::Profile(const std::string &module, const fs::path &dir)
	: name(module)
{
	require(std::find(Profiles.begin(), Profiles.end(), name) != Profiles.end(), "module name");
	Symbols s(dir / ("com.qti.tuned." + name + ".bin"));
	linear_ = s.readTree("linearization34_bps", 60, 280);
	bls_ = s.readTree("bls12_bps", 60, 28);
	lsc_ = s.readTree("lsc34_bps", 72, 3544);
	cc_ = s.readTree("cc13_ipe", 64, 56);
	gamma_ = s.readTree("gamma15_ipe", 60, 16);
	auto ref = s.root("lsc34_bps", 72).word(68);
	golden_ = s.get(ref, "mod_lsc34_golden_cct_data", 1, 3544).values(8, 4 * Mesh);
	auto wb = s.root("sensorCalV1", 172);
	reference_ = { wb.real(52), wb.real(56) };
	auto init = s.root("initDataV1", 44);
	initial = { init.real(24), init.real(32), init.real(36) };
	require(initial.red >= 0.5 && initial.red <= 5 && init.real(28) == 1 &&
		initial.blue >= 0.5 && initial.blue <= 5 && initial.kelvin >= 1500 &&
		initial.kelvin <= 12000, "initial WB");
	auto anchors = s.root("refPtV1", 144);
	for (size_t i = 0; i < whites.size(); ++i) {
		whites[i] = { anchors.real(24 + i * 8), anchors.real(28 + i * 8) };
		for (double x : whites[i])
			require(x >= 0.1 && x <= 2, "illuminant reference");
	}
	auto meter = s.root("Metering", 2456);
	for (size_t i = 0; i < weights.size(); ++i) {
		weights[i] = meter.real(56 + i * 4);
		require(weights[i] >= 0 && weights[i] <= 4, "metering weight");
	}
	require(std::accumulate(weights.begin(), weights.end(), 0.0) > 0, "empty metering");
	auto n = meter.word(2136);
	auto zones = s.get(meter.word(2140), "luxLumaTargetZone", n, 12);
	for (size_t i = 0; i < n; ++i) {
		auto z = zones.slice(i * 12, 12);
		require(z.real(0) >= 0 && z.real(0) <= z.real(4) && z.real(4) <= 2000 &&
			z.real(8) >= 1 && z.real(8) <= 255, "AE target");
		targets_.push_back({ z.real(0), z.real(4), { 4 * z.real(8) } });
	}
	auto arb = s.root("Arbitration", 84);
	auto tables = s.get(arb.word(16), "expTables", arb.word(12), 16);
	n = tables.word(4);
	auto entries = s.get(tables.word(8), "expKneeEntries", n, 20);
	for (size_t i = 0; i < n; ++i) {
		auto e = entries.slice(i * 20, 20);
		Knee k{ e.real(0), double(e.word(4)), e.real(16) };
		require(!e.word(8) && k.gain >= 1 && k.gain <= 128 && k.timeNs >= 1000 &&
			k.timeNs <= 1e9 && k.index >= 0 && k.index <= 1000, "AE knee");
		knees.push_back(k);
		double sensitivity = std::log(k.gain * k.timeNs);
		exposure_.push_back({ sensitivity, sensitivity, { k.index } });
	}
}

double Profile::index(double sensitivity) const
{
	return interpolate(exposure_, std::log(std::max(sensitivity, 1.0)))[0];
}

double Profile::target(double level) const
{
	return interpolate(targets_, level)[0];
}

Values Profile::colorMatrix(double level, double kelvin) const
{
	return evaluate(cc_, level, kelvin);
}

Settings Profile::settings(double level, double kelvin, double gain) const
{
	Settings s;
	s.linear = evaluate(linear_, gain, kelvin);
	s.bls = evaluate(bls_, gain, kelvin)[0];
	s.black = s.bls;
	for (size_t k = 0; k < 68; k += 17)
		s.black += s.linear[k] / 4;
	s.black /= 16;
	require(s.black >= 48 && s.black <= 80, "combined black level");
	s.mesh = evaluate(lsc_, level, kelvin);
	s.rgb = colorMatrix(level, kelvin);
	s.gamma = evaluate(gamma_, level, kelvin);
	return s;
}

static bool readAt(const fs::path &file, void *ptr, size_t n, size_t offset)
{
	int fd = open(file.c_str(), O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return false;
	ssize_t count = pread(fd, ptr, n, offset);
	close(fd);
	return count == static_cast<ssize_t>(n);
}

/* Expose only the optical fields, never serial numbers or the EEPROM
 * device itself. Keep offsets so the calibration reader has one layout.
 */
void stageCalibration(const fs::path &nvmem, const fs::path &destination)
{
	std::error_code ec;
	for (std::string label : { "sirius-rear", "sirius-front" }) {
		auto base = destination / label;
		auto file = base / "nvmem";
		fs::path source;
		for (const auto &entry : fs::directory_iterator(nvmem, ec)) {
			if (entry.path().filename().string().starts_with(label)) {
				require(source.empty(), "ambiguous EEPROM");
				source = entry.path() / "nvmem";
			}
		}
		std::array<uint8_t, 0x87 + 8 * Mesh> data{};
		if (source.empty() ||
		    (label == "sirius-rear" && !readAt(source, data.data() + 9, 1, 9)) ||
		    !readAt(source, data.data() + 0x5a, 6, 0x5a) ||
		    !readAt(source, data.data() + 0x87, 8 * Mesh, 0x87)) {
			fs::remove(file);
			continue;
		}
		fs::create_directories(base);
		auto tmp = base / "nvmem.tmp";
		std::ofstream out;
		out.exceptions(std::ios::badbit | std::ios::failbit);
		out.open(tmp, std::ios::binary);
		out.write(reinterpret_cast<const char *>(data.data()), data.size());
		out.close();
		fs::rename(tmp, file);
	}
}

Profile Profile::camera(const std::string &model, const fs::path &dir, const fs::path &nvmem)
{
	if (model == "s5k5e8yx")
		return Profile(Profiles[2], dir);
	const bool main = model == "imx363";
	require(main || model == "s5k2t7sp", "sensor name");
	if (nvmem.empty())
		return Profile(Profiles[main ? 0 : 3], dir);
	std::string label = main ? "sirius-rear" : "sirius-front";
	fs::path eeprom;
	std::error_code ec;
	for (const auto &entry : fs::directory_iterator(nvmem, ec)) {
		if (entry.path().filename().string().starts_with(label)) {
			require(eeprom.empty(), "ambiguous EEPROM");
			eeprom = entry.path() / "nvmem";
		}
	}
	uint8_t id = 0x20;
	if (main && !eeprom.empty() && readAt(eeprom, &id, 1, 9))
		require(id == 0x20 || id == 0x23, "IMX363 module ID");
	Profile profile(Profiles[main ? (id == 0x23 ? 1 : 0) : 3], dir);
	if (!eeprom.empty())
		profile.calibrate(eeprom);
	return profile;
}

void Profile::calibrate(const fs::path &eeprom)
{
	std::array<uint8_t, 8 * Mesh> data;
	std::array<uint8_t, 6> wb;
	if (!readAt(eeprom, wb.data(), wb.size(), 0x5a) ||
	    !readAt(eeprom, data.data(), data.size(), 0x87))
		return;
	auto be16 = [](const uint8_t *p) { return p[0] * 256 + p[1]; };
	Values ratios(4 * Mesh);
	for (size_t i = 0; i < ratios.size(); ++i) {
		int response = be16(&data[(i % Mesh) * 8 + i / Mesh * 2]);
		if (!response)
			return;
		ratios[i] = golden_[i] / response;
		if (ratios[i] < 0.65 || ratios[i] > 1.5)
			return;
	}
	for (auto &branch : lsc_)
		for (auto &region : branch.colors)
			for (size_t i = 0; i < ratios.size(); ++i)
				region.values[i] *= ratios[i];
	calibration = "mesh";
	if (be16(&wb[4]) < 900 || be16(&wb[4]) > 1150)
		return;
	for (double ref : reference_)
		if (ref < 0.1 || ref > 2)
			return;
	double r = be16(&wb[0]) / (1024 * reference_[0]);
	double b = be16(&wb[2]) / (1024 * reference_[1]);
	if (r < 0.75 || r > 1.25 || b < 0.75 || b > 1.25)
		return;
	for (auto &pair : whites) {
		pair[0] *= r;
		pair[1] *= b;
	}
	initial.red /= r;
	initial.blue /= b;
	calibration = "mesh+wb";
}

std::string Profile::yaml(bool modern) const
{
	std::ostringstream os;
	long black = std::lround(settings(0, 5000, 1).black) << 6;
	os << "%YAML 1.1\n---\nversion: 1\nsirius: 1\nalgorithms:\n  - BlackLevel:\n      blackLevel: "
	   << black << "\n  - Awb:\n";
	if (modern) {
		os << "  - Ccm:\n      ccms:\n";
		std::set<int> temperatures{ 2000, 7500 };
		for (const auto &r : cc_[1].colors)
			for (double t : { r.low, r.high })
				if (t >= 1800 && t <= 9000)
					temperatures.insert(std::lround(t));
		for (int t : temperatures) {
			os << "        - ct: " << t << "\n          ccm: [ ";
			auto values = evaluate(cc_, cc_[1].low, t);
			for (size_t i = 0; i < values.size(); ++i)
				os << (i ? ", " : "") << std::fixed << std::setprecision(6) << values[i];
			os << " ]\n";
		}
		os << "  - Adjust:\n";
	} else {
		os << "  - Lut:\n";
	}
	os << "  - Agc:\n...\n";
	return os.str();
}

void generateProfiles(const fs::path &vendor, const fs::path &templateFile,
		      const fs::path &destination)
{
	std::ifstream input(templateFile);
	if (!input)
		throw std::runtime_error("No IPA template at " + templateFile.string());
	std::string text((std::istreambuf_iterator<char>(input)), {});
	bool modern = text.find("  - Adjust:") != std::string::npos &&
		      text.find("Ccm:") != std::string::npos;
	fs::path base = destination / "simple";
	fs::create_directories(base);
	/* Both IMX363 variants share black levels and CCM. Avoid CCI at boot. */
	for (auto [model, name] : { std::pair{ "imx363", Profiles[0] },
				    std::pair{ "s5k5e8yx", Profiles[2] },
				    std::pair{ "s5k2t7sp", Profiles[3] } }) {
		auto target = base / (std::string(model) + ".yaml");
		std::string yaml;
		try {
			require(modern || text.find("  - Lut:") != std::string::npos, "IPA template");
			yaml = Profile(name, vendor).yaml(modern);
		} catch (const std::exception &e) {
			fs::remove(target);
			std::cerr << model << ": using libcamera defaults: " << e.what() << '\n';
			continue;
		}
		auto tmp = base / (std::string(model) + ".tmp");
		std::ofstream file;
		file.exceptions(std::ios::badbit | std::ios::failbit);
		file.open(tmp);
		file << yaml;
		file.close();
		fs::rename(tmp, target);
		std::cout << model << " " << name << (modern ? " CCM" : " Lut") << '\n';
	}
}

} /* namespace sirius */
