/* SPDX-License-Identifier: GPL-2.0-only */
#include "bps.h"
#include "develop.h"

#include <iostream>
#include <system_error>
#include <sys/resource.h>
#include <unistd.h>

namespace fs = std::filesystem;

int main(int argc, char **argv)
{
	using namespace sirius;
	const rlimit limit{};
	if (setrlimit(RLIMIT_CORE, &limit))
		return 1;
	try {
		std::string cmd = argc > 1 ? argv[1] : "";
		if (cmd == "configure-ipa" && (argc == 2 || argc == 5)) {
			if (argc == 5) {
				generateProfiles(argv[2], argv[3], argv[4]);
			} else {
				const fs::path dest = "/run/sirius-glue/libcamera";
				const fs::path bundled = "/mnt/sysmod/glue/libcamera/share/libcamera/ipa/simple/uncalibrated.yaml";
				const fs::path system = "/usr/share/libcamera/ipa/simple/uncalibrated.yaml";
				stageCalibration(Nvmem, Calibration);
				generateProfiles(Vendor, bundled, dest / "ipa-0.7");
				generateProfiles(Vendor, fs::exists(system) ? system : bundled, dest / "ipa");
			}
		} else if ((cmd == "profiles" || cmd == "self-test") && (argc == 2 || argc == 3)) {
			verifyCurves(argc == 3 ? argv[2] : Vendor, cmd == "self-test");
		} else if (argc == 2 && cmd == "verify-tuning") {
			verifyCurves(Vendor, true);
			colorTest();
			streamTest();
		} else if (argc == 2 && cmd == "dma") {
			dmaTest();
		} else if (argc == 2 && cmd == "batch") {
			batchTest();
		} else if (argc == 2 && cmd == "dma-compare") {
			compareTest();
		} else if (argc == 2 || (argc == 3 && cmd.starts_with("tune-") &&
					 std::string(argv[2]) == "--p010")) {
			check(argc == 2 || !isatty(STDOUT_FILENO), "Redirect P010 to a pipe or file");
			capture(cmd, argc == 3);
		} else {
			return 2;
		}
		return 0;
	} catch (const std::system_error &ex) {
		std::cerr << ex.what() << '\n';
		return ex.code().value() == EBUSY ? 75 : 1;
	} catch (const std::exception &ex) {
		std::cerr << ex.what() << '\n';
		return 1;
	}
}
