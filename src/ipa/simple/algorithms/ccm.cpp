/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2024-2026, Red Hat Inc.
 *
 * Color correction matrix
 */

#include "ccm.h"

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/matrix.h"

namespace {

constexpr unsigned int kTemperatureThreshold = 100;

}

namespace libcamera {

namespace ipa::soft::algorithms {

LOG_DEFINE_CATEGORY(IPASoftCcm)

int Ccm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	int ret = ccm_.readYaml(tuningData["ccms"], "ct", "ccm");
	if (ret < 0) {
		LOG(IPASoftCcm, Error)
			<< "Failed to parse 'ccm' parameter from tuning file.";
		return ret;
	}

	context.ccmEnabled = true;

	return 0;
}

void Ccm::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] DebayerParams *params)
{
	const unsigned int ct = context.activeState.awb.temperatureK;

#ifdef HAVE_SIRIUS
	if (context.profile) {
		const auto &agc = context.activeState.agc;
		double line = context.configuration.agc.lineDuration.get<std::nano>();
		double level = context.profile->index(agc.valid ? line * agc.exposure * agc.again : 1);
		auto values = context.profile->colorMatrix(level, ct);
		for (size_t i = 0; i < 9; ++i)
			frameContext.ccm[i / 3][i % 3] = values[i];
		context.activeState.combinedMatrix = frameContext.ccm * context.activeState.combinedMatrix;
		return;
	}
#endif

	/* Change CCM only on bigger temperature changes. */
	if (!currentCcm_ ||
	    utils::abs_diff(ct, lastCt_) >= kTemperatureThreshold) {
		currentCcm_ = ccm_.getInterpolated(ct);
		lastCt_ = ct;
	}

	context.activeState.combinedMatrix =
		currentCcm_.value() * context.activeState.combinedMatrix;
	frameContext.ccm = currentCcm_.value();
}

void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const SwIspStats *stats,
		  ControlList &metadata)
{
	metadata.set(controls::ColourCorrectionMatrix, frameContext.ccm.data());
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
