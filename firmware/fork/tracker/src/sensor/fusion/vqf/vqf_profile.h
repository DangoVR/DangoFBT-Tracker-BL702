#pragma once

// Shared by the tracker, on-device benchmark and host replay.
#include <vqf.h>

static inline void vqf_tracker_params(vqf_params_t *p)
{
	init_params(p);
	p->tauAcc = 3.294f;
	p->biasClip = 5.0f;
	p->biasForgettingTime = 235.58f;
	p->biasSigmaInit = 0.6585f;
	p->biasSigmaMotion = 0.1118f;
	p->biasSigmaRest = 0.0028f;
	p->biasVerticalForgettingFactor = 0.0003f;
	p->motionBiasEstEnabled = true;
	p->restBiasEstEnabled = true;
	p->restFilterTau = 2.278f;
	p->restMinT = 0.118f;
	p->restThGyr = 0.486f;
	p->restThAcc = 0.186f;
	p->magDistRejectionEnabled = true;
	p->tauMag = 9.0f;
	p->magCurrentTau = 0.20f;
	p->magNormTh = 0.10f;
	p->magDipTh = 5.0f;
	p->magRefTau = 10.0f;
	p->magNewTime = 15.0f;
	p->magNewFirstTime = 5.0f;
	p->magNewMinGyr = 10.0f;
	p->magMinUndisturbedTime = 0.5f;
	p->magMaxRejectionTime = 60.0f;
	p->magRejectionFactor = 1000.0f;
}
