// =============================================================================
// calcDist_v17_bindop_fadd_fabric.cpp       Exercise 1C/1D - design point v17
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp
// -----------------------------------------------------------------------------
// Base       : v14_load_unroll4
// Directives : + BIND_OP variable=diff op=fsub impl=fabric
//              + BIND_OP variable=sum  op=fadd impl=fabric
// Tests      : DSP <-> LUT trade-off at (almost) the same latency. The 32 fsub
//              and 32 fadd of the unrolled COMPUTE_DISTS move from DSP-based
//              cores to LUT/FF logic; only fmul keeps using DSPs.
//              Latency can change slightly (fabric cores may have a different
//              latency -> deeper/shallower COMPUTE pipeline).
// Pareto     : LUT, FF, DSP
// =============================================================================

#include <math.h>
#include "calcDist.h"

void calcDistancesHW(float *data_hw, float *dists_hw)
{

//  the depth below fixes that so C/RTL co-simulation transfers the whole array)
#pragma HLS INTERFACE mode=m_axi port=data_hw  offset=slave bundle=gmem depth=32768 max_widen_bitwidth=128
#pragma HLS INTERFACE mode=m_axi port=dists_hw offset=slave bundle=gmem depth=1024  max_widen_bitwidth=128
#pragma HLS INTERFACE mode=s_axilite port=return

	float data_hw_tmp[MOVIES_NUM][USERS_NUM];
	float movie_tmp[USERS_NUM];
	float dists_hw_tmp[MOVIES_NUM];
#pragma HLS ARRAY_PARTITION variable=data_hw_tmp type=complete dim=2
#pragma HLS ARRAY_PARTITION variable=movie_tmp   type=complete dim=1

LOAD_DATA_HW_TMP:
	for (int i = 0; i < MOVIES_NUM; i++) {
	LOAD_DATA_HW_TMP_J:
		for (int j = 0; j < USERS_NUM; j++) {
#pragma HLS PIPELINE II=1
#pragma HLS UNROLL factor=4
			data_hw_tmp[i][j] = data_hw[i * USERS_NUM + j];
		}
	}

LOAD_MOVIE_TMP:
	for (int i = 0; i < USERS_NUM; i++){
#pragma HLS PIPELINE II=1
		movie_tmp[i] = data_hw_tmp[MOVIE_ID][i];
	}

COMPUTE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
#pragma HLS PIPELINE II=1
		float sum = 0.0, diff = 0.0;
#pragma HLS BIND_OP variable=diff op=fsub impl=fabric
#pragma HLS BIND_OP variable=sum  op=fadd impl=fabric
	COMPUTE_DISTS_J:
		for (int j = 0; j < USERS_NUM; j++){
			diff = data_hw_tmp[i][j] - movie_tmp[j];
			sum += diff * diff;
		}
		dists_hw_tmp[i] = sqrt(sum);
	}

WRITE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
#pragma HLS PIPELINE II=1
		dists_hw[i] = dists_hw_tmp[i];
	}
}
