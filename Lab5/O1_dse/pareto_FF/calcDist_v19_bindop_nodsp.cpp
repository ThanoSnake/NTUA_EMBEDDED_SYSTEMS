// =============================================================================
// calcDist_v19_bindop_nodsp.cpp             Exercise 1C/1D - design point v19
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp
// -----------------------------------------------------------------------------
// Base       : v17_bindop_fadd_fabric
// Directives : + BIND_OP variable=sq op=fmul impl=nodsp
//              (fsub/fadd stay on fabric as in v17)
// Tests      : DSP <-> LUT trade-off, extreme step: the whole FP datapath in
//              LUT/FF logic (~0 DSP), at about the same latency as v14.
//              LUT usage is the highest of the BIND_OP points; check that the
//              estimate still fits the device (xczu3eg: 70,560 LUTs).
// Code       : "sum += diff * diff" is written as "sq = diff * diff; sum += sq;"
//              because BIND_OP needs a variable that holds the fmul result.
//              Same operations, same float rounding.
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
		float sum = 0.0, diff = 0.0, sq = 0.0;
#pragma HLS BIND_OP variable=diff op=fsub impl=fabric
#pragma HLS BIND_OP variable=sq   op=fmul impl=nodsp
#pragma HLS BIND_OP variable=sum  op=fadd impl=fabric
	COMPUTE_DISTS_J:
		for (int j = 0; j < USERS_NUM; j++){
			diff = data_hw_tmp[i][j] - movie_tmp[j];
			sq = diff * diff;
			sum += sq;
		}
		dists_hw_tmp[i] = sqrt(sum);
	}

WRITE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
#pragma HLS PIPELINE II=1
		dists_hw[i] = dists_hw_tmp[i];
	}
}
