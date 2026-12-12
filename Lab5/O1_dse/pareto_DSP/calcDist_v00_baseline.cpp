// =============================================================================
// calcDist_v00_baseline.cpp                 Exercise 1C/1D - design point v00
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp
// -----------------------------------------------------------------------------
// Base       : -
// Directives : none (only the original INTERFACE pragmas)
// Tests      : unoptimized reference (same design as 1A/1B). With
//              syn.compile.pipeline_loops=0 nothing is pipelined automatically.
// Pareto     : LUT, FF, DSP, BRAM
// Code       : identical to 01/calcDist.cpp, plus labels on the two inner loops
//              (LOAD_DATA_HW_TMP_J, COMPUTE_DISTS_J) so every report names them
//              the same way.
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

LOAD_DATA_HW_TMP:
	for (int i = 0; i < MOVIES_NUM; i++) {
	LOAD_DATA_HW_TMP_J:
		for (int j = 0; j < USERS_NUM; j++) {
			data_hw_tmp[i][j] = data_hw[i * USERS_NUM + j];
		}
	}

LOAD_MOVIE_TMP:
	for (int i = 0; i < USERS_NUM; i++){
		movie_tmp[i] = data_hw_tmp[MOVIE_ID][i];
	}

COMPUTE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
		float sum = 0.0, diff = 0.0;
	COMPUTE_DISTS_J:
		for (int j = 0; j < USERS_NUM; j++){
			diff = data_hw_tmp[i][j] - movie_tmp[j];
			sum += diff * diff;
		}
		dists_hw_tmp[i] = sqrt(sum);
	}

WRITE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
		dists_hw[i] = dists_hw_tmp[i];
	}
}
