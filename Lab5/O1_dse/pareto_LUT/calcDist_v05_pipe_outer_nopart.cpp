// =============================================================================
// calcDist_v05_pipe_outer_nopart.cpp        Exercise 1C/1D - design point v05
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp
// -----------------------------------------------------------------------------
// Base       : v01_pipe_inner (LOAD / LOAD_MOVIE / WRITE loops unchanged)
// Directives : COMPUTE_DISTS (outer) : PIPELINE II=1
//                -> COMPUTE_DISTS_J is fully unrolled automatically
//              no ARRAY_PARTITION
// Tests      : moving the pipeline to the outer loop removes the recurrence
//              problem (each movie has its own sum, movies overlap in the
//              pipeline). Now memory ports are the limit: 32 reads of
//              data_hw_tmp and of movie_tmp per iteration from 2-port BRAMs
//              -> expected II = 16.
// Pareto     : LUT, FF, DSP, BRAM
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
#pragma HLS PIPELINE II=1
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
