// =============================================================================
// calcDist_best_directives.cpp              Exercise 1C - fastest, directives only
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp (unchanged)
// -----------------------------------------------------------------------------
// Goal       : minimum latency @ 10 ns, resources are not a concern, the code
//              stays exactly as given (only pragmas).
// Base       : v14_load_unroll4
// Directives :
//   data_hw_tmp  : ARRAY_PARTITION complete dim=2  -> 32 reads/cycle in COMPUTE
//   movie_tmp    : ARRAY_PARTITION complete        -> 32 registers
//   dists_hw_tmp : ARRAY_PARTITION cyclic factor=4 -> 4 reads/cycle in WRITE
//   LOAD_DATA_HW_TMP_J : PIPELINE II=1 + UNROLL factor=4 -> 128-bit beats, ~8K
//   LOAD_MOVIE_TMP     : UNROLL (full)                    -> a few cycles
//   COMPUTE_DISTS      : PIPELINE II=1 (inner fully unrolled) -> ~1K + depth
//   WRITE_DISTS        : PIPELINE II=1 + UNROLL factor=4 -> 128-bit beats, ~256
// Expected   : LOAD (~8.2K) + COMPUTE (~1K + pipeline depth) + WRITE (~0.3K).
//              LOAD is bound by the AXI bandwidth (32768 floats / 4 per beat);
//              the phases run one after the other because the code keeps the
//              whole dataset in data_hw_tmp before computing. The adder chain
//              (32 fadds in order) only adds pipeline depth, not II.
//              Directives cannot overlap the phases here (DATAFLOW would need
//              single-producer/single-consumer buffers; data_hw_tmp is read by
//              both LOAD_MOVIE_TMP and COMPUTE_DISTS).
//              See calcDist_best_restructured.cpp for the version that does.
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
#pragma HLS ARRAY_PARTITION variable=data_hw_tmp  type=complete dim=2
#pragma HLS ARRAY_PARTITION variable=movie_tmp    type=complete dim=1
#pragma HLS ARRAY_PARTITION variable=dists_hw_tmp type=cyclic factor=4 dim=1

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
#pragma HLS UNROLL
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
#pragma HLS UNROLL factor=4
		dists_hw[i] = dists_hw_tmp[i];
	}
}
