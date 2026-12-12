// =============================================================================
// calcDist_best_directives_unroll2.cpp   Exercise 1C - best_directives, 2 movies/cycle
// Top: calcDistancesHW | float datapath | code of 01/calcDist.cpp (unchanged)
// -----------------------------------------------------------------------------
// Goal       : same as calcDist_best_directives.cpp (minimum latency @ 10 ns,
//              only pragmas), but COMPUTE_DISTS handles 2 movies per cycle.
// Base       : calcDist_best_directives
// Directives (added to the base):
//   COMPUTE_DISTS : UNROLL factor=2 (kept with PIPELINE II=1)
//                   -> rows i and i+1 every cycle, 512 iterations instead of 1024
//   diff          : BIND_OP op=fsub impl=fabric
//                   -> the fsubs go to LUTs so the doubled datapath fits in DSPs
// Why no extra BRAM:
//   Every data_hw_tmp partition (one column, 1024 x 32 bit = 32 Kbit) already
//   takes 2 BRAM_18K, i.e. a memory with two 32-bit ports. The base reads one
//   word per partition per cycle; here two words (rows i and i+1) are read, so
//   the tool uses the second port (ram_2p instead of ram_1p) with the same
//   BRAM count. dists_hw_tmp is cyclic 4, so i and i+1 are in different banks.
//   The two sums are independent, and 1024 is even (no remainder logic).
// Cost (approx., Vitis defaults on UltraScale+: fsub/fadd 2 DSP, fmul 3 DSP):
//   base                     : 32 fsub + 32 fmul + 32 fadd     ~224 DSP (~62%)
//   unroll 2, all on DSPs    : 64 fsub + 64 fmul + 64 fadd     ~448 DSP (~124%)
//                              -> does not fit in the 360 DSPs of the xczu3eg
//   this file (fsub fabric)  : 64 fmul + 64 fadd on DSPs       ~320 DSP (~89%)
//                              + 64 fsub on fabric             +~15-25K LUT
// Expected   : COMPUTE ~512 + depth instead of ~1024 + depth, so the total
//              goes from ~9.6K to ~9.1K cycles (~5%). LOAD (~8.2K) is bound by
//              the AXI bandwidth and does not change.
// Check      : in the report, DSP and LUT must stay below 100%. If DSP is still
//              too high, also add
//                #pragma HLS BIND_OP variable=sum op=fadd impl=fabric
//              (~192 DSP, but LUT rises by a further ~15-25K, close to the limit).
// Pareto     : none (best/ only)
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
#pragma HLS UNROLL factor=2
		float sum = 0.0, diff = 0.0;
#pragma HLS BIND_OP variable=diff op=fsub impl=fabric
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
