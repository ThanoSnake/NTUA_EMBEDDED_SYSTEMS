// =============================================================================
// calcDist_best_restructured.cpp     Exercise 1C - fastest, code + directives
// Top: calcDistancesHW | float datapath | same signature, same INTERFACE pragmas
// -----------------------------------------------------------------------------
// Goal  : minimum latency @ 10 ns, resources are not a concern, the code may
//         change (calcDist.h, testbench and host code stay as they are).
//
// Why   : the kernel is bound by the AXI read bandwidth: 32768 floats over a
//         128-bit port = 8192 beats, so at least ~8.2K cycles. best_directives
//         pays LOAD (~8.2K) + COMPUTE (~1K + depth) + WRITE (~0.3K) one after
//         the other, because the original code buffers the whole dataset
//         (1 Mbit in BRAM) before computing anything.
//
// How   : three tasks run concurrently under DATAFLOW and talk through FIFOs:
//   read_data   : row MOVIE_ID first, then the whole dataset, one 128-bit beat
//                 (4 floats) per cycle                              -> rows
//   compute     : keeps the query row in registers, then one movie every
//                 8 cycles (8 beats): 32 fsub/fmul + a balanced adder tree
//                 (5 levels instead of a 32-long fadd chain), sqrtf -> dists
//   write_dists : streams the 1024 distances back to DDR
//   -> latency ~ read time (~8.2K) + pipeline fill, no 1 Mbit buffer
//      (BRAM ~ only the m_axi adapters), and with II=8 the FP operators are
//      shared by 8 operations (~1/8 of the DSPs of best_directives).
//
// Notes :
//   * The adder tree sums in a different order than the SW reference, so the
//     results can differ by ~1e-6 (float rounding); the testbench tolerance
//     is 1e-3, so C simulation must still pass.
//   * Both m_axi ports stay on bundle=gmem, so the Vivado block design does not
//     change. read_data only reads and write_dists only writes, so they use
//     the independent AXI read/write channels of the same adapter.
//     If the tool refuses a shared bundle in the DATAFLOW region, move
//     dists_hw to bundle=gmem1 (then Run Connection Automation in Vivado).
// =============================================================================

#include <math.h>
#include <hls_stream.h>
#include "calcDist.h"

#define VEC           4                    // floats per 128-bit AXI beat
#define BEATS_PER_ROW (USERS_NUM / VEC)    // 8 beats per movie row
#define LOG2_USERS    5                    // log2(USERS_NUM), adder-tree levels

static_assert(USERS_NUM % VEC == 0, "USERS_NUM must be a multiple of 4");
static_assert((1 << LOG2_USERS) == USERS_NUM, "adder tree assumes USERS_NUM == 2^LOG2_USERS");

struct beat_t {
	float d[VEC];
};

// ---------------------------------------------------------------- read task
static void read_data(float *data_hw, hls::stream<beat_t> &rows)
{
#pragma HLS INLINE off

READ_QUERY_ROW:		// 8 beats: the query movie, needed before any distance
	for (int b = 0; b < BEATS_PER_ROW; b++) {
#pragma HLS PIPELINE II=1
		beat_t v;
		for (int u = 0; u < VEC; u++) {
#pragma HLS UNROLL
			v.d[u] = data_hw[MOVIE_ID * USERS_NUM + b * VEC + u];
		}
		rows.write(v);
	}

READ_ALL_ROWS:		// 8192 beats: the whole dataset, one long burst
	for (int b = 0; b < MOVIES_NUM * BEATS_PER_ROW; b++) {
#pragma HLS PIPELINE II=1
		beat_t v;
		for (int u = 0; u < VEC; u++) {
#pragma HLS UNROLL
			v.d[u] = data_hw[b * VEC + u];
		}
		rows.write(v);
	}
}

// ------------------------------------------------------------- compute task
static void compute(hls::stream<beat_t> &rows, hls::stream<float> &dists)
{
#pragma HLS INLINE off

	float movie_tmp[USERS_NUM];
#pragma HLS ARRAY_PARTITION variable=movie_tmp type=complete dim=1

LOAD_MOVIE_TMP:
	for (int b = 0; b < BEATS_PER_ROW; b++) {
#pragma HLS PIPELINE II=1
		beat_t v = rows.read();
		for (int u = 0; u < VEC; u++) {
#pragma HLS UNROLL
			movie_tmp[b * VEC + u] = v.d[u];
		}
	}

COMPUTE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
#pragma HLS PIPELINE II=8
		// II = BEATS_PER_ROW: one movie per 8 cycles = the rate of the AXI read
		float sq[USERS_NUM];
#pragma HLS ARRAY_PARTITION variable=sq type=complete dim=1

	COMPUTE_DISTS_J:
		for (int b = 0; b < BEATS_PER_ROW; b++) {
			beat_t v = rows.read();
			for (int u = 0; u < VEC; u++) {
				float diff = v.d[u] - movie_tmp[b * VEC + u];
				sq[b * VEC + u] = diff * diff;
			}
		}

	REDUCE_TREE:		// 16 + 8 + 4 + 2 + 1 adds, 5 levels deep
		for (int lvl = 0; lvl < LOG2_USERS; lvl++) {
			for (int k = 0; k < USERS_NUM / 2; k++) {
				if (k < ((USERS_NUM / 2) >> lvl))
					sq[k] = sq[k] + sq[k + ((USERS_NUM / 2) >> lvl)];
			}
		}

		dists.write(sqrtf(sq[0]));
	}
}

// --------------------------------------------------------------- write task
static void write_dists(hls::stream<float> &dists, float *dists_hw)
{
#pragma HLS INLINE off

WRITE_DISTS:
	for (int i = 0; i < MOVIES_NUM; i++) {
#pragma HLS PIPELINE II=1
		dists_hw[i] = dists.read();
	}
}

// ------------------------------------------------------------------ top level
void calcDistancesHW(float *data_hw, float *dists_hw)
{

//  the depth below fixes that so C/RTL co-simulation transfers the whole array)
#pragma HLS INTERFACE mode=m_axi port=data_hw  offset=slave bundle=gmem depth=32768 max_widen_bitwidth=128
#pragma HLS INTERFACE mode=m_axi port=dists_hw offset=slave bundle=gmem depth=1024  max_widen_bitwidth=128
#pragma HLS INTERFACE mode=s_axilite port=return

#pragma HLS DATAFLOW

	hls::stream<beat_t> rows("rows");
	hls::stream<float>  dists("dists");
#pragma HLS STREAM variable=rows  depth=32
#pragma HLS STREAM variable=dists depth=16

	read_data(data_hw, rows);
	compute(rows, dists);
	write_dists(dists, dists_hw);
}
