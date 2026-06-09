/* Copyright 2026 Litz Lab
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/*
 * Two-Level Adaptive Training Branch Predictor (PAg variant)
 *
 * Based on: Yeh, Tse-Yu, and Yale N. Patt. "Two-level adaptive training branch
 * prediction." MICRO 1991.
 *
 * Level 1: Branch History Table (BHT) — one local history register per branch
 *          address, tracking the last TWOLEVEL_HIST_LENGTH outcomes.
 * Level 2: Pattern History Table (PHT) — shared 2-bit saturating counters
 *          indexed by the local history register value.
 *
 * Prediction: PHT[BHT[PC]]
 * Update (at resolve): update PHT counter, then shift BHT entry with actual dir.
 */

#include "bp/twolevel.h"

#include <vector>

#include "bp/cbp_to_scarab.h"

extern "C" {
#include "globals/assert.h"
#include "globals/utils.h"

#include "bp/bp.param.h"
#include "core.param.h"

#include "statistics.h"
}

#define PHT_INIT_VALUE (0x1 << (PHT_CTR_BITS - 1)) /* weakly taken */
#define DEBUG(proc_id, args...) _DEBUG(proc_id, DEBUG_BP_DIR, ##args)

namespace {

struct Twolevel_State {
  std::vector<uns32> bht; /* Branch History Table: per-branch local history */
  std::vector<uns8>  pht; /* Pattern History Table: shared saturating counters */
};

std::vector<Twolevel_State> twolevel_state_all_cores;

inline uns32 get_bht_index(const Addr addr) {
  return (addr >> 2) & (TWOLEVEL_BHT_ENTRIES - 1);
}

inline uns32 get_hist_mask() {
  return N_BIT_MASK(TWOLEVEL_HIST_LENGTH);
}

}  // namespace

void bp_twolevel_timestamp(Op* op) {
  (void)op;
}

void bp_twolevel_recover(Recovery_Info* info) {
  (void)info;
}

void bp_twolevel_spec_update(Op* op, Bp_Pred_Level pred_level) {
  (void)op;
  (void)pred_level;
}

void bp_twolevel_retire(Op* op) {
  (void)op;
}

uns8 bp_twolevel_full(Bp_Data* bp_data) {
  (void)bp_data;
  return 0;
}

void bp_twolevel_init() {
  ASSERTM(0, is_power_of_2(TWOLEVEL_BHT_ENTRIES),
          "TWOLEVEL_BHT_ENTRIES must be a power of two\n");
  ASSERTM(0, TWOLEVEL_HIST_LENGTH <= 16,
          "TWOLEVEL_HIST_LENGTH must be <= 16 (PHT would be too large)\n");

  twolevel_state_all_cores.resize(NUM_CORES);
  for (auto& state : twolevel_state_all_cores) {
    /* Paper §4.2: HRT bits initialized to 1's (all-taken history). */
    state.bht.assign(TWOLEVEL_BHT_ENTRIES, (1u << TWOLEVEL_HIST_LENGTH) - 1);
    /* Paper §4.2: PT entries initialized to state 3 (strongly taken) for A2. */
    state.pht.assign(1u << TWOLEVEL_HIST_LENGTH, N_BIT_MASK(PHT_CTR_BITS));
  }
}

uns8 bp_twolevel_pred(Op* op, Bp_Pred_Level pred_level) {
  (void)pred_level;
  if (op->off_path && SPEC_LEVEL < BP_PRED_ONOFF_SPEC_UPDATE_S_ONOFF_N_ON) {
    return op->oracle_info.dir;
  }

  const uns proc_id = op->proc_id;
  const auto& state = twolevel_state_all_cores.at(proc_id);

  const Addr addr = op->inst_info->addr;
  const uns32 bht_idx = get_bht_index(addr);
  const uns32 hist    = state.bht[bht_idx] & get_hist_mask();
  const uns8  ctr     = state.pht[hist];
  const uns8  pred    = ctr >> (PHT_CTR_BITS - 1) & 0x1;

  DEBUG(proc_id, "twolevel pred op_num:%s bht_idx:%u hist:%u pred:%u dir:%u\n",
        unsstr64(op->op_num), bht_idx, hist, pred, op->oracle_info.dir);

  return pred;
}

void bp_twolevel_update(Op* op, Bp_Pred_Level pred_level) {
  (void)pred_level;
  if (op->inst_info->table_info.cf_type != CF_CBR) {
    return;
  }
  if (op->off_path) {
    return;
  }

  const uns proc_id = op->proc_id;
  auto& state = twolevel_state_all_cores.at(proc_id);

  const Addr   addr    = op->inst_info->addr;
  const uns32  bht_idx = get_bht_index(addr);
  const uns32  hist    = state.bht[bht_idx] & get_hist_mask();
  const uns8   actual  = op->oracle_info.dir;
  const uns8   ctr     = state.pht[hist];

  /* Update the PHT saturating counter. */
  if (actual) {
    state.pht[hist] = SAT_INC(ctr, N_BIT_MASK(PHT_CTR_BITS));
  } else {
    state.pht[hist] = SAT_DEC(ctr, 0);
  }

  /* Shift the local history register: append actual outcome at LSB. */
  state.bht[bht_idx] = ((hist << 1) | actual) & get_hist_mask();

  DEBUG(proc_id, "twolevel update op_num:%s bht_idx:%u hist:%u actual:%u new_hist:%u\n",
        unsstr64(op->op_num), bht_idx, hist, actual, state.bht[bht_idx]);
}
