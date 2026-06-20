/*
 * Copyright (C) 2024 GreenWaves Technologies, SAS, ETH Zurich and
 *                    University of Bologna
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Custom RISC-V AI ISA extensions for NNA primitives.
 * These instructions model the NNA accelerator tile-counting and
 * cycle-accounting logic without modifying the actual NNA hardware
 * register state.  Cycle costs are accumulated into the ISS
 * per-instruction performance counter (insn_cycles).
 */

#ifndef __CPU_ISS_RVX_NNA_HPP
#define __CPU_ISS_RVX_NNA_HPP

#include "iss_core.hpp"
#include "isa_lib/int.h"
#include "isa_lib/macros.h"

/**
 * p.oprod rd, rs1, rs2, imm
 * Output-product tile computation.
 * Computes: rd = ceil(rs1/8) * ceil(rs2/8) * ceil(imm/8)
 * Cycle cost: the computed tile count (models NNA tile iteration cost).
 */
static inline iss_insn_t *nna_oprod_exec(iss_t *iss, iss_insn_t *insn)
{
    uint32_t m = REG_GET(0);  // rs1
    uint32_t k = REG_GET(1);  // rs2
    uint32_t n = UIM_GET(0);  // immediate from funct7 (7-bit)
    uint32_t tiles = ((m + 7) / 8) * ((k + 7) / 8) * ((n + 7) / 8);
    iss->cpu.state.insn_cycles += tiles;
    REG_SET(0, tiles);
    return insn->next;
}

/**
 * p.reduce rd, rs1
 * Reduction tree cycle cost.
 * Models log2(rs1) reduction steps: sum/max/min/argmin tree.
 * Cycle cost: ceil(log2(rs1))
 */
static inline iss_insn_t *nna_reduce_exec(iss_t *iss, iss_insn_t *insn)
{
    uint32_t n = REG_GET(0);
    uint32_t cycles = 0;
    while (n > 1) {
        cycles += 1;
        n = (n + 1) / 2;
    }
    iss->cpu.state.insn_cycles += cycles;
    REG_SET(0, cycles);
    return insn->next;
}

/**
 * p.svd rd
 * 3x3 SVD: fixed 100 cycles.
 */
static inline iss_insn_t *nna_svd_exec(iss_t *iss, iss_insn_t *insn)
{
    iss->cpu.state.insn_cycles += 100;
    REG_SET(0, 100);
    return insn->next;
}

/**
 * p.vec rd
 * Element-wise vector operation on 64 elements: 64 cycles.
 */
static inline iss_insn_t *nna_vector_exec(iss_t *iss, iss_insn_t *insn)
{
    iss->cpu.state.insn_cycles += 64;
    REG_SET(0, 64);
    return insn->next;
}

/**
 * p.sort rd
 * Bitonic sort on 64 elements.
 * Cycle cost: (n/2) * log2(n) * (log2(n)+1) / 2 = 672 for n=64.
 */
static inline iss_insn_t *nna_sort_exec(iss_t *iss, iss_insn_t *insn)
{
    uint32_t n = 64;
    uint32_t log2n = 6;  // log2(64)
    uint32_t cycles = (n / 2) * log2n * (log2n + 1) / 2;
    iss->cpu.state.insn_cycles += cycles;
    REG_SET(0, cycles);
    return insn->next;
}

/**
 * p.cordic rd
 * CORDIC on 64 elements, 10 iterations each: 640 cycles.
 */
static inline iss_insn_t *nna_cordic_exec(iss_t *iss, iss_insn_t *insn)
{
    iss->cpu.state.insn_cycles += 640;
    REG_SET(0, 640);
    return insn->next;
}

/**
 * p.fir rd, rs1, rs2
 * FIR filter on N samples with TAPS.
 * Cycle cost: N * TAPS (multiply-accumulate per tap per sample).
 * rs1 = N, rs2 = TAPS.
 */
static inline iss_insn_t *nna_fir_exec(iss_t *iss, iss_insn_t *insn)
{
    uint32_t n = REG_GET(0);     // N samples
    uint32_t taps = REG_GET(1);  // TAPS
    uint32_t cycles = n * taps;
    iss->cpu.state.insn_cycles += cycles;
    REG_SET(0, cycles);
    return insn->next;
}

#endif