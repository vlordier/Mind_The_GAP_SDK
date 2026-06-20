#!/usr/bin/env python3
"""Patch NNA custom ISA extensions into the GAP SDK ISS tree."""
import sys, os, shutil

SDK = '/opt/gap_sdk'
SRC = '/opt/mind_the_gap/sim/gvsoc-source'

# Copy rvXnna.hpp
shutil.copy2(f'{SRC}/models/cpu/iss/include/rvXnna.hpp',
             f'{SDK}/gvsoc/gvsoc/models/cpu/iss/include/')

# Copy isa_riscv_gen.py (includes nna_ext + RRE format)
shutil.copy2(f'{SRC}/models/cpu/iss/isa_gen/isa_riscv_gen.py',
             f'{SDK}/gvsoc/gvsoc/models/cpu/iss/isa_gen/')

# Patch iss.hpp to include rvXnna.hpp
hpp_path = f'{SDK}/gvsoc/gvsoc/models/cpu/iss/include/iss.hpp'
with open(hpp_path) as f:
    c = f.read()
if '#include "rvXnna.hpp"' not in c:
    c = c.replace('#include "rnnext.hpp"', '#include "rnnext.hpp"\n#include "rvXnna.hpp"')
    with open(hpp_path, 'w') as f:
        f.write(c)

# Patch gap9_cores.py to add nna_ext ISA tree
cores_path = f'{SDK}/gvsoc/gvsoc_gap/models/gap9/cpu/iss/gap9_cores.py'
with open(cores_path) as f:
    c = f.read()
if 'IsaDecodeTree("nna"' not in c:
    c = c.replace('IsaDecodeTree("int64"', 'IsaDecodeTree("nna", [nna_ext]),\n    IsaDecodeTree("int64"')
    with open(cores_path, 'w') as f:
        f.write(c)

print("NNA ISA extensions patched into SDK ISS")