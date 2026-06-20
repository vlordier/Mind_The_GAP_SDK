/*
 * GVSOC NNA accelerator component — cycle-approximate model.
 * Wraps the Rust nna-model static library via C FFI.
 * MMIO register map:
 *   0x00  CTRL:      W: write 1 to execute (captures opcode+args, calls Rust FFI)
 *                    R: 0 = idle, 1 = busy
 *   0x04  STATUS:    R: bit0=done, bit1=error (cleared on next CTRL write)
 *   0x08  OPCODE:    W: primitive opcode (1-22)
 *   0x0C  ARG0..5:   W: primitive arguments (u32 each)
 *   0x24  CYCLES_LO: R: cycle count low 32 bits
 *   0x28  CYCLES_HI: R: cycle count high 32 bits
 */

#include <vp/vp.hpp>
#include <vp/itf/io.hpp>
#include <vp/itf/wire.hpp>
#include <cstring>
#include <cstdint>
// DPI co-simulation path: USE_DPI → Verilated RTL via nna_dpi_wrapper
// Default (no define) → Rust FFI model via mtg_nna_ffi
#ifdef USE_DPI
#  include "nna_dpi_wrapper.h"
#else
#  include "mtg_nna_ffi.h"
#endif

#define NNA_REG_CTRL     0x00
#define NNA_REG_STATUS   0x04
#define NNA_REG_OPCODE   0x08
#define NNA_REG_ARG0     0x0C
#define NNA_REG_ARG1     0x10
#define NNA_REG_ARG2     0x14
#define NNA_REG_ARG3     0x18
#define NNA_REG_ARG4     0x1C
#define NNA_REG_ARG5     0x20
#define NNA_REG_CYCLES_LO 0x24
#define NNA_REG_CYCLES_HI 0x28
#define NNA_REGS_SIZE    0x30

class nna : public vp::component
{
public:
    nna(js::config *config);

    int build();
    void reset(bool active);

    static vp::io_req_status_e req(void *__this, vp::io_req *req);

private:
    uint32_t reg_ctrl;
    uint32_t reg_opcode;
    uint32_t reg_arg[6];

    vp::trace trace;
    vp::io_slave in;
    vp::wire_master<bool> irq;

    void execute_primitive();
};

nna::nna(js::config *config)
    : vp::component(config)
{
}

int nna::build()
{
    traces.new_trace("trace", &trace, vp::DEBUG);
    in.set_req_meth(&nna::req);
    new_slave_port("input", &in);
    new_master_port("irq", &irq);
    return 0;
}

void nna::reset(bool active)
{
    if (active) {
        reg_ctrl = 0;
        reg_opcode = 0;
        for (int i = 0; i < 6; i++) reg_arg[i] = 0;
#ifdef USE_DPI
        nna_dpi_init();
#else
        mtg_nna_init();
#endif
    }
}

vp::io_req_status_e nna::req(void *__this, vp::io_req *req)
{
    nna *_this = (nna *)__this;
    uint64_t offset = req->get_addr();
    uint8_t *data = req->get_data();
    uint64_t size = req->get_size();

    if (offset + size > NNA_REGS_SIZE)
        return vp::IO_REQ_INVALID;

    if (req->get_is_write()) {
        uint32_t value = 0;
        std::memcpy(&value, data, (size < 4 ? size : 4));

        switch (offset) {
        case NNA_REG_CTRL:
            _this->reg_ctrl = value;
            _this->trace.msg(vp::trace::LEVEL_INFO,
                             "CTRL write: 0x%x (opcode=%u)\n", value, _this->reg_opcode);
            if (value & 1) {
                // Start bit set — execute the primitive
                _this->execute_primitive();
            }
            break;
        case NNA_REG_OPCODE:
            _this->reg_opcode = value;
            break;
        case NNA_REG_ARG0: _this->reg_arg[0] = value; break;
        case NNA_REG_ARG1: _this->reg_arg[1] = value; break;
        case NNA_REG_ARG2: _this->reg_arg[2] = value; break;
        case NNA_REG_ARG3: _this->reg_arg[3] = value; break;
        case NNA_REG_ARG4: _this->reg_arg[4] = value; break;
        case NNA_REG_ARG5: _this->reg_arg[5] = value; break;
        default:
            return vp::IO_REQ_INVALID;
        }
    } else {
        uint32_t value = 0;

        switch (offset) {
        case NNA_REG_CTRL:
            value = _this->reg_ctrl;
            break;
        case NNA_REG_STATUS:
            // bit0 = cycles > 0 (done since init)
#ifdef USE_DPI
            value = (nna_dpi_cycles() > 0) ? 1 : 0;
#else
            value = (mtg_nna_cycles() > 0) ? 1 : 0;
#endif
            break;
        case NNA_REG_OPCODE:
            value = _this->reg_opcode;
            break;
        case NNA_REG_ARG0: value = _this->reg_arg[0]; break;
        case NNA_REG_ARG1: value = _this->reg_arg[1]; break;
        case NNA_REG_ARG2: value = _this->reg_arg[2]; break;
        case NNA_REG_ARG3: value = _this->reg_arg[3]; break;
        case NNA_REG_ARG4: value = _this->reg_arg[4]; break;
        case NNA_REG_ARG5: value = _this->reg_arg[5]; break;
        case NNA_REG_CYCLES_LO:
#ifdef USE_DPI
            value = (uint32_t)(nna_dpi_cycles() & 0xFFFFFFFF);
#else
            value = (uint32_t)(mtg_nna_cycles() & 0xFFFFFFFF);
#endif
            break;
        case NNA_REG_CYCLES_HI:
#ifdef USE_DPI
            value = (uint32_t)(nna_dpi_cycles() >> 32);
#else
            value = (uint32_t)(mtg_nna_cycles() >> 32);
#endif
            break;
        default:
            return vp::IO_REQ_INVALID;
        }

        std::memcpy(data, &value, (size < 4 ? size : 4));
    }

    return vp::IO_REQ_OK;
}

void nna::execute_primitive()
{
    uint64_t a0 = reg_arg[0];
    uint64_t a1 = reg_arg[1];
    uint64_t a2 = reg_arg[2];
    uint64_t a3 = reg_arg[3];
    uint64_t a4 = reg_arg[4];
    uint64_t a5 = reg_arg[5];

    trace.msg(vp::trace::LEVEL_INFO,
              "Executing primitive opcode=%u args=(%lu,%lu,%lu,%lu,%lu,%lu)\n",
              reg_opcode, a0, a1, a2, a3, a4, a5);

    switch (reg_opcode) {
#ifdef USE_DPI
    case  1: nna_dpi_oprod(a0, a1, a2);      break;
    case  2: nna_dpi_reduce(a0);              break;
    case  3: nna_dpi_vector(a0);              break;
    case  4: nna_dpi_lut(a0);                 break;
    case  5: nna_dpi_grid_sample(a0);         break;
    case  6: nna_dpi_scatter_gather(a0);      break;
    case  7: nna_dpi_prefix_scan(a0);          break;
    case  8: nna_dpi_svd_3x3();               break;
    case  9: nna_dpi_isp_pixel(a0);           break;
    case 10: nna_dpi_fft(a0);                 break;
    case 11: nna_dpi_cost_volume(a0, a1, a2); break;
    case 12: nna_dpi_cost_filter(a0, a1, a2, a3); break;
    case 13: nna_dpi_cholesky(a0);            break;
    case 14: nna_dpi_qp_solve(a0, a1, a2);    break;
    case 15: nna_dpi_transform_chain(a0);     break;
    case 16: nna_dpi_jacobian(a0);            break;
    case 17: nna_dpi_fir(a0, a1);             break;
    case 18: nna_dpi_cordic(a0);              break;
    case 19: nna_dpi_dct(a0);                 break;
    case 20: nna_dpi_sort(a0);                break;
    case 21: nna_dpi_online_softmax(a0);      break;
    case 22: nna_dpi_vector_scan(a0, a1);     break;
#else
    case  1: mtg_nna_oprod(a0, a1, a2);      break;
    case  2: mtg_nna_reduce(a0);              break;
    case  3: mtg_nna_vector(a0);              break;
    case  4: mtg_nna_lut(a0);                 break;
    case  5: mtg_nna_grid_sample(a0);         break;
    case  6: mtg_nna_scatter_gather(a0);      break;
    case  7: mtg_nna_prefix_scan(a0);          break;
    case  8: mtg_nna_svd_3x3();               break;
    case  9: mtg_nna_isp_pixel(a0);           break;
    case 10: mtg_nna_fft(a0);                 break;
    case 11: mtg_nna_cost_volume(a0, a1, a2); break;
    case 12: mtg_nna_cost_filter(a0, a1, a2, a3); break;
    case 13: mtg_nna_cholesky(a0);            break;
    case 14: mtg_nna_qp_solve(a0, a1, a2);    break;
    case 15: mtg_nna_transform_chain(a0);     break;
    case 16: mtg_nna_jacobian(a0);            break;
    case 17: mtg_nna_fir(a0, a1);             break;
    case 18: mtg_nna_cordic(a0);              break;
    case 19: mtg_nna_dct(a0);                 break;
    case 20: mtg_nna_sort(a0);                break;
    case 21: mtg_nna_online_softmax(a0);      break;
    case 22: mtg_nna_vector_scan(a0, a1);     break;
#endif
    default:
        trace.msg(vp::trace::LEVEL_WARNING, "Unknown opcode %u\n", reg_opcode);
        return;
    }

#ifdef USE_DPI
    uint64_t cycles = nna_dpi_cycles();
#else
    uint64_t cycles = mtg_nna_cycles();
#endif
    trace.msg(vp::trace::LEVEL_INFO, "Done. Total cycles: %lu\n", cycles);

    // Assert IRQ to event_unit or core
    irq.sync(true);
}

extern "C" vp::component *vp_constructor(js::config *config)
{
    return new nna(config);
}