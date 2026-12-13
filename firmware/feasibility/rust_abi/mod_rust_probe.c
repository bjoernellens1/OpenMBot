#include <stdint.h>

#include "py/runtime.h"

extern uint32_t openmbot_rust_mix(uint32_t value, uint32_t seed);

static mp_obj_t rust_probe_mix(mp_obj_t value_obj, mp_obj_t seed_obj) {
    uint32_t value = (uint32_t)mp_obj_get_int_truncated(value_obj);
    uint32_t seed = (uint32_t)mp_obj_get_int_truncated(seed_obj);
    return mp_obj_new_int_from_uint(openmbot_rust_mix(value, seed));
}
static MP_DEFINE_CONST_FUN_OBJ_2(rust_probe_mix_obj, rust_probe_mix);

static const mp_rom_map_elem_t rust_probe_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_rust_probe) },
    { MP_ROM_QSTR(MP_QSTR_mix), MP_ROM_PTR(&rust_probe_mix_obj) },
};
static MP_DEFINE_CONST_DICT(rust_probe_globals, rust_probe_globals_table);

const mp_obj_module_t rust_probe_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&rust_probe_globals,
};

MP_REGISTER_MODULE(MP_QSTR_rust_probe, rust_probe_module);
