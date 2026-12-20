#pragma once
// Compiles the module glue of motion.c to nothing for the host harness.
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef void *mp_obj_t;
typedef double mp_float_t;
typedef struct { int x; } mp_obj_dict_t;
typedef struct { int *base; mp_obj_dict_t *globals; } mp_obj_module_t;
typedef struct { int k, v; } mp_rom_map_elem_t;
extern int mp_type_module;
#define MP_DEFINE_CONST_DICT_HOST
#define MP_ROM_QSTR(x) (x)
#define MP_ROM_PTR(x) 0
#define MP_QSTR___name__ 0
#define MP_QSTR_native_motion 0
#define MP_QSTR_arm 0
#define MP_QSTR_drive 0
#define MP_QSTR_stop 0
#define MP_QSTR_health 0
#define MP_QSTR_watchdog_witness 0
#define MP_ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MICROPY_FLOAT_C_FUN(f) f
#define MP_DEFINE_CONST_FUN_OBJ_0(name, f) int name
#define MP_DEFINE_CONST_FUN_OBJ_1(name, f) int name
#define MP_DEFINE_CONST_FUN_OBJ_3(name, f) int name
#define MP_DEFINE_CONST_DICT(name, tbl) int name
#define MP_REGISTER_MODULE(a, b)
#define mp_const_false 0
#define mp_const_true 0
#define mp_const_none 0
mp_obj_t mp_obj_new_bool(bool v);
mp_obj_t mp_obj_new_int_from_uint(uint32_t v);
mp_obj_t mp_obj_new_tuple(unsigned n, mp_obj_t *items);
mp_float_t mp_obj_get_float(mp_obj_t o);
bool mp_obj_is_true(mp_obj_t o);
