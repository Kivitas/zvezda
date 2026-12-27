/* The default configuration, instantiated from the generated zv_config_gen.h
 * (tools/gen_fw_config.py). Build with another generated header on the include
 * path first (CMake -DZV_CONFIG_DIR=...) to select a different thermal config. */
#include "zv_supervisor.h"
#include "zv_config_gen.h"

const zv_config_t zv_config_default = ZV_CFG_INIT;

/* The generated config must fit the compile-time limits, and one call's worst-case
 * output (6 + 4 * n_groups, see zv_supervisor.h) must fit an output buffer. */
typedef char zv_cfg_fits_nodes[(ZV_CFG_N_NODES <= ZV_MAX_NODES) ? 1 : -1];
typedef char zv_cfg_fits_groups[(ZV_CFG_N_GROUPS <= ZV_MAX_GROUPS) ? 1 : -1];
typedef char zv_cfg_fits_sources[(ZV_CFG_N_SOURCES <= ZV_MAX_SOURCES) ? 1 : -1];
typedef char zv_cfg_fits_outbuf[(ZV_MAX_OUT >= 6 + 4 * ZV_CFG_N_GROUPS) ? 1 : -1];
