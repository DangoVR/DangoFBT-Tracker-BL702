/*
 * Devicetree macros for the BL702 port. Nodes are tokens (DT_N_ALIAS_x, DT_N_NODELABEL_x,
 * DT_N_CHOSEN_x, DT_N_PATH_x); the board's zc_devicetree.h describes them with:
 *   ZC_DT_OKAY_<node>                    1 if the node exists with status okay
 *   ZC_DT_HAS_<node>__<prop>             1 if the property exists
 *   ZC_DT_PROP_<node>__<prop>            property value
 *   ZC_DT_LEN_<node>__<prop>             property length (arrays / phandle-arrays)
 *   ZC_DT_TOK_<node>__<prop>             string property as a token (DT_STRING_TOKEN)
 *   ZC_DT_GPIO_PIN_<node>__<prop>_<idx>  / ZC_DT_GPIO_FLAGS_<node>__<prop>_<idx>
 *   ZC_DT_REG_<node>, ZC_DT_BUS_<node>   reg address and parent bus node
 *   ZC_DT_COMPAT_<node>__<compat>        1 if the node has that compatible
 * Anything undefined reads as absent.
 */
#ifndef ZCOMPAT_DEVICETREE_H_
#define ZCOMPAT_DEVICETREE_H_
#include <zephyr/sys/util_macro.h>
#include "zc_devicetree.h"

#define DT_NODELABEL(l) DT_N_NODELABEL_##l
#define DT_ALIAS(a) DT_N_ALIAS_##a
#define DT_CHOSEN(c) DT_N_CHOSEN_##c
#define DT_PATH(p, ...) DT_N_PATH_##p
#define DT_INST(inst, compat) DT_N_INST_##inst##_##compat
#define DT_PARENT(node) Z_DT_X2(ZC_DT_PARENT_, node)
#define DT_BUS(node) Z_DT_X2(ZC_DT_BUS_, node)
#define DT_ROOT DT_N_ROOT

/* token pasting after expanding node macros */
#define Z_DT_X2_(a, b) a##b
#define Z_DT_X2(a, b) Z_DT_X2_(a, b)
#define Z_DT_NP_(pre, node, prop) pre##node##__##prop
#define Z_DT_NP(pre, node, prop) Z_DT_NP_(pre, node, prop)
#define Z_DT_NPI_(pre, node, prop, idx) pre##node##__##prop##_##idx
#define Z_DT_NPI(pre, node, prop, idx) Z_DT_NPI_(pre, node, prop, idx)

#define Z_DT_OK(node) IS_ENABLED(Z_DT_X2(ZC_DT_OKAY_, node))
#define DT_NODE_EXISTS(node) Z_DT_OK(node)
#define DT_NODE_HAS_STATUS(node, status) Z_DT_OK(node)
#define DT_NODE_HAS_STATUS_OKAY(node) Z_DT_OK(node)
#define DT_HAS_CHOSEN(c) Z_DT_OK(DT_CHOSEN(c))
#define DT_HAS_ALIAS(a) Z_DT_OK(DT_ALIAS(a))
#define DT_SAME_NODE(a, b) 0

#define DT_NODE_HAS_PROP(node, prop) IS_ENABLED(Z_DT_NP(ZC_DT_HAS_, node, prop))
#define DT_PROP(node, prop) Z_DT_NP(ZC_DT_PROP_, node, prop)
#define DT_PROP_OR(node, prop, default_value)                                                                     \
    COND_CODE_1(DT_NODE_HAS_PROP(node, prop), (DT_PROP(node, prop)), (default_value))
#define DT_PROP_LEN(node, prop) Z_DT_NP(ZC_DT_LEN_, node, prop)
#define DT_PROP_LEN_OR(node, prop, default_value)                                                                 \
    COND_CODE_1(DT_NODE_HAS_PROP(node, prop), (DT_PROP_LEN(node, prop)), (default_value))
#define DT_STRING_TOKEN(node, prop) Z_DT_NP(ZC_DT_TOK_, node, prop)
#define DT_ENUM_IDX_OR(node, prop, default_value) (default_value)
#define DT_REG_ADDR(node) Z_DT_X2(ZC_DT_REG_, node)

#define DT_NODE_HAS_COMPAT(node, compat) IS_ENABLED(Z_DT_NP(ZC_DT_COMPAT_, node, compat))
#define DT_HAS_COMPAT_STATUS_OKAY(compat) 0
#define DT_ANY_INST_ON_BUS_STATUS_OKAY(bus) 0
#define DT_NUM_INST_STATUS_OKAY(compat) 0
#define DT_SPI_DEV_HAS_CS_GPIOS(node) 0
#define DT_FOREACH_STATUS_OKAY(compat, fn)
#define DT_INST_FOREACH_STATUS_OKAY(fn)
#define DT_FOREACH_CHILD(node, fn)
#define DT_FOREACH_CHILD_STATUS_OKAY(node, fn)

/* GPIO properties */
#define DT_GPIO_PIN_BY_IDX(node, prop, idx) Z_DT_NPI(ZC_DT_GPIO_PIN_, node, prop, idx)
#define DT_GPIO_FLAGS_BY_IDX(node, prop, idx) Z_DT_NPI(ZC_DT_GPIO_FLAGS_, node, prop, idx)
#define DT_GPIO_PIN(node, prop) DT_GPIO_PIN_BY_IDX(node, prop, 0)
#define DT_GPIO_FLAGS(node, prop) DT_GPIO_FLAGS_BY_IDX(node, prop, 0)
#define DT_GPIO_CTLR(node, prop) DT_N_NODELABEL_gpio0

#endif
