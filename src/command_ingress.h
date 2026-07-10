/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CUBS2_COMMAND_INGRESS_H_
#define CUBS2_COMMAND_INGRESS_H_

#include <csyn/csyn_types.h>

#include "FixedWingOuterLoop.h"

#if defined(CONFIG_CUBS2_COMMAND_INGRESS)
void cubs2_command_ingress_start(void);
void cubs2_command_ingress_apply(FixedWingOuterLoopState *model);
void cubs2_command_ingress_select_manual(const struct csyn_manual_control *physical,
					 struct csyn_manual_control *selected);
#else
static inline void cubs2_command_ingress_start(void)
{
}

static inline void cubs2_command_ingress_apply(FixedWingOuterLoopState *model)
{
	(void)model;
}

static inline void cubs2_command_ingress_select_manual(const struct csyn_manual_control *physical,
						struct csyn_manual_control *selected)
{
	*selected = *physical;
}
#endif

#endif /* CUBS2_COMMAND_INGRESS_H_ */
