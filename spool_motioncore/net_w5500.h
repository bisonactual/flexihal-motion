// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  net_w5500.h - the A7's network on the W5500's own TCP/IP (net_w5500.c)

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#ifndef _NET_W5500_H_
#define _NET_W5500_H_

#include <stdbool.h>

// In the driver's place of enet_init() (at its point of start-up: the network settings keep their place in the
// settings store) and enet_start().
bool net_w5500_init (void);
bool net_w5500_start (void);
// The module's own settings ($795, $796), allocated after every plugin's: from the end of plugin start-up.
bool net_w5500_settings_init (void);

#endif
