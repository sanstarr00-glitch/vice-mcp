/*
 * ultimate_uci.h - Ultimate Command Interface (network and clock subset) emulation.
 *
 * Written by
 *  David Carlin <dcarlin@apache.org>
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#ifndef VICE_ULTIMATE_UCI_H
#define VICE_ULTIMATE_UCI_H

/** \brief  Create the device's interrupt source and alarm (machine init, before the CPU runs) */
void ultimate_uci_init(void);

/** \brief  Register the command line options (-ultimateuci, ...) */
int ultimate_uci_cmdline_options_init(void);

/** \brief  Register the resources (UltimateUCI, ...) */
int ultimate_uci_resources_init(void);

/** \brief  Free the resources' memory (VICE exits) */
void ultimate_uci_resources_shutdown(void);

/** \brief  Switch the device off (detach all cartridges) */
void ultimate_uci_detach(void);

/** \brief  Machine reset: the interface back to idle, the targets reset */
void ultimate_uci_reset(void);

/** \brief  Is the device on? */
int ultimate_uci_cart_enabled(void);

struct snapshot_s;

/** \brief  Write the ULTIMATEUCI snapshot module */
int ultimate_uci_snapshot_write_module(struct snapshot_s *s);

/** \brief  Read the ULTIMATEUCI snapshot module: the device on again, idle, with no host connections */
int ultimate_uci_snapshot_read_module(struct snapshot_s *s);

#endif
