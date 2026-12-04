/** \file   settings_ultimateuci.c
 * \brief   Settings widget for the Ultimate Command Interface
 *
 * \author  David Carlin <dcarlin@apache.org>
 */

/*
 * $VICERES UltimateUCI              x64 x64sc xscpu64 x128
 * $VICERES UltimateUCIFirmware      x64 x64sc xscpu64 x128
 * $VICERES UltimateUCIRealTiming    x64 x64sc xscpu64 x128
 * $VICERES UltimateUCIInterfaces    x64 x64sc xscpu64 x128
 * $VICERES UltimateUCIAllow         x64 x64sc xscpu64 x128
 */

/*
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#include "vice.h"
#include <gtk/gtk.h>

#include "resources.h"
#include "vice_gtk3.h"

#include "settings_ultimateuci.h"

static const vice_gtk3_combo_entry_int_t firmwares[] = {
    { "Released firmware (C64 Ultimate 1.2.1, Ultimate II+ 3.15a)", 0 },
    { "Development source (git 40188c7, 2026-11-22)",              1 },
    VICE_GTK3_COMBO_ENTRY_INT_LIST_END
};

static const vice_gtk3_combo_entry_int_t interfaces[] = {
    { "Ethernet",         0 },
    { "Wi-Fi",            2 },    /* (the Ethernet interface is reported, without an address) */
    { "Ethernet + Wi-Fi", 1 },
    VICE_GTK3_COMBO_ENTRY_INT_LIST_END
};

static GtkWidget *add_label(GtkWidget *grid, const char *text, int row)
{
    GtkWidget *label = gtk_label_new(text);
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row, 1, 1);
    return label;
}

/** \brief  Create the settings widget for the Ultimate Command Interface */
GtkWidget *settings_ultimateuci_widget_create(GtkWidget *parent)
{
    GtkWidget *grid;
    GtkWidget *enable;
    GtkWidget *firmware;
    GtkWidget *timing;
    GtkWidget *ifaces;
    GtkWidget *allow;
    GtkWidget *help;

    grid = gtk_grid_new();
    gtk_grid_set_column_spacing(GTK_GRID(grid), 8);
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);

    enable = vice_gtk3_resource_check_button_new("UltimateUCI",
            "Enable the Ultimate Command Interface ($DF1C-$DF1F: network, HTTP, clock)");
    timing = vice_gtk3_resource_check_button_new("UltimateUCIRealTiming",
            "Match real hardware timing (off: no added delays)");
    gtk_grid_attach(GTK_GRID(grid), enable, 0, 0, 2, 1);
    gtk_grid_attach(GTK_GRID(grid), timing, 0, 1, 2, 1);

    add_label(grid, "Behave like", 2);
    firmware = vice_gtk3_resource_combo_int_new("UltimateUCIFirmware", firmwares);
    gtk_grid_attach(GTK_GRID(grid), firmware, 1, 2, 1, 1);

    add_label(grid, "Network interfaces", 3);
    ifaces = vice_gtk3_resource_combo_int_new("UltimateUCIInterfaces", interfaces);
    gtk_grid_attach(GTK_GRID(grid), ifaces, 1, 3, 1, 1);

    add_label(grid, "Outbound allow list", 4);
    allow = vice_gtk3_resource_entry_new("UltimateUCIAllow");
    gtk_widget_set_hexpand(allow, TRUE);
    gtk_grid_attach(GTK_GRID(grid), allow, 1, 4, 1, 1);
    help = gtk_label_new("Comma-separated IPv4 addresses or CIDR ranges, e.g. 127.0.0.1, 192.168.1.0/24."
                         " Empty: any host");
    gtk_widget_set_halign(help, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), help, 1, 5, 1, 1);

    gtk_widget_show_all(grid);
    return grid;
}
