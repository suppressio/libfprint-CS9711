/*
 * Chipsailing CS9711Fingprint driver
 *
 * Modified based on driver vfs301* so keeping original notice:
 *
 * Copyright (c) 2011-2012 Andrej Krutak <dev@andree.sk>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#pragma once

#include "fpi-usb-transfer.h"
#include "fpi-image-device.h"

#define CS9711_WIDTH 68
#define CS9711_HEIGHT 118

#define CS9711_FRAME_SIZE (CS9711_WIDTH * CS9711_HEIGHT)

typedef enum
{
  CS9711_DEACTIVATE_COMPLETE,
  CS9711_DEACTIVATE_WAIT_FOR_RESET,
  CS9711_DEACTIVATE_STOP_SCAN,
} Cs9711DeactivateAction;

Cs9711DeactivateAction   cs9711_deactivate_action    (gboolean scan_resetting,
                                                      gboolean scan_ssm_active);
gboolean                 cs9711_init_should_drain    (gsize    actual_length,
                                                      guint    drain_reads_done);
gboolean                 cs9711_init_should_resend   (const GError *error,
                                                      guint         drain_reads_done,
                                                      gboolean      already_resent);
gboolean                 cs9711_scan_timeout_should_rearm (const GError *error,
                                                           gboolean      deactivating);
guint                    cs9711_scan_delay           (gint64 now,
                                                      gint64 last_image);

struct _FpDeviceCs9711
{
  FpImageDevice parent;

  FpiSsm       *scan_ssm;
  GCancellable *scan_cancellable;
  gint          scan_pending;
  GError       *scan_error;
  gboolean      needs_reset;
  gboolean      scan_resetting;
  gboolean      deactivating;
  gboolean      scan_rearm;
  guint         init_drain_reads;
  gboolean      init_resent;
  gint64        last_image_time;

  unsigned char image_buffer[CS9711_FRAME_SIZE];
};

G_DECLARE_FINAL_TYPE (FpDeviceCs9711, fpi_device_cs9711, FPI, DEVICE_CS9711, FpImageDevice)
