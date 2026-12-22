/*
 * Copyright (C) 2026 AkosCz
 * Copyright (C) 2026 Suppressio
 * SPDX-License-Identifier: LGPL-2.1-or-later
 */

#include <glib.h>

#include "drivers/cs9711/cs9711.h"

static void
test_deactivate_action (void)
{
  /* Reset in flight: always wait, it must reach the device before the
   * interface closes, or the sensor keeps scanning and queues stale data. */
  g_assert_cmpint (cs9711_deactivate_action (TRUE, TRUE), ==,
                   CS9711_DEACTIVATE_WAIT_FOR_RESET);
  g_assert_cmpint (cs9711_deactivate_action (TRUE, FALSE), ==,
                   CS9711_DEACTIVATE_WAIT_FOR_RESET);

  /* A running scan ssm must be stopped before completing deactivation. */
  g_assert_cmpint (cs9711_deactivate_action (FALSE, TRUE), ==,
                   CS9711_DEACTIVATE_STOP_SCAN);

  /* Nothing pending: complete right away. */
  g_assert_cmpint (cs9711_deactivate_action (FALSE, FALSE), ==,
                   CS9711_DEACTIVATE_COMPLETE);
}

static void
test_init_should_drain (void)
{
  /* A stale 8000-byte image packet is drained and the read retried. */
  g_assert_true (cs9711_init_should_drain (8000, 0));
  g_assert_true (cs9711_init_should_drain (8000, 1));

  /* An image is sent as an 8000-byte block followed by a 24-byte one: the
   * second block is stale too, whether or not the first was still queued. */
  g_assert_true (cs9711_init_should_drain (24, 1));
  g_assert_true (cs9711_init_should_drain (24, 0));

  /* Only so many drain attempts, then fail as before. */
  g_assert_false (cs9711_init_should_drain (8000, 2));
  g_assert_false (cs9711_init_should_drain (24, 2));
  g_assert_false (cs9711_init_should_drain (8000, 3));

  /* Other unexpected sizes are not stale images, do not retry them. */
  g_assert_false (cs9711_init_should_drain (8, 0));
  g_assert_false (cs9711_init_should_drain (0, 0));
  g_assert_false (cs9711_init_should_drain (8024, 0));
}

static void
test_init_should_resend (void)
{
  GError *timeout = g_error_new (G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT,
                                 "no reply");
  GError *io = g_error_new (G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_IO, "io");

  /* No reply after draining a stale image: ask again, but only once. */
  g_assert_true (cs9711_init_should_resend (timeout, 2, FALSE));
  g_assert_false (cs9711_init_should_resend (timeout, 2, TRUE));

  /* Nothing was drained, or a different error: fail as before. */
  g_assert_false (cs9711_init_should_resend (timeout, 0, FALSE));
  g_assert_false (cs9711_init_should_resend (io, 2, FALSE));

  g_error_free (timeout);
  g_error_free (io);
}

static void
test_scan_timeout_should_rearm (void)
{
  GError *timeout = g_error_new (G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT,
                                 "finger wait expired");
  GError *cancelled = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "cancelled");
  GError *io = g_error_new (G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_IO, "io");
  GError *proto = g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID, "proto");

  /* The finger-wait read expired while the operation is still running:
   * reset the reader and arm the scan again. */
  g_assert_true (cs9711_scan_timeout_should_rearm (timeout, FALSE));

  /* A deactivation always wins, even on a genuine timeout. */
  g_assert_false (cs9711_scan_timeout_should_rearm (timeout, TRUE));

  /* Cancellation and any other failure end the scan as before. */
  g_assert_false (cs9711_scan_timeout_should_rearm (cancelled, FALSE));
  g_assert_false (cs9711_scan_timeout_should_rearm (io, FALSE));
  g_assert_false (cs9711_scan_timeout_should_rearm (proto, FALSE));

  /* No error is not a timeout. */
  g_assert_false (cs9711_scan_timeout_should_rearm (NULL, FALSE));

  g_error_free (timeout);
  g_error_free (cancelled);
  g_error_free (io);
  g_error_free (proto);
}

static void
test_scan_delay (void)
{
  const gint64 s = G_USEC_PER_SEC;

  /* First scan, or a finger read long ago: the usual short pause. */
  g_assert_cmpuint (cs9711_scan_delay (100 * s, 0), ==, 250);
  g_assert_cmpuint (cs9711_scan_delay (100 * s, 90 * s), ==, 250);

  /* A finger was just read: leave time to lift it. */
  g_assert_cmpuint (cs9711_scan_delay (100 * s, 100 * s), ==, 1500);
  g_assert_cmpuint (cs9711_scan_delay (100 * s, 100 * s - s / 2), ==, 1000);
  g_assert_cmpuint (cs9711_scan_delay (100 * s, 100 * s - 14 * s / 10), ==, 250);
}

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/cs9711/deactivate-action", test_deactivate_action);
  g_test_add_func ("/cs9711/init-should-drain", test_init_should_drain);
  g_test_add_func ("/cs9711/init-should-resend", test_init_should_resend);
  g_test_add_func ("/cs9711/scan-timeout-should-rearm", test_scan_timeout_should_rearm);
  g_test_add_func ("/cs9711/scan-delay", test_scan_delay);

  return g_test_run ();
}
