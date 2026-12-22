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

#define FP_COMPONENT "cs9711"

#include "drivers_api.h"
#include "cs9711.h"

G_DEFINE_TYPE (FpDeviceCs9711, fpi_device_cs9711, FP_TYPE_IMAGE_DEVICE)

#define CS9711_SENSOR_WIDTH 34
#define CS9711_SENSOR_HEIGHT 236

#define CS9711_DEFAULT_WAIT_TIMEOUT 300
#define CS9711_DEFAULT_RESET_SLEEP  250

/* Minimum time between an image and the next scan. A rejected finger is still
 * on the sensor when the retry starts and would use up another attempt. */
#define CS9711_FINGER_LIFT_TIME 1500

/* How long the finger-wait image read may stay pending before the scan is
 * reset and re-armed (see m_scan_capture_join). The reader firmware lets an
 * armed-but-ignored scan mode expire by itself: INIT still answers, but no
 * finger press ever produces an image again until a RESET re-arms it.
 * Re-arming well below that expiry keeps the sensor live for operations that
 * wait for a long time (the lock screen keeps the verify armed for hours). */
#define CS9711_SCAN_FINGER_TIMEOUT 15000

/* A stale image left queued on the bulk IN endpoint (e.g. after a cancelled
 * scan, see m_scan_complete) is read where the 8-byte status reply is
 * expected. An image is two blocks, CS9711_FP_RECV_LEN_1 then
 * CS9711_FP_RECV_LEN_2 bytes: allow draining both before giving up. */
#define CS9711_MAX_DRAIN_READS 2

#define CS9711_SEND_ENDPOINT    0x01
#define CS9711_RECEIVE_ENDPOINT 0x81

#define CS9711_FP_CMD_LEN_1    8
#define CS9711_FP_RECV_LEN_1   8000
#define CS9711_FP_RECV_LEN_2   24
#define CS9711_FP_RECV_LEN_MAX CS9711_FP_RECV_LEN_1

#define CS9711_FP_CMD_TYPE_INIT  1
#define CS9711_FP_CMD_TYPE_RESET 2
#define CS9711_FP_CMD_TYPE_SCAN  4

#define CS9711_FP_CMD_STATE_RESULT_EXPECTED { 0xea, 0x01, 0x62, 0xa0, 0x00, 0x00, 0xc3, 0xea }


/************************** GENERIC STUFF *************************************/

/** Decide how dev_deactivate must proceed.
 *  While the abort reset is in flight deactivation can only wait for it,
 *  a running scan ssm must be stopped first, otherwise nothing is pending. */
Cs9711DeactivateAction
cs9711_deactivate_action (gboolean scan_resetting,
                          gboolean scan_ssm_active)
{
  if (scan_resetting)
    return CS9711_DEACTIVATE_WAIT_FOR_RESET;
  if (scan_ssm_active)
    return CS9711_DEACTIVATE_STOP_SCAN;
  return CS9711_DEACTIVATE_COMPLETE;
}

/** Decide whether an unexpected init read is a block of a stale image that
 *  can be drained, and whether drain attempts are left. */
gboolean
cs9711_init_should_drain (gsize actual_length,
                          guint drain_reads_done)
{
  return (actual_length == CS9711_FP_RECV_LEN_1 ||
          actual_length == CS9711_FP_RECV_LEN_2) &&
         drain_reads_done < CS9711_MAX_DRAIN_READS;
}

/** Decide whether to send INIT again: the reader does not answer the one it
 *  got while a stale image was still queued. Once per activation. */
gboolean
cs9711_init_should_resend (const GError *error,
                           guint         drain_reads_done,
                           gboolean      already_resent)
{
  return drain_reads_done > 0 && !already_resent &&
         g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT);
}

/** Decide what an expired finger-wait read means for the running scan.
 *  While the operation stays active (the lock screen keeps the verify armed
 *  for hours) the scan is reset and started over, because the reader firmware
 *  stops delivering images for an armed scan it considers expired.
 *  Cancellation or deactivation must still end the scan, and any other error
 *  fails it as before. */
gboolean
cs9711_scan_timeout_should_rearm (const GError *error,
                                  gboolean      deactivating)
{
  if (deactivating)
    return FALSE;

  return g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT);
}

/** How long to wait before starting a scan, in ms. Times are monotonic, in us;
 *  last_image is 0 when no image was read yet. */
guint
cs9711_scan_delay (gint64 now,
                   gint64 last_image)
{
  gint64 left;

  if (last_image == 0)
    return CS9711_DEFAULT_RESET_SLEEP;

  left = CS9711_FINGER_LIFT_TIME - (now - last_image) / 1000;
  return CLAMP (left, CS9711_DEFAULT_RESET_SLEEP, CS9711_FINGER_LIFT_TIME);
}

/** Asynchroneous USB bulk write OUT helper, user_data of the callback is the command type.
 *  Synchronous transfers spin a nested main loop in GUsb and cannot be cancelled,
 *  which left the device stuck when an operation was cancelled while one was running.
 *  Commands are not cancellable themselves: aborting one midway left the reader
 *  without ever sending an image again. They are short and time out anyway, only
 *  the reads are cancelled. */
static void
usb_send_out (FpDevice *dev,
              FpiSsm *ssm,
              guint8 type,
              FpiUsbTransferCallback callback)
{
  FpiUsbTransfer *transfer = NULL;
  guint8 *data = g_malloc0(CS9711_FP_CMD_LEN_1);

  data[0] = data[CS9711_FP_CMD_LEN_1 - 1] = 0xEA;
  data[1] = data[CS9711_FP_CMD_LEN_1 - 2] = type;

  transfer = fpi_usb_transfer_new (FP_DEVICE (dev));
  transfer->short_is_error = FALSE;
  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk_full (transfer, CS9711_SEND_ENDPOINT, (guint8 *) data, CS9711_FP_CMD_LEN_1, g_free);
  fpi_usb_transfer_submit (transfer, CS9711_DEFAULT_WAIT_TIMEOUT, NULL, callback, GUINT_TO_POINTER (type));
}

/** Send callback: fail the ssm on error or move it to the next state */
static void
m_util_send_cb_fail_or_next (FpiUsbTransfer *transfer,
                             FpDevice       *dev,
                             gpointer        user_data_is_type,
                             GError         *error)
{
  if (error)
    {
      g_warning ("Error while sending command 0x%X: %s", GPOINTER_TO_UINT (user_data_is_type), error->message);
      fpi_ssm_mark_failed (transfer->ssm, error);
    }
  else
    {
      fp_dbg("Sent command 0x%X", GPOINTER_TO_UINT (user_data_is_type));
      fpi_ssm_next_state (transfer->ssm);
    }
}

/** Asynchroneous USB bulk write IN helper */
static void
usb_read_in (FpDevice *dev,
             FpiSsm *ssm,
             gsize length,
             gboolean short_is_error,
             guint timeout_in_ms,
             GCancellable *cancellable,
             FpiUsbTransferCallback callback,
             gpointer user_data)
{
  FpiUsbTransfer *transfer = NULL;
  fp_dbg("Reading %lu bytes", length);
  // If the response is larger than the buffer, then the usb helpers
  // error before. The reader doesn't seem to care about requestend
  // length, and occasionally answers out of sequence with an invalid
  // data size. So just request the max expected, and deal with errors
  // in the callback. For the same reason, cannot use short_is_error
  // facility
  length = CS9711_FP_RECV_LEN_MAX;
  short_is_error = FALSE;
  transfer = fpi_usb_transfer_new (FP_DEVICE (dev));
  transfer->short_is_error = short_is_error;
  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk (transfer, CS9711_RECEIVE_ENDPOINT, length);
  fpi_usb_transfer_submit (transfer, timeout_in_ms, cancellable, callback, user_data);
}

/************************** INIT SSM *************************************/

enum {
  M_INIT_STATE_SEND_INI_QUERY = 0,
  M_INIT_STATE_RECOVER_READ_IGNORED,
  M_INIT_STATE_RECOVER_SEND_RESET,
  M_INIT_STATE_RECOVER_READ_IGNORED_RESET,
  M_INIT_STATE_RECOVER_SEND_INIT,
  M_INIT_STATE_RECEIVE_STATUS,
  M_INIT_STATE_COUNT,
};

static void
m_init_read_cb_check_expected (FpiUsbTransfer *transfer,
                               FpDevice       *dev,
                               gpointer        user_data_is_ignore_mismatch_if_non_null,
                               GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  const guint8 expected[] = CS9711_FP_CMD_STATE_RESULT_EXPECTED;

  g_assert(CS9711_FP_CMD_LEN_1 == sizeof(expected));
  g_assert(transfer->ssm != NULL);

  if (error)
    {
      if (cs9711_init_should_resend (error, self->init_drain_reads, self->init_resent))
        {
          fp_dbg ("No init reply after draining a stale image, sending init again");
          g_error_free (error);
          self->init_resent = TRUE;
          fpi_ssm_jump_to_state (transfer->ssm, M_INIT_STATE_RECOVER_SEND_INIT);
          return;
        }

      fp_err ("Read failed: %s, aborting", error->message);
      fpi_ssm_mark_failed(transfer->ssm, error);
    }
  else
    {
      fp_dbg ("Read %lu of requested %lu", transfer->length, transfer->actual_length);
      if (transfer->actual_length != CS9711_FP_CMD_LEN_1)
        {
          if (cs9711_init_should_drain (transfer->actual_length,
                                        self->init_drain_reads))
            {
              self->init_drain_reads += 1;
              fp_warn ("Stale %lu-byte image block left on the receive endpoint, draining",
                       transfer->actual_length);
              /* The stale data precedes the real status reply, read again. */
              usb_read_in (dev, transfer->ssm, CS9711_FP_CMD_LEN_1, TRUE,
                           CS9711_DEFAULT_WAIT_TIMEOUT, NULL,
                           m_init_read_cb_check_expected,
                           user_data_is_ignore_mismatch_if_non_null);
              return;
            }

          fp_err ("Error; expected %lu bytes but got %lu, failing", (gsize)CS9711_FP_CMD_LEN_1, transfer->actual_length);
          error = g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                               "Init: expected %lu bytes but got %lu",
                               (gsize)CS9711_FP_CMD_LEN_1, transfer->actual_length);
          fpi_ssm_mark_failed (transfer->ssm, error);
        }
      else if (memcmp (transfer->buffer, expected, CS9711_FP_CMD_LEN_1)) {
        if (!user_data_is_ignore_mismatch_if_non_null) {
          fp_warn ("Error; got different state response than expected, but don't understand it anyway, continuing");
        }
        fpi_ssm_next_state(transfer->ssm);
      }
      else
        {
          fp_dbg ("Init response valid");
          fpi_ssm_next_state(transfer->ssm);
        }
    }
}

static void
m_init_send_query_cb (FpiUsbTransfer *transfer,
                      FpDevice       *dev,
                      gpointer        user_data_is_type,
                      GError         *error)
{
  if (error)
    {
      fp_dbg("Error details: '%s', quark: %u code: %d", error->message, error->domain, error->code);
      // if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
      if (error->code == G_USB_DEVICE_ERROR_TIMED_OUT && error->domain == G_USB_DEVICE_ERROR)
        {
          g_error_free (error);
          fpi_ssm_next_state (transfer->ssm);
        }
      else
        fpi_ssm_mark_failed (transfer->ssm, error);
    }
  else
    {
      fp_dbg("Sent command 0x%X", GPOINTER_TO_UINT (user_data_is_type));
      fpi_ssm_jump_to_state (transfer->ssm, M_INIT_STATE_RECEIVE_STATUS);
    }
}

/* Exec init sequential state machine */
static void
m_init_state (FpiSsm *ssm, FpDevice *_dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (_dev);

  /* The init transfers are short and not cancellable, cancelling one while the
   * reader replies leaves the reply behind for the next read. A cancellation
   * is handled once init is done, see m_init_complete. */
  switch (fpi_ssm_get_cur_state (ssm))
    {
    case M_INIT_STATE_SEND_INI_QUERY:
      usb_send_out (_dev, ssm, CS9711_FP_CMD_TYPE_INIT, m_init_send_query_cb);
      break;

    case M_INIT_STATE_RECOVER_READ_IGNORED:
      fp_warn("Send operation had a timeout. Switching to reset procedure. Ignore next message about the result not matching the expected data.");
      usb_read_in (_dev, ssm, CS9711_FP_CMD_LEN_1, FALSE, CS9711_DEFAULT_WAIT_TIMEOUT, NULL, m_init_read_cb_check_expected, NULL);
      break;

    case M_INIT_STATE_RECOVER_SEND_RESET:
      usb_send_out (_dev, ssm, CS9711_FP_CMD_TYPE_RESET, m_util_send_cb_fail_or_next);
      break;

    case M_INIT_STATE_RECOVER_READ_IGNORED_RESET:
      fp_warn("Send operation had a timeout. Switching to reset procedure.");
      usb_read_in (_dev, ssm, CS9711_FP_CMD_LEN_1, FALSE, CS9711_DEFAULT_WAIT_TIMEOUT, NULL, m_init_read_cb_check_expected, self);
      break;

    case M_INIT_STATE_RECOVER_SEND_INIT:
      // Do not reuse state to only try reset once
      usb_send_out (_dev, ssm, CS9711_FP_CMD_TYPE_INIT, m_util_send_cb_fail_or_next);
      break;

    case M_INIT_STATE_RECEIVE_STATUS:
      usb_read_in (_dev, ssm, CS9711_FP_CMD_LEN_1, TRUE, CS9711_DEFAULT_WAIT_TIMEOUT, NULL, m_init_read_cb_check_expected, NULL);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
m_init_cancel_reset_cb (FpiUsbTransfer *transfer,
                        FpDevice       *dev,
                        gpointer        user_data_is_type,
                        GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (error)
    {
      g_warning ("Error while resetting after cancelled activation: %s", error->message);
      g_error_free (error);
    }
  else
    fp_dbg ("Reset reader after cancelled activation");

  self->needs_reset = FALSE;
  fpi_image_device_activate_complete (FP_IMAGE_DEVICE (dev), g_steal_pointer (&self->scan_error));
}

/* Complete init sequential state machine */
static void
m_init_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  if (!error)
    self->needs_reset = TRUE;

  /* libfprint ignores a cancellation while the device is activating */
  if (!error && fpi_device_action_is_cancelled (dev))
    {
      self->scan_error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled while activating");
      usb_send_out (dev, NULL, CS9711_FP_CMD_TYPE_RESET, m_init_cancel_reset_cb);
      return;
    }

  fpi_image_device_activate_complete (FP_IMAGE_DEVICE (dev), error);
}

/************************** SCAN SSM *************************************/

enum {
  M_SCAN_INIT_SLEEP = 0,
  M_SCAN_START_CAPTURE,
  M_SCAN_GET_IMAGE_TAIL,
  M_SCAN_SEND_POST_SCAN,
  M_SCAN_IMAGE_COMPLETE,
  M_SCAN_STATE_COUNT,
};

static const gpointer M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK = (gpointer)1;
static const gpointer M_SCAN_READ_CB_BULK_UD_SECOND_BLOCK = (gpointer)2;

/* Defined after m_scan_complete, needed by m_scan_abort_reset_cb to re-arm. */
static void cs9711_start_scan (FpImageDevice *image_device);

/* The image read has to be queued before the scan command is sent, so both are
 * in flight together. Only move on once both completed, so that the ssm is never
 * freed while one of them can still call back into it. */
static void
m_scan_capture_join (FpiSsm *ssm, FpDeviceCs9711 *self, GError *error)
{
  if (error)
    {
      if (self->scan_error)
        g_error_free (error);
      else
        self->scan_error = error;
      /* Make sure the other in-flight transfer ends too */
      g_cancellable_cancel (self->scan_cancellable);
    }

  if (--self->scan_pending > 0)
    return;

  if (self->scan_error)
    {
      /* The finger never came and the wait expired (or the scan command did):
       * the reader firmware stops delivering images for an armed scan mode it
       * considers expired, so the reset sent by m_scan_complete re-arms it and
       * the capture starts over while the operation is still active. There is
       * no re-arm limit: the lock screen keeps the verify armed for hours and
       * libfprint's thermal model is disabled for this reader
       * (temp_hot_seconds = -1). */
      if (cs9711_scan_timeout_should_rearm (self->scan_error, self->deactivating))
        {
          fp_dbg ("Finger wait timed out, resetting and re-arming the scan");
          g_clear_error (&self->scan_error);
          self->scan_rearm = TRUE;
          fpi_ssm_mark_completed (ssm);
        }
      else
        {
          fpi_ssm_mark_failed (ssm, g_steal_pointer (&self->scan_error));
        }
    }
  else
    {
      fpi_ssm_next_state (ssm);
    }
}

/* Read into FpDeviceCs9711->image_buffer if one of the two expected chunk sizes */
static void
m_scan_read_cb_bulk (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  g_assert (transfer->ssm != NULL);

  gsize expected_size = 0;
  gpointer offset = NULL;

  g_assert (FALSE
    || user_data == M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK
    || user_data == M_SCAN_READ_CB_BULK_UD_SECOND_BLOCK
  );

  if (user_data == M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK)
    {
      expected_size = CS9711_FP_RECV_LEN_1;
      offset = self->image_buffer;
    }
  else if (user_data == M_SCAN_READ_CB_BULK_UD_SECOND_BLOCK)
    {
      expected_size = CS9711_FP_RECV_LEN_2;
      offset = self->image_buffer + CS9711_FP_RECV_LEN_1;
    }
  else
    g_assert_not_reached ();

  if (error)
    {
      /* A cancelled read is the expected way a scan ends during deactivation,
       * do not spam the log with an error for it. The finger-wait read
       * normally also ends in a timeout, decided in m_scan_capture_join. */
      if (g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        fp_dbg ("Scan read cancelled");
      else if (user_data == M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK &&
               g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        fp_dbg ("Finger wait timed out");
      else
        fp_err ("Read failed: %s, aborting", error->message);
    }
  else
    {
      if (transfer->actual_length != expected_size)
        {
          fp_dbg("\tSkipping buffer print - got %lu bytes, expected %lu", transfer->actual_length, expected_size);
          error = g_error_new (FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID, "expected %lu bytes but got %lu, can't continue", expected_size, transfer->actual_length);
        }
      else {
        memcpy (offset, transfer->buffer, expected_size);
      }
    }

  if (user_data == M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK)
    m_scan_capture_join (transfer->ssm, self, error);
  else if (error)
    fpi_ssm_mark_failed (transfer->ssm, error);
  else
    fpi_ssm_next_state (transfer->ssm);
}

static int
m_scan_submit_image (FpiSsm        *ssm,
                     FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpImage *img;

  img = fp_image_new (CS9711_WIDTH, CS9711_HEIGHT);
  if (img == NULL)
    return 1;

  for (gsize y = 0; y < CS9711_SENSOR_HEIGHT; y++)
    for (gsize x = 0; x < CS9711_SENSOR_WIDTH; x++) {
      gsize dy = y / 2;
      gsize dx = x * 2 + y % 2;
      img->data[dy * CS9711_WIDTH + dx] = self->image_buffer[y * CS9711_SENSOR_WIDTH + x];
    }

  img->flags = FPI_IMAGE_PARTIAL;

  fpi_image_device_image_captured (dev, img);

  return 0;
}

static void
m_scan_send_scan_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data_is_type,
                     GError         *error)
{
  if (error)
    {
      g_warning ("Error while sending command 0x%X: %s", GPOINTER_TO_UINT (user_data_is_type), error->message);
    }
  else
    {
      fp_dbg("Sent command 0x%X", GPOINTER_TO_UINT (user_data_is_type));
      fpi_image_device_report_finger_status (FP_IMAGE_DEVICE (dev), TRUE);
    }

  m_scan_capture_join (transfer->ssm, FPI_DEVICE_CS9711 (dev), error);
}

/* Exec scan sequential state machine */
static void
m_scan_state (FpiSsm *ssm, FpDevice *_dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (_dev);
  FpImageDevice *image_device = FP_IMAGE_DEVICE (_dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case M_SCAN_INIT_SLEEP:
      fpi_ssm_next_state_delayed (ssm, cs9711_scan_delay (g_get_monotonic_time (),
                                                          self->last_image_time));
      break;

    case M_SCAN_START_CAPTURE:
      /* The read waits for the finger with a limited timeout; on expiry the
       * capture is reset and re-armed, see m_scan_capture_join. Both end in
       * m_scan_capture_join. */
      self->scan_pending = 2;
      usb_read_in (_dev, ssm, CS9711_FP_RECV_LEN_1, FALSE, CS9711_SCAN_FINGER_TIMEOUT, self->scan_cancellable, m_scan_read_cb_bulk, M_SCAN_READ_CB_BULK_UD_FIRST_BLOCK);
      usb_send_out (_dev, ssm, CS9711_FP_CMD_TYPE_SCAN, m_scan_send_scan_cb);
      break;

    case M_SCAN_GET_IMAGE_TAIL:
      usb_read_in (_dev, ssm, CS9711_FP_RECV_LEN_2, TRUE, CS9711_DEFAULT_WAIT_TIMEOUT, self->scan_cancellable, m_scan_read_cb_bulk, M_SCAN_READ_CB_BULK_UD_SECOND_BLOCK);
      break;

    case M_SCAN_SEND_POST_SCAN:
      usb_send_out (_dev, ssm, CS9711_FP_CMD_TYPE_RESET, m_util_send_cb_fail_or_next);
      break;

    case M_SCAN_IMAGE_COMPLETE:
      /* The post scan reset was sent */
      self->needs_reset = FALSE;
      self->last_image_time = g_get_monotonic_time ();
      m_scan_submit_image (ssm, image_device);
      fpi_image_device_report_finger_status (image_device, FALSE);
      fpi_ssm_mark_completed (ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
m_scan_finish (FpDevice *dev, GError *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  self->scan_resetting = FALSE;
  g_clear_object (&self->scan_cancellable);

  if (self->deactivating)
    {
      /* Errors are expected here, the scan was stopped on purpose */
      g_clear_error (&error);
      self->deactivating = FALSE;
      fpi_image_device_deactivate_complete (FP_IMAGE_DEVICE (dev), NULL);
      return;
    }

  /* Let libfprint end the action instead of waiting for a finger forever */
  if (error)
    fpi_image_device_session_error (FP_IMAGE_DEVICE (dev), error);
}

static void
m_scan_abort_reset_cb (FpiUsbTransfer *transfer,
                       FpDevice       *dev,
                       gpointer        user_data_is_type,
                       GError         *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  gboolean deactivating = self->deactivating;

  if (error)
    {
      g_warning ("Error while resetting aborted scan: %s", error->message);
    }
  else
    fp_dbg ("Reset reader after aborted scan");

  self->needs_reset = FALSE;

  /* A failed reset is fatal for a re-arm: the reader is in an unknown state
   * (possibly still in the expired scan mode), so arming the scan again would
   * never deliver an image. Fail the operation with the reset error, the next
   * activation starts from a fresh INIT. During deactivation the error stays
   * non-fatal: the scan was stopped on purpose and the interface is about to
   * close. */
  if (error && !deactivating && self->scan_rearm)
    {
      self->scan_rearm = FALSE;
      m_scan_finish (dev, error);
      return;
    }
  if (error)
    g_error_free (error);

  m_scan_finish (dev, g_steal_pointer (&self->scan_error));

  /* The finger never arrived and the operation is still active: arm the scan
   * again (see m_scan_capture_join). A deactivation that raced with the reset
   * was completed by m_scan_finish and must not restart the capture. */
  if (self->scan_rearm && !deactivating)
    {
      self->scan_rearm = FALSE;
      fp_dbg ("Re-arming scan after finger-wait timeout");
      cs9711_start_scan (FP_IMAGE_DEVICE (dev));
    }
}

/* Complete scan sequential state machine */
static void
m_scan_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  /* The ssm is freed after this callback */
  self->scan_ssm = NULL;

  /* A normal capture ends with the post scan reset. The reader stops sending
   * images if an aborted scan (or one stopped during the initial sleep) skips it,
   * so send it here, not cancellable since the scan cancellable may have aborted it.
   * Without this reset the sensor keeps scanning and the next activation reads
   * the stale 8000-byte image packet where it expects the init status reply. */
  if (self->needs_reset)
    {
      self->scan_resetting = TRUE;
      self->scan_error = error;
      usb_send_out (dev, NULL, CS9711_FP_CMD_TYPE_RESET, m_scan_abort_reset_cb);
      return;
    }

  m_scan_finish (dev, error);
}

/* Start a capture operation: fresh cancellable and scan ssm. Also used to
 * re-arm the scan after a finger-wait timeout (m_scan_abort_reset_cb). */
static void
cs9711_start_scan (FpImageDevice *image_device)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (image_device);

  g_assert (!self->scan_ssm);
  self->scan_rearm = FALSE;
  /* Every armed scan must end with a reset, a re-armed one included: the reset
   * that preceded it cleared the flag. */
  self->needs_reset = TRUE;
  self->scan_cancellable = g_cancellable_new ();
  self->scan_ssm = fpi_ssm_new (FP_DEVICE (image_device), m_scan_state, M_SCAN_STATE_COUNT);
  fpi_ssm_start (self->scan_ssm, m_scan_complete);
}

/************************** ImageDevice impl. *************************************/

/* Activate device */
static void
dev_activate (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  FpiSsm *ssm;

  self->init_drain_reads = 0;
  self->init_resent = FALSE;

  /* Start init ssm */
  ssm = fpi_ssm_new (FP_DEVICE (dev), m_init_state, M_INIT_STATE_COUNT);
  fpi_ssm_start (ssm, m_init_complete);
}

/* Deactivate device */
static void
dev_deactivate (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);

  switch (cs9711_deactivate_action (self->scan_resetting,
                                    self->scan_ssm != NULL))
    {
    case CS9711_DEACTIVATE_WAIT_FOR_RESET:
      /* m_scan_finish completes the deactivation once the reset is done */
      self->deactivating = TRUE;
      fp_dbg ("Waiting for pending abort reset before completing deactivation");
      break;

    case CS9711_DEACTIVATE_COMPLETE:
      fpi_image_device_deactivate_complete (dev, NULL);
      break;

    case CS9711_DEACTIVATE_STOP_SCAN:
      /* Report completion only once the scan has really stopped, otherwise it
       * keeps talking to the device after libfprint considers it inactive. */
      self->deactivating = TRUE;
      if (fpi_ssm_get_cur_state (self->scan_ssm) == M_SCAN_INIT_SLEEP)
        {
          /* Nothing in flight yet, only the delayed state change */
          fp_dbg ("Stopping scan before it started");
          fpi_ssm_cancel_delayed_state_change (self->scan_ssm);
          fpi_ssm_mark_completed (self->scan_ssm);
        }
      else
        {
          /* A transfer is pending, its callback fails the ssm */
          fp_dbg ("Cancelling pending scan read to complete deactivation");
          g_cancellable_cancel (self->scan_cancellable);
        }
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
dev_change_state (FpImageDevice *dev, FpiImageDeviceState state)
{
  if (state != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    return;

  /* Start a capture operation. */
  cs9711_start_scan (dev);
}

static void
dev_open (FpImageDevice *dev)
{
  FpDeviceCs9711 *self = FPI_DEVICE_CS9711 (dev);
  GError *error = NULL;

  /* Claim usb interface */
  g_usb_device_claim_interface (fpi_device_get_usb_device (FP_DEVICE (dev)), 0, 0, &error);

  /* Initialize private structure */
  memset(self->image_buffer, 0, CS9711_FRAME_SIZE);

  /* Notify open complete */
  fpi_image_device_open_complete (dev, error);
}

static void
dev_close (FpImageDevice *dev)
{
  GError *error = NULL;

  /* Release usb interface */
  g_usb_device_release_interface (fpi_device_get_usb_device (FP_DEVICE (dev)),
                                  0, 0, &error);

  /* Notify close complete */
  fpi_image_device_close_complete (dev, error);
}

/* Usb id table of device */
static const FpIdEntry id_table[] = {
  { .vid = 0x2541,  .pid = 0x0236, },
  { .vid = 0x2541,  .pid = 0x9711, },
  { .vid = 0, .pid = 0, .driver_data = 0 },
};

static void
fpi_device_cs9711_init (FpDeviceCs9711 *self)
{
}

static void
fpi_device_cs9711_class_init (FpDeviceCs9711Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  g_assert ((CS9711_FRAME_SIZE) == (CS9711_FP_RECV_LEN_1 + CS9711_FP_RECV_LEN_2));

  dev_class->id = "cs9711";
  dev_class->full_name = "Chipsailing CS9711Fingprint";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = 15;
  /* The sensor does not heat up. Lock screens keep identify active for a
   * long time, and the default thermal model disables the device after 3 min. */
  dev_class->temp_hot_seconds = -1;

  img_class->algorithm = FPI_PRINT_SIGFM;
  img_class->img_open = dev_open;
  img_class->img_close = dev_close;
  img_class->activate = dev_activate;
  img_class->deactivate = dev_deactivate;
  img_class->change_state = dev_change_state;

  //TODO: Makes very marginal improvement, stick with default in case
  //      it changes with a better implementation in the future
  // img_class->bz3_threshold = 24;

  img_class->img_width = CS9711_WIDTH;
  img_class->img_height = CS9711_HEIGHT;
}
