//-------------------------------------------------------------------------------
//  Stream fork (fwVersion -stream4): make sketch-side USB calls safe against the USB interrupt.
//
//  Why: on arduino-pico 2.6.0 the Adafruit TinyUSB port runs tud_task() from a 1 ms timer
//  interrupt on core 0. tud_task() and the sketch's cdc.print/flush/read both take TinyUSB's
//  internal FIFO and endpoint mutexes. If the interrupt fires while the sketch holds one of
//  them, the interrupt waits forever for a lock its own core holds: core 0 deadlocks.
//  The -stream3 watchdog breadcrumbs caught exactly this (core 0 stuck at crumb 31, inside
//  SerialInterface.flush() after the FRAME echo, core 1 idle).
//
//  Fix: the core already has a "big USB mutex" (__usb_mutex) that the interrupt only
//  try-locks; when it is taken the interrupt skips that tick. The core's own SerialUSB holds it
//  around every call, but Adafruit_USBD_CDC in 2.6.0 does not. LockedCDC adds that, and the
//  yield() below replaces the core's weak yield() so its CDC flush is locked too.
//-------------------------------------------------------------------------------
#pragma once

#include <Adafruit_TinyUSB.h>
#include "Adafruit_TinyUSB_API.h"
#include "tusb.h"
#include "pico/mutex.h"
#include "hardware/timer.h"

extern mutex_t __usb_mutex;  // defined by the Adafruit TinyUSB rp2040 port

// Longest a write waits for the host to make room before the rest is dropped.
// Dropping a debug echo is better than a frozen TV.
const uint32_t USB_WRITE_TIMEOUT_US = 100000;

class UsbLockGuard {
 public:
  UsbLockGuard() { mutex_enter_blocking(&__usb_mutex); }
  ~UsbLockGuard() { mutex_exit(&__usb_mutex); }
};

class LockedCDC : public Adafruit_USBD_CDC {
 public:
  int available(void) override {
    UsbLockGuard lock;
    return Adafruit_USBD_CDC::available();
  }
  int peek(void) override {
    UsbLockGuard lock;
    return Adafruit_USBD_CDC::peek();
  }
  int read(void) override {
    UsbLockGuard lock;
    return Adafruit_USBD_CDC::read();
  }
  size_t read(uint8_t *buffer, size_t size) {
    UsbLockGuard lock;
    return Adafruit_USBD_CDC::read(buffer, size);
  }
  void flush(void) override {
    UsbLockGuard lock;
    Adafruit_USBD_CDC::flush();
  }
  int availableForWrite(void) override {
    UsbLockGuard lock;
    return Adafruit_USBD_CDC::availableForWrite();
  }
  size_t write(uint8_t ch) override { return write(&ch, 1); }
  size_t write(const char *buffer, size_t size) { return write((const uint8_t *)buffer, size); }
  using Print::write;

  // Never hold the lock while waiting for room: the USB interrupt needs it to drain the FIFO.
  size_t write(const uint8_t *buffer, size_t size) override {
    size_t done = 0;
    uint32_t start = time_us_32();
    while (done < size) {
      size_t wrote = 0;
      bool connected;
      {
        UsbLockGuard lock;
        connected = Adafruit_USBD_CDC::operator bool();  // host has the port open (DTR)
        int room = connected ? Adafruit_USBD_CDC::availableForWrite() : 0;
        if (room > 0) {
          size_t chunk = size - done;
          if (chunk > (size_t)room) chunk = (size_t)room;
          // With chunk <= room the base write copies everything in one pass and never yields.
          wrote = Adafruit_USBD_CDC::write(buffer + done, chunk);
        }
      }
      if (!connected) break;
      done += wrote;
      if (done < size) {
        if (time_us_32() - start > USB_WRITE_TIMEOUT_US) break;
        busy_wait_us_32(50);
      }
    }
    return done;
  }
};

// Replaces the core's weak yield(): same work, but only when the USB mutex is free.
extern "C" void yield(void) {
  if (mutex_try_enter(&__usb_mutex, NULL)) {
    tud_task();
    TinyUSB_Device_FlushCDC();
    mutex_exit(&__usb_mutex);
  }
}
