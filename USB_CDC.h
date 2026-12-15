//-------------------------------------------------------------------------------
//  TinyCircuits TinyTV Firmware
//
//  Changelog:
//  10/19/2026 MP4 playback bugfixes, performance improvements, settings-saving behavior changed
//  03/25/2026 MP4 playback update
//  05/26/2023 Initial Release for TinyTV 2/Mini
//  02/08/2023 Cross-platform base committed
//
//  Written by Mason Watmough, Ben Rose, and Jason Marcum for TinyCircuits, http://TinyCircuits.com
//
//-------------------------------------------------------------------------------


uint16_t jpegBufferReadCount = 0;
uint32_t frameSize = 0;
uint32_t tempFrameSize = 0;
bool frameDeliminatorAcquired = false;
uint32_t liveTimeoutStart = 0;
uint16_t liveTimeoutLimitms = 750;
char commandBuffer[30];
uint8_t commandBufPos = 0;
uint32_t commandStartMS = 0;
uint32_t commandStartTimeoutMS = 20;



#ifdef ARDUINO_ARCH_RP2040
#define SerialInterface cdc
#else
#define SerialInterface SerialUSB
#endif

// ---- Stream fork: {"AUDIO":N} then N bytes of 8-bit unsigned mono PCM at 22,050 Hz ----
// Defined later in audio.ino; declared here because this header is compiled first.
void setAudioSampleRate(int sr);
void clearAudioBuffer();
int addToAudioBuffer(uint8_t *tempBuffer, int len);
extern uint32_t currentSampleRate;

const uint32_t STREAM_AUDIO_RATE = 22050;
uint32_t audioBytesRemaining = 0;     // audio bytes still to read for the current AUDIO packet
bool streamAudioActive = false;       // true once the first AUDIO packet switched the sample rate
uint32_t sampleRateBeforeStream = 0;  // restored when the stream times out
uint8_t streamAudioStage[512];        // small staging buffer between USB and the audio ring buffer

// Move up to audioBytesRemaining bytes from USB into the audio ring buffer, without waiting.
// If the ring buffer is full the extra samples are dropped (the companion keeps it about a third full).
void readStreamAudio() {
  CRUMB0(20);
  while (audioBytesRemaining && SerialInterface.available() > 0) {
    uint32_t want = audioBytesRemaining < sizeof(streamAudioStage) ? audioBytesRemaining : sizeof(streamAudioStage);
#ifdef ARDUINO_ARCH_RP2040
    int got = cdc.read(streamAudioStage, want);
#else
    int got = 0;
    while (SerialUSB.available() && (uint32_t)got < want) {
      streamAudioStage[got++] = SerialUSB.read();
    }
#endif
    if (got <= 0) break;
    CRUMB0(21);
    addToAudioBuffer(streamAudioStage, got);
    audioBytesRemaining -= got;
  }
  CRUMB0(22);
}

//
//{"asdf":"jkl"}
//{"SET":"channel=2"}
//{"SET":"volume=1"}
//{"GET":"channel"}
//{"FRAME":5000}
//{"SET":"alphabetize=true"}
//{"GET":"alphabetize"}
//#define cdc SerialUSB

bool setKeyValue(String);
String getKeyValue(String);
void initVideoPlayback(bool);

bool handleCDCcommand(String input) {
  if ( input.length() > 5 && input.indexOf(":") >= 0) {
    String key = input.substring(0, input.indexOf(":"));
    String val = input.substring(input.indexOf(":") + 1);
    key.trim();
    val.trim();
    while (key.indexOf("\"") >= 0) {
      key.remove(key.indexOf("\""), 1);
    }
    while (val.indexOf("\"") >= 0) {
      val.remove(val.indexOf("\""), 1);
    }
    if (key == String("AUDIO")) {
      // Stream fork. No "key:/val:" echo here: about 10 packets a second would only add USB traffic.
      long n = val.toInt();
      audioBytesRemaining = n > 0 ? (uint32_t)n : 0;
      if (!streamAudioActive) {
        // First audio of this stream: switch the PWM interrupt to 22,050 Hz and start from silence.
        sampleRateBeforeStream = currentSampleRate;
        setAudioSampleRate(STREAM_AUDIO_RATE);
        clearAudioBuffer();
        streamAudioActive = true;
      }
      return false;
    }
    CRUMB0(30);
    SerialInterface.println("key: "+key);
    SerialInterface.println("val: "+val);
    CRUMB0(31);
    SerialInterface.flush();
    CRUMB0(32);
    //    cdc.print("key = ");
    //    cdc.print(key);
    //    cdc.print(", val = ");
    //    cdc.println(val);
    if (key == String("FRAME")) {
      frameDeliminatorAcquired = true;
      frameSize = val.toInt();
    } else if (key == String("GET")) {
      //cdc.println( String("{\"") + val + String("\":\"") + getKeyValue(val) + String("\"}"));
      SerialInterface.println( String("{\"") + val + String("\":") + getKeyValue(val) + String("}"));
      SerialInterface.flush();
      //cdc.print(val);
      //cdc.print(":");
      //cdc.println(getKeyValue(val));
    } else if (key == String("SET")) {
      if (setKeyValue(val)) {
        dbgPrint("Settings changed!");
        SerialInterface.println("OK: " + val + ":" + getKeyValue(val));
        inputFlags.settingsChanged = true;//.saveSettings();
      }
    } else if (key == String("FORMAT")) {
      if (val == String("SDFAT")) {
        FatFormatter fatFormatter;
        uint8_t  sectorBuffer[512];
        bool rtn = fatFormatter.format(sd.card(), sectorBuffer, NULL);
        if (!rtn) {
          SerialInterface.println("Sd Format Error");
          SerialInterface.flush();
        } else {
          SerialInterface.println("Sd Format Success");
          SerialInterface.flush();
        }
#ifndef TinyTVKit
        delay(500);
        hardwarePowerOff();
#endif
        initVideoPlayback(true);
      }
    } else {
      SerialInterface.println("Unhandled JSON key");
      SerialInterface.flush();
    }
  } else {
    SerialInterface.print("Invalid JSON? ");
    SerialInterface.println(input);
    SerialInterface.flush();
    return true;
  }
  return false;
}


void commandSearch(uint16_t jpegBufferSize) {
  CRUMB0(40);
  while (SerialInterface.available()) {
    CRUMB0(41);
    handleUSBMSC(false);
    CRUMB0(42);
    char c = SerialInterface.read();
    if (!commandStartMS) {
      if (c == '{') {
        //start of JSON string
        commandStartMS = millis();
        commandBufPos = 0;
      }
    } else {
      if (c == '}') {
        //end of JSON string
        commandBuffer[commandBufPos] = 0;
        //Serial.println("Got command buffer: "+String(commandBuffer));
        CRUMB0(43);
        if (handleCDCcommand(String(commandBuffer))) {
          // Format error- clear buffer
          while (SerialInterface.available()) {
            handleUSBMSC(false);
            SerialInterface.read();
          }
        }
        commandStartMS = 0;
        return;
      } else {
        //within JSON string, add bytes or wait for timeout
        if (commandBufPos < sizeof(commandBuffer) - 1) {
          commandBuffer[commandBufPos] = c;
          commandBufPos++;
        }
        if (millis() - commandStartMS > commandStartTimeoutMS) {
          commandStartMS = 0;
        }
      }
    }
  }
}


bool incomingCDCHandler(uint8_t *jpegBuffer, uint16_t jpegBufferSize, bool *live, uint16_t *totalBytes) {
  //Serial.println("CDC handler!");
  // yield();
  CRUMB0(50);
  SerialInterface.flush();  // Stream fork -stream4: locked flush (was a raw tud_cdc_write_flush)
  CRUMB0(51);
  if (SerialInterface.available() > 0) {
    liveTimeoutStart = millis();

    // Stream fork: finish reading an AUDIO packet before looking for the next command.
    if (audioBytesRemaining) {
      readStreamAudio();
      if (audioBytesRemaining || SerialInterface.available() <= 0) {
        return false;
      }
    }

    if (!frameDeliminatorAcquired) {
      // Search for deliminator to get back to filling buffers or respond to commands
      //Serial.println("No delimiter, searching for command...");
      commandSearch(jpegBufferSize);
    } else {
      //Serial.println("Frame delimiter, no command search...");
    }

    if (frameDeliminatorAcquired) {
      //#ifdef ARDUINO_ARCH_RP2040
      if (frameSize >= jpegBufferSize) {
        frameSize = 0;
        jpegBufferReadCount = 0;
        frameDeliminatorAcquired = false;
        //cdc.println("ERROR: Received frame size is too big");
        return false;
      }
      *live = true;
      if (frameSize) {
        if (SerialInterface.available() > 0) {
          // If the frame size was determined, get number of bytes to read, check if done filling, then fill if not done
          uint16_t bytesToReadCount = frameSize - (jpegBufferReadCount + 1);


          // Just in case, check if this read will take us out of bounds, if so, restart (shouldn't happen except for future changes forgetting about this)
          if (jpegBufferReadCount + bytesToReadCount < frameSize) {
#ifdef ARDUINO_ARCH_RP2040
            CRUMB0(60);
            jpegBufferReadCount += cdc.read(jpegBuffer + jpegBufferReadCount, bytesToReadCount);
            CRUMB0(61);
#else
            while (SerialUSB.available() && bytesToReadCount) {
              jpegBuffer[jpegBufferReadCount] = SerialUSB.read();
              jpegBufferReadCount++;
              bytesToReadCount = frameSize - (jpegBufferReadCount + 1);
            }
            //SerialUSB.println("received some frame data");
#endif
          } else {
            // Not going to get reset by decode so do it here so it doesn't get stuck out of bounds forever
            jpegBufferReadCount = 0;

            frameSize = 0;
            frameDeliminatorAcquired = false;
            SerialInterface.println("ERROR: Tried to place jpeg data out of bounds...");
          }

          if (bytesToReadCount <= 0) {
            //cdc.println("Done receiving frame data");
            //SerialUSB.println("Done receiving frame data");
            frameSize = 0;
            frameDeliminatorAcquired = false;
            *totalBytes = jpegBufferReadCount;
            jpegBufferReadCount = 0;
            return true;
          }
        }
      }
      //#endif
    }
  } else if (*live && millis() - liveTimeoutStart >= liveTimeoutLimitms) {
    // A timeout is a time to reset states of both jpeg buffers, reset everything
    SerialInterface.println("Streaming timeout- outer loop");
    if (streamAudioActive) {
      // Stream fork: drop leftover stream audio and put the sample rate back for SD playback.
      audioBytesRemaining = 0;
      clearAudioBuffer();
      setAudioSampleRate(sampleRateBeforeStream);
      streamAudioActive = false;
    }
    frameSize = 0;
    frameDeliminatorAcquired = false;
    *live = false;
    // Wait for decoding to finish and then reset incoming jpeg data read counts (otherwise may start at something other than zero next time)
  }
  // No buffer filled, wait for more bytes
  return false;
}
